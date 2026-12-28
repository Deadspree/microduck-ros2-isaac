"""Live ROS test: expire valid images while the next HTTP response is blocked."""
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
import struct
from threading import Event, Thread
import time

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String

from xgoduck_bridge.tof_node import TofNode


entered, release, ready, sent_valid = Event(), Event(), Event(), Event()
requests = []
distances = [500+i for i in range(64)]
packet = dict(state='ranging', resolution=[8,8], seq=1, sample_ms=1000, age_ms=0,
              fresh=True, distance_mm=distances, target_status=[5]*64, target_count=[1]*64,
              grid_mm=[list(reversed(distances[r*8:r*8+8])) for r in range(8)])


class Handler(BaseHTTPRequestHandler):
    def do_GET(self):
        requests.append(('GET',self.path))
        payload_packet = {'state':'initializing'}
        if ready.is_set() and not sent_valid.is_set():
            sent_valid.set()
            payload_packet = packet
        elif sent_valid.is_set():
            entered.set()
            release.wait(4)
            payload_packet = packet
        payload=json.dumps(payload_packet).encode()
        self.send_response(200)
        self.send_header('Content-Length',str(len(payload)))
        self.end_headers()
        try:
            self.wfile.write(payload)
        except (BrokenPipeError,ConnectionResetError):
            pass

    def do_POST(self):
        requests.append(('POST',self.path))
        self.send_error(405)

    def log_message(self,*args):
        pass


server=ThreadingHTTPServer(('127.0.0.1',0),Handler)
server.daemon_threads=True
Thread(target=server.serve_forever,daemon=True).start()
rclpy.init(args=['--ros-args','-p',f'robot_url:=http://127.0.0.1:{server.server_port}',
                '-p','max_age_s:=0.3','-p','http_timeout_s:=1.0'])
publisher=TofNode()
observer=Node('tof_watchdog_observer')
executor=SingleThreadedExecutor()
executor.add_node(publisher); executor.add_node(observer)
statuses, images = [], []
subscriptions=[
    observer.create_subscription(String,'/xgoduck/tof/status',lambda m: statuses.append((time.monotonic(),json.loads(m.data))),
                                 QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)),
    observer.create_subscription(Image,'/xgoduck/tof/range_image',lambda m: images.append(m),qos_profile_sensor_data),
]
try:
    discovery=time.monotonic()+3
    while publisher.range_pub.get_subscription_count()==0 and time.monotonic()<discovery:
        executor.spin_once(timeout_sec=.02)
    assert publisher.range_pub.get_subscription_count()>0, 'Image subscriber discovery failed'
    ready.set()
    deadline=time.monotonic()+5
    first_valid=None
    cleared=None
    image_cleared=False
    while time.monotonic()<deadline:
        executor.spin_once(timeout_sec=.02)
        for when,status in statuses:
            if status['usable'] and first_valid is None:
                first_valid=when
            if (first_valid is not None and not status['usable'] and entered.is_set()
                    and status['reason']=='sample_or_transport_too_old'):
                cleared=(when,status['image_stamp_ns'])
        if cleared is not None and any(
                m.header.stamp.sec*1_000_000_000+m.header.stamp.nanosec == cleared[1]
                and all(math.isnan(v) for v in struct.unpack('<64f',bytes(m.data))) for m in images):
            image_cleared=True
            break
    assert first_valid is not None, 'No initial valid grid observed'
    assert cleared is not None and cleared[0]-first_valid<.8, 'HTTP blocked stale-image invalidation'
    assert image_cleared, 'Expired-frame image did not contain only NaN'
    assert not release.is_set(), 'Test server was unexpectedly released'
    assert all(method=='GET' and path=='/api/tof/status' for method,path in requests)
    print(json.dumps({'passed':True,'read_only':True,'stale_clear_delay_after_first_valid_s':cleared[0]-first_valid,
                      'next_http_request_still_blocked':True,'requests':requests},indent=2))
finally:
    release.set()
    publisher.destroy_node(); observer.destroy_node()
    executor.shutdown(); rclpy.shutdown()
    server.shutdown(); server.server_close()
