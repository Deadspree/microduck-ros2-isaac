"""Read-only physical ToF images; HTTP work never blocks ROS stale-data clearing."""
from threading import Event, Lock, Thread
import json
import math
import time

import rclpy
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String

from .client import RuntimeClient
from .tof import TofState, color_view, range_bytes


class TofNode(Node):
    def __init__(self):
        super().__init__("tof", namespace="/xgoduck")
        readonly = ParameterDescriptor(read_only=True)
        url = self.declare_parameter("robot_url", "", readonly).value
        timeout = self.declare_parameter("http_timeout_s", 1., readonly).value
        self.frame_id = self.declare_parameter("frame_id", "xgoduck/tof_optical_frame", readonly).value
        self.color_max = self.declare_parameter("visualization_max_m", 2., readonly).value
        age = self.declare_parameter("max_age_s", .6, readonly).value
        if not math.isfinite(self.color_max) or self.color_max <= 0:
            raise ValueError("visualization_max_m must be positive")
        self.state = TofState(age)
        self.client = RuntimeClient(url, timeout=timeout, allow_motion=False)
        self.range_pub = self.create_publisher(Image, "tof/range_image", qos_profile_sensor_data)
        self.validity_pub = self.create_publisher(Image, "tof/validity", qos_profile_sensor_data)
        self.view_pub = self.create_publisher(Image, "tof/visualization", qos_profile_sensor_data)
        self.status_pub = self.create_publisher(String, "tof/status", QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.lock, self.stop = Lock(), Event()
        self.result = None
        self.scheduler = Clock(clock_type=ClockType.STEADY_TIME)
        self.wall = Clock(clock_type=ClockType.SYSTEM_TIME)
        self.timer = self.create_timer(.2, self.publish, clock=self.scheduler)
        self.worker = Thread(target=self.poll, daemon=True, name="tof-http")
        self.worker.start()
        self.get_logger().info("Read-only 8x8 ToF publisher; mounting and acquisition timestamps remain uncalibrated")

    def poll(self):
        while not self.stop.is_set():
            started = time.monotonic()
            packet, error = None, None
            try:
                packet = self.client.tof_status()
            except (OSError, ValueError) as exc:
                error = str(exc)
            finished, wall = time.monotonic(), time.time_ns()
            with self.lock:
                self.result = (packet, error, started, finished, wall)
            self.stop.wait(max(0., .2-(finished-started)))

    def image(self, stamp, encoding, width, height, step, data):
        message = Image()
        message.header.stamp, message.header.frame_id = stamp, self.frame_id
        message.encoding, message.width, message.height, message.step = encoding, width, height, step
        message.is_bigendian, message.data = 0, data
        return message

    def publish(self):
        with self.lock:
            result, self.result = self.result, None
        if result is not None:
            packet, error, started, finished, wall = result
            if error is not None:
                self.state.fail(error)
            else:
                try:
                    self.state.receive(packet, started, finished, wall)
                except ValueError as exc:
                    self.state.fail(exc)
        distances, mask, status = self.state.snapshot(time.monotonic())
        # Valid frames retain their estimated measurement time on duplicates.
        # Invalid images clear the display at the current host time.
        stamp_ns = self.state.stamp_ns if status["fresh"] else self.wall.now().nanoseconds
        stamp = self.wall.now().to_msg()
        stamp.sec, stamp.nanosec = divmod(stamp_ns, 1_000_000_000)
        self.range_pub.publish(self.image(stamp, "32FC1", 8, 8, 32, range_bytes(distances)))
        self.validity_pub.publish(self.image(stamp, "mono8", 8, 8, 8, bytes(255 if valid else 0 for valid in mask)))
        self.view_pub.publish(self.image(stamp, "rgb8", 256, 256, 768, color_view(distances, mask, self.color_max)))
        status.update(frame_id=self.frame_id, image_stamp_ns=stamp_ns, visualization_max_m=self.color_max)
        self.status_pub.publish(String(data=json.dumps(status, allow_nan=False)))

    def destroy_node(self):
        self.stop.set()
        self.worker.join(timeout=self.client.timeout+.5)
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = TofNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
