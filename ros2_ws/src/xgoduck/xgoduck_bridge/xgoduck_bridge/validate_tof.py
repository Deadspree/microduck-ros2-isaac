"""Read-only checks of the real ToF images, masks and freshness diagnostics."""
import json
import math
import struct
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String


def image_stamp(image):
    return image.header.stamp.sec*1_000_000_000 + image.header.stamp.nanosec


def main():
    rclpy.init(args=[])
    node = Node("tof_observer", namespace="/xgoduck")
    samples, statuses = {}, {}

    def image(kind, message):
        samples.setdefault(image_stamp(message), {})[kind] = message

    def status(message):
        data = json.loads(message.data)
        statuses[data["image_stamp_ns"]] = data

    subscriptions = [
        node.create_subscription(Image, 'tof/range_image', lambda m: image('range',m), qos_profile_sensor_data),
        node.create_subscription(Image, 'tof/validity', lambda m: image('mask',m), qos_profile_sensor_data),
        node.create_subscription(Image, 'tof/visualization', lambda m: image('view',m), qos_profile_sensor_data),
        node.create_subscription(String, 'tof/status', status, QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)),
    ]
    checked, invalid_frames, valid_counts = set(), set(), []
    maximum_roundtrip = 0.
    deadline = time.monotonic()+35
    try:
        while time.monotonic() < deadline and len(checked) < 15:
            rclpy.spin_once(node, timeout_sec=.03)
            for stamp in list(samples):
                if stamp not in statuses or len(samples[stamp]) != 3:
                    continue
                data, items = statuses[stamp], samples.pop(stamp)
                ranges, mask, view = items['range'], items['mask'], items['view']
                if (ranges.encoding,ranges.width,ranges.height,ranges.step,len(ranges.data)) != ('32FC1',8,8,32,256):
                    raise RuntimeError('Range image contract differs from 8x8 float32 metres')
                if (mask.encoding,mask.width,mask.height,mask.step,len(mask.data)) != ('mono8',8,8,8,64):
                    raise RuntimeError('Validity image contract differs from 8x8 mono8')
                if (view.encoding,view.width,view.height,view.step,len(view.data)) != ('rgb8',256,256,768,196608):
                    raise RuntimeError('Color visualization contract differs from 256x256 RGB')
                if len({ranges.header.frame_id,mask.header.frame_id,view.header.frame_id,data['frame_id']}) != 1:
                    raise RuntimeError('Image frame IDs disagree')
                values = struct.unpack('<64f', bytes(ranges.data))
                count = 0
                for index,(value,valid) in enumerate(zip(values,mask.data)):
                    if valid not in (0,255):
                        raise RuntimeError('Validity mask must contain only 0 or 255')
                    if valid:
                        expected = data['grid_mm'][index//8][index%8]/1000
                        if not data['fresh'] or not math.isfinite(value) or value <= 0 or abs(value-expected)>1e-5:
                            raise RuntimeError('A valid range differs from source grid or freshness')
                        if data['target_status'][index] not in (5,9) or data['target_count'][index] <= 0:
                            raise RuntimeError('Valid range has invalid target quality')
                        count += 1
                    elif not math.isnan(value):
                        raise RuntimeError('Invalid cells must be NaN, never zero or old ranges')
                    else:
                        pixel=((index//8)*32*256+(index%8)*32)*3
                        if bytes(view.data[pixel:pixel+3]) != bytes((40,40,40)):
                            raise RuntimeError('Invalid cell is not gray in the color display')
                if count != data['valid_zones']:
                    raise RuntimeError('Validity count disagrees with diagnostics')
                if data['usable']:
                    key = (data['source_seq'],data['source_sample_ms'])
                    if key not in checked:
                        checked.add(key); valid_counts.append(count)
                    maximum_roundtrip=max(maximum_roundtrip,data['http_roundtrip_ms'])
                else:
                    invalid_frames.add(stamp)
            for cache in (samples,statuses):
                while len(cache)>200:
                    del cache[min(cache)]
        if len(checked)<15:
            raise RuntimeError(f'Only {len(checked)} unique usable ToF frames arrived; inspect /xgoduck/tof/status')
        print(json.dumps({'passed':True,'read_only':True,'unique_usable_frames':len(checked),
                          'invalid_images_checked':len(invalid_frames),'valid_zone_counts':valid_counts,
                          'maximum_usable_http_roundtrip_ms':maximum_roundtrip,
                          'range_encoding':'32FC1','invalid_value':'NaN','mask_encoding':'mono8',
                          'timestamp_is_estimated':True,'physical_distance_accuracy_verified':False},indent=2))
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
