"""Check live LaserScan against timestamped TF and scene geometry, without HTTP."""
import argparse
from collections import deque
import json
import math
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from rosgraph_msgs.msg import Clock as ClockMessage
from sensor_msgs.msg import JointState, LaserScan
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import MarkerArray

from .frames import FrameProjection
from .range_geometry import predict_ranges
from .validate_frames import stamp_ns


class ScanCheck:
    def __init__(self, node, prefix, drive):
        self.node, self.prefix, self.drive = node, FrameProjection(prefix).prefix, drive
        self.pending = deque(maxlen=100)
        self.markers, self.odom = {}, {}
        self.clocks, self.joints = set(), set()
        self.arrival_stamps = []
        self.subscriptions = [
            node.create_subscription(LaserScan, "scan", self.on_scan, qos_profile_sensor_data),
            node.create_subscription(MarkerArray, "scene", self.on_scene,
                                     QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)),
            node.create_subscription(JointState, "joint_states", lambda m: self.joints.add(stamp_ns(m.header.stamp)), 100),
            node.create_subscription(Odometry, "odom", self.on_odom, 100),
            node.create_subscription(ClockMessage, "/clock", lambda m: self.clocks.add(stamp_ns(m.clock)),
                                     QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)),
        ]
        self.buffer = Buffer(node=node)
        self.listener = TransformListener(self.buffer, node)
        self.command, self.publisher, self.timer = Twist(), None, None
        if drive:
            self.publisher = node.create_publisher(Twist, "cmd_vel", 1)
            self.scheduler = Clock(clock_type=ClockType.STEADY_TIME)
            self.timer = node.create_timer(.1, lambda: self.publisher.publish(self.command), clock=self.scheduler)

    def on_scan(self, message):
        self.arrival_stamps.append(stamp_ns(message.header.stamp))
        self.pending.append(message)

    def on_scene(self, message):
        if not message.markers:
            return
        stamp = stamp_ns(message.markers[0].header.stamp)
        self.markers[stamp] = message.markers

    def on_odom(self, message):
        self.odom[stamp_ns(message.header.stamp)] = message

    def check(self, scan, markers, transform):
        if scan.header.frame_id != self.prefix + "/lidar_link":
            raise RuntimeError("Scan has the wrong sensor frame")
        if (len(scan.ranges) != 360 or scan.time_increment != 0. or scan.intensities
                or abs(scan.scan_time - .1) > 1e-6
                or abs(scan.range_min - .05) > 1e-6 or abs(scan.range_max - 6.) > 1e-6
                or abs(scan.angle_min + math.pi) > 1e-6
                or abs(scan.angle_increment - math.pi/180) > 1e-7
                or abs(scan.angle_max - (scan.angle_min + 359*scan.angle_increment)) > 1e-5):
            raise RuntimeError("Unexpected ideal 360-beam snapshot scan contract")
        stamp = stamp_ns(scan.header.stamp)
        boxes = []
        for marker in markers:
            if marker.header.frame_id != self.prefix + "/odom" or stamp_ns(marker.header.stamp) != stamp:
                raise RuntimeError("Scene markers do not share the scan's world frame and time")
            p, q = marker.pose.position, marker.pose.orientation
            boxes.append({"name": marker.text, "position_m": [p.x, p.y, p.z],
                          "orientation_xyzw": [q.x, q.y, q.z, q.w],
                          "size_m": [marker.scale.x, marker.scale.y, marker.scale.z]})
        if len(boxes) != 7:
            raise RuntimeError("This check expects the seven-object lab scene")
        p, q = transform.translation, transform.rotation
        sensor = {"position_m": [p.x, p.y, p.z], "orientation_xyzw": [q.x, q.y, q.z, q.w]}
        angles = scan.angle_min + np.arange(len(scan.ranges))*scan.angle_increment
        expected = predict_ranges(sensor, boxes, angles, scan.range_min, scan.range_max)
        actual = np.array(scan.ranges)
        if (np.isnan(actual).any() or not np.array_equal(np.isposinf(actual), np.isposinf(expected))
                or not np.array_equal(np.isneginf(actual), np.isneginf(expected))):
            raise RuntimeError("Scan hit/miss classification differs from scene ray intersections")
        finite = np.isfinite(expected)
        if not finite.any():
            raise RuntimeError("No obstacle/floor returns checked")
        error = float(np.max(np.abs(expected[finite] - actual[finite])))
        if error > 2e-4:
            raise RuntimeError(f"Scan/TF/scene disagreement: {error:g} m (tolerance 0.0002 m)")
        moving_y = next(b["position_m"][1] for b in boxes if b["name"] == "moving_box")
        return error, int(finite.sum()), moving_y

    def run(self):
        checked, rays, maximum_error = 0, 0, 0.
        first_stamp = last_stamp = None
        first_odom = last_odom = None
        moving_y = []
        deadline = time.monotonic() + 45.
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=.01)
            for _ in range(len(self.pending)):
                scan = self.pending.popleft()
                stamp = stamp_ns(scan.header.stamp)
                if stamp not in self.markers or stamp not in self.odom or stamp not in self.joints or stamp not in self.clocks:
                    self.pending.append(scan)
                    continue
                try:
                    transform = self.buffer.lookup_transform(self.prefix + "/odom", self.prefix + "/lidar_link",
                                                             Time(nanoseconds=stamp)).transform
                except TransformException:
                    self.pending.append(scan)
                    continue
                if last_stamp is not None and stamp <= last_stamp:
                    continue
                error, count, y = self.check(scan, self.markers[stamp], transform)
                checked += 1
                rays += count
                maximum_error = max(maximum_error, error)
                moving_y.append(y)
                if first_stamp is None:
                    first_stamp, first_odom = stamp, self.odom[stamp]
                last_stamp, last_odom = stamp, self.odom[stamp]
                elapsed = (stamp-first_stamp)/1e9
                if self.drive:
                    self.command.linear.x = .08 if 1. <= elapsed < 6.5 else 0.
                    self.command.angular.z = .2 if 4. <= elapsed < 6.5 else 0.
                if checked >= 30 and (not self.drive or elapsed >= 8.5):
                    break
            if checked >= 30 and (not self.drive or (last_stamp-first_stamp)/1e9 >= 8.5):
                break
        if checked < 30 or (self.drive and (last_stamp-first_stamp)/1e9 < 8.5):
            raise RuntimeError(f"Insufficient aligned scan/scene/TF/clock/joint/odom samples ({checked})")
        if any(b <= a for a, b in zip(self.arrival_stamps, self.arrival_stamps[1:])):
            raise RuntimeError("Scan timestamps do not strictly advance")
        if any(abs((b-a)/1e8 - round((b-a)/1e8)) > 1e-5
               for a, b in zip(self.arrival_stamps, self.arrival_stamps[1:])):
            raise RuntimeError("Scan timestamps do not follow the 10 Hz simulation schedule")
        if max(moving_y)-min(moving_y) < .02:
            raise RuntimeError("Moving obstacle did not exercise fresh observations")
        publishers = self.node.get_publishers_info_by_topic("/sim/xgoduck/scan")
        if len(publishers) != 1 or publishers[0].qos_profile.reliability != ReliabilityPolicy.BEST_EFFORT:
            raise RuntimeError("Expected one best-effort sensor publisher")
        p0, p1 = first_odom.pose.pose.position, last_odom.pose.pose.position
        displacement = math.hypot(p1.x-p0.x, p1.y-p0.y)
        speed = math.hypot(last_odom.twist.twist.linear.x, last_odom.twist.twist.linear.y)
        q0, q1 = first_odom.pose.pose.orientation, last_odom.pose.pose.orientation
        delta = 2*math.atan2(q1.z, q1.w) - 2*math.atan2(q0.z, q0.w)
        heading_change = math.atan2(math.sin(delta), math.cos(delta))
        if self.drive and (displacement < .15 or heading_change < .1 or speed > .03):
            raise RuntimeError("Drive trial did not travel, turn and settle as expected")
        return {"passed": True, "read_only": not self.drive, "checked_scans": checked,
                "checked_finite_rays": rays, "maximum_range_error_m": maximum_error,
                "range_tolerance_m": 2e-4, "scan_frame": self.prefix + "/lidar_link",
                "sensor_qos": "best_effort", "simulated_scan_period_s": .1,
                "time_increment_s": 0., "moving_box_y_span_m": max(moving_y)-min(moving_y),
                "odometry_displacement_m": displacement, "final_planar_speed_m_s": speed,
                "heading_change_rad": heading_change,
                "validation_duration_sim_s": (last_stamp-first_stamp)/1e9}

    def close(self):
        if self.publisher:
            self.command = Twist()
            deadline = time.monotonic() + .3
            while time.monotonic() < deadline:
                self.publisher.publish(self.command)
                rclpy.spin_once(self.node, timeout_sec=.02)
            self.node.destroy_timer(self.timer)
        self.listener.unregister()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--frame-prefix", default="xgoduck")
    parser.add_argument("--drive", action="store_true", help="Send a bounded forward/arc/stop trial in simulation")
    args = parser.parse_args()
    rclpy.init(args=[])
    node = Node("scan_observer", namespace="/sim/xgoduck",
                parameter_overrides=[Parameter("use_sim_time", value=True)])
    check = ScanCheck(node, args.frame_prefix, args.drive)
    try:
        print(json.dumps(check.run(), indent=2, allow_nan=False))
    finally:
        check.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
