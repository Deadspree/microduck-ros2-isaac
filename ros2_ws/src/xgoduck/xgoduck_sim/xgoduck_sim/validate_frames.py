"""Validate real odometry/TF streams against MuJoCo truth during commanded motion."""
import argparse
import json
import math
import time
from urllib.request import urlopen

from nav_msgs.msg import Odometry
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from rosgraph_msgs.msg import Clock as ClockMessage
from sensor_msgs.msg import JointState
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformException, TransformListener

from .validate_velocity import twist


def stamp_ns(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def quaternion_error(a, b):
    return min(math.sqrt(sum((x-y)**2 for x, y in zip(a, b))),
               math.sqrt(sum((x+y)**2 for x, y in zip(a, b))))


class FrameCheck:
    def __init__(self, node, url, prefix):
        self.node, self.url, self.prefix = node, url, prefix
        self.odometry, self.transforms = {}, {}
        self.joint_stamps, self.clock_stamps = set(), set()
        self.odom_arrivals = []
        self.subscriptions = [
            node.create_subscription(Odometry, "odom", self.on_odom, 200),
            node.create_subscription(TFMessage, "/tf", self.on_tf, 200),
            node.create_subscription(JointState, "joint_states", lambda m: self.joint_stamps.add(stamp_ns(m.header.stamp)), 200),
            node.create_subscription(ClockMessage, "/clock", lambda m: self.clock_stamps.add(stamp_ns(m.clock)),
                                     QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)),
        ]
        self.buffer = Buffer(cache_time=Duration(seconds=10.), node=node)
        self.listener = TransformListener(self.buffer, node)
        from geometry_msgs.msg import Twist
        self.publisher = node.create_publisher(Twist, "cmd_vel", 1)
        self.command = twist()
        self.scheduler = Clock(clock_type=ClockType.STEADY_TIME)
        self.timer = node.create_timer(.1, lambda: self.publisher.publish(self.command), clock=self.scheduler)
        self.checked = self.lookups = 0
        self.max_position_error = self.max_quaternion_error = self.max_twist_error = 0.

    def frame(self, suffix):
        return self.prefix + "/" + suffix

    def on_odom(self, message):
        stamp = stamp_ns(message.header.stamp)
        self.odom_arrivals.append(stamp)
        self.odometry[stamp] = message

    def on_tf(self, message):
        for transform in message.transforms:
            if transform.child_frame_id.startswith(self.prefix + "/"):
                values = self.transforms.setdefault(stamp_ns(transform.header.stamp), {})
                values[transform.child_frame_id] = transform

    def read(self):
        with urlopen(self.url + "/state.json", timeout=3) as response:
            state = json.load(response)
        if state.get("fallen", True) or state.get("age_s") is None or state["age_s"] > 2:
            raise RuntimeError("Simulation fell or HTTP observations are stale")
        return state

    def check_snapshot(self, state):
        stamp = round(state["time_s"] * 1_000_000_000)
        ros_time = Time(nanoseconds=stamp, clock_type=ClockType.ROS_TIME)
        deadline = time.monotonic() + 3.
        while True:
            ready = (stamp in self.odometry and len(self.transforms.get(stamp, {})) == 16
                     and stamp in self.joint_stamps)
            if ready:
                try:
                    for body in state["bodies"]:
                        child = "base_link" if body["joint"] is None else body["joint"] + "_link"
                        self.buffer.lookup_transform(self.frame("odom"), self.frame(child), ros_time)
                    break
                except TransformException:
                    pass
            if time.monotonic() >= deadline:
                raise RuntimeError(f"No aligned odometry, joint states and TF at simulation stamp {stamp}")
            rclpy.spin_once(self.node, timeout_sec=.01)
        odom = self.odometry[stamp]
        if odom.header.frame_id != self.frame("odom") or odom.child_frame_id != self.frame("base_footprint"):
            raise RuntimeError("Odometry frame IDs do not describe the planar footprint")
        pose = odom.pose.pose
        p, q = pose.position, pose.orientation
        expected = [*state["root_xyz_m"][:2], 0.]
        error = math.dist([p.x, p.y, p.z], expected)
        yaw = state["root_yaw_rad"]
        expected_q = [0., 0., math.sin(yaw/2), math.cos(yaw/2)]
        rotation_error = quaternion_error([q.x, q.y, q.z, q.w], expected_q)
        self.max_position_error = max(self.max_position_error, error)
        self.max_quaternion_error = max(self.max_quaternion_error, rotation_error)
        if error > 1e-7 or rotation_error > 1e-7:
            raise RuntimeError("Planar odometry does not match simulator body position and heading")
        vx, vy, _ = state["root_linear_velocity_world_m_s"]
        c, s = math.cos(yaw), math.sin(yaw)
        linear = odom.twist.twist.linear
        twist_error = math.dist([linear.x, linear.y, linear.z], [c*vx+s*vy, -s*vx+c*vy, 0.])
        self.max_twist_error = max(self.max_twist_error, twist_error)
        angular = odom.twist.twist.angular
        if twist_error > 1e-7 or angular.x != 0. or angular.y != 0. or not math.isfinite(angular.z):
            raise RuntimeError("Odometry twist is not a finite velocity in base_footprint")
        if any(odom.pose.covariance) or any(odom.twist.covariance):
            raise RuntimeError("Ideal ground-truth odometry unexpectedly has nonzero covariance")
        links = {self.frame("base_link") if body["joint"] is None else self.frame(body["joint"] + "_link")
                 for body in state["bodies"]}
        edges = self.transforms[stamp]
        if set(edges) != links | {self.frame("base_footprint")}:
            raise RuntimeError("The TF message does not cover every model body and footprint")
        if edges[self.frame("base_footprint")].header.frame_id != self.frame("odom"):
            raise RuntimeError("Footprint has the wrong TF parent")
        if edges[self.frame("base_link")].header.frame_id != self.frame("base_footprint"):
            raise RuntimeError("Base link has the wrong TF parent")
        for body in state["bodies"]:
            child = self.frame("base_link") if body["joint"] is None else self.frame(body["joint"] + "_link")
            transform = self.buffer.lookup_transform(self.frame("odom"), child, ros_time).transform
            p, q = transform.translation, transform.rotation
            error = math.dist([p.x, p.y, p.z], body["position_m"])
            rotation_error = quaternion_error([q.x, q.y, q.z, q.w], body["orientation_xyzw"])
            self.max_position_error = max(self.max_position_error, error)
            self.max_quaternion_error = max(self.max_quaternion_error, rotation_error)
            if error > 1e-7 or rotation_error > 1e-7:
                raise RuntimeError(f"TF2-composed pose of {child} differs from MuJoCo truth")
            self.lookups += 1
        footprint = self.buffer.lookup_transform(self.frame("odom"), self.frame("base_footprint"), ros_time).transform
        if math.dist([footprint.translation.x, footprint.translation.y, footprint.translation.z], expected) > 1e-7:
            raise RuntimeError("Odometry and its footprint TF disagree")
        self.checked += 1

    def advance(self, seconds, command):
        self.command = command
        state = self.read()
        target = state["time_s"] + seconds
        deadline = time.monotonic() + 40.
        next_check = 0.
        while state["time_s"] < target:
            if time.monotonic() >= deadline:
                raise RuntimeError("Simulation did not advance before the phase deadline")
            rclpy.spin_once(self.node, timeout_sec=.01)
            if time.monotonic() >= next_check:
                state = self.read()
                self.check_snapshot(state)
                next_check = time.monotonic() + .1
        return state

    def run(self):
        # Volatile topics do not replay samples published before discovery.
        # Wait for all subscriptions and TF2 before choosing an HTTP timestamp.
        deadline = time.monotonic() + 10.
        while True:
            common = set(self.odometry) & set(self.transforms) & self.joint_stamps & self.clock_stamps
            if len(common) >= 10:
                stamp = Time(nanoseconds=max(common), clock_type=ClockType.ROS_TIME)
                if self.buffer.can_transform(self.frame("odom"), self.frame("base_link"), stamp):
                    break
            if time.monotonic() >= deadline:
                raise RuntimeError("ROS streams and TF2 did not become ready after discovery")
            rclpy.spin_once(self.node, timeout_sec=.01)
        initial = self.advance(1.5, twist())
        forward = self.advance(3., twist(forward=.1))
        dx, dy = [forward["root_xyz_m"][i] - initial["root_xyz_m"][i] for i in (0, 1)]
        heading = initial["root_yaw_rad"]
        progress = dx*math.cos(heading) + dy*math.sin(heading)
        if progress < .15:
            raise RuntimeError("Forward phase did not exercise meaningful odometry displacement")
        arc = self.advance(2.5, twist(forward=.1, yaw=.3))
        delta = arc["root_yaw_rad"] - forward["root_yaw_rad"]
        yaw_change = math.atan2(math.sin(delta), math.cos(delta))
        if yaw_change < .1:
            raise RuntimeError("Arc phase did not exercise changing frame orientation")
        stopped = self.advance(2.5, twist())
        if stopped["planar_speed_m_s"] > .03:
            raise RuntimeError("Robot did not settle after the frame test")
        if any(b <= a for a, b in zip(self.odom_arrivals, self.odom_arrivals[1:])):
            raise RuntimeError("Odometry timestamps did not strictly advance")
        common = set(self.odometry) & set(self.transforms) & self.joint_stamps & self.clock_stamps
        if len(common) < 25:
            raise RuntimeError("Too few clock/joint/odometry/TF stamps matched")
        if self.node.count_publishers("/tf") != 2:
            raise RuntimeError("Expected separate simulation-base and robot-description TF publishers")
        return {
            "passed": True, "odometry_topic": "/sim/xgoduck/odom", "source": "mujoco_ground_truth",
            "frame_prefix": self.prefix, "transforms_per_tick": 16,
            "checked_snapshots": self.checked, "tf2_body_pose_lookups": self.lookups,
            "matching_clock_joint_odom_tf_stamps": len(common),
            "maximum_position_error_m": self.max_position_error,
            "maximum_quaternion_error": self.max_quaternion_error,
            "maximum_child_frame_linear_velocity_error_m_s": self.max_twist_error,
            "forward_progress_m": progress, "arc_heading_change_rad": yaw_change,
            "final_planar_speed_m_s": stopped["planar_speed_m_s"],
            "final_simulation_time_s": stopped["time_s"], "fallen": stopped["fallen"],
        }

    def close(self):
        self.command = twist()
        until = time.monotonic() + .25
        while time.monotonic() < until:
            self.publisher.publish(self.command)
            rclpy.spin_once(self.node, timeout_sec=.02)
        self.node.destroy_timer(self.timer)
        self.listener.unregister()
        self.node.destroy_publisher(self.publisher)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--url", default="http://127.0.0.1:8765")
    parser.add_argument("--frame-prefix", default="xgoduck")
    args = parser.parse_args()
    rclpy.init(args=[])
    node = Node("frame_observer", namespace="/sim/xgoduck",
                parameter_overrides=[Parameter("use_sim_time", value=True)])
    check = FrameCheck(node, args.url, args.frame_prefix)
    try:
        print(json.dumps(check.run(), indent=2, allow_nan=False))
    finally:
        check.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
