"""Read-only ROS/TF/mesh check, usable in native GUI and headless modes."""
import json
import math
from pathlib import Path
import time

from ament_index_python.packages import get_package_share_directory
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformException, TransformListener

from .description import RobotDescription
from .frames import FrameProjection
from .validate_frames import quaternion_error, stamp_ns


class DescriptionCheck:
    def __init__(self, node, prefix="xgoduck"):
        self.node, self.prefix = node, FrameProjection(prefix).prefix
        self.xml, self.samples, self.owners = None, {}, {}
        self.static_children = set()
        self.seen = set()
        self.conflicts = set()
        self.subscriptions = [
            node.create_subscription(String, "robot_description", self.on_description,
                                     QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)),
            node.create_subscription(JointState, "joint_states", self.on_joints, 100),
            node.create_subscription(TFMessage, "/tf", self.on_tf, 100),
            node.create_subscription(TFMessage, "/tf_static", self.on_static,
                                     QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)),
        ]
        self.buffer = Buffer(cache_time=Duration(seconds=10.), node=node)
        self.listener = TransformListener(self.buffer, node)

    def on_description(self, message):
        self.xml = message.data

    def on_joints(self, message):
        self.samples[stamp_ns(message.header.stamp)] = dict(zip(message.name, message.position))
        if len(self.samples) > 200:
            del self.samples[min(self.samples)]

    def on_static(self, message):
        self.static_children.update(t.child_frame_id for t in message.transforms
                                    if t.child_frame_id.startswith(self.prefix + "/"))

    def on_tf(self, message):
        # Jazzy rclpy exposes timestamps/sequence numbers, but no publisher GID
        # on individual samples. Check disjoint message groups plus the live
        # publisher graph, rather than claiming per-sample sender identification.
        children = {t.child_frame_id for t in message.transforms
                    if t.child_frame_id.startswith(self.prefix + "/")}
        base = {self.prefix + "/base_link", self.prefix + "/base_footprint"}
        owner = "mujoco_sim" if children == base else "robot_state_publisher"
        if children and children != base and (len(children) != 14 or children & base):
            self.conflicts.update(children)
        for transform in message.transforms:
            child = transform.child_frame_id
            if child.startswith(self.prefix + "/"):
                key = (child, stamp_ns(transform.header.stamp))
                if key in self.seen or (child in self.owners and self.owners[child] != owner):
                    self.conflicts.add(child)
                self.seen.add(key)
                self.owners[child] = owner

    def run(self):
        checked, last_stamp = 0, -1
        max_position = max_rotation = 0.
        deadline = time.monotonic() + 20.
        model = None
        while time.monotonic() < deadline and checked < 50:
            rclpy.spin_once(self.node, timeout_sec=.02)
            if self.xml and model is None:
                model = RobotDescription(self.xml)
                share = Path(get_package_share_directory("xgoduck_description"))
                for uri in model.meshes:
                    head = "package://xgoduck_description/"
                    if not uri.startswith(head) or not (share / uri[len(head):]).is_file():
                        raise RuntimeError(f"Mesh does not resolve in the installed package: {uri}")
                if len(model.meshes) != 15:
                    raise RuntimeError("Not all 15 visual meshes are described")
            if model is None:
                continue
            for stamp, positions in list(self.samples.items()):
                if stamp <= last_stamp:
                    continue
                when = Time(nanoseconds=stamp)
                expected = model.transforms(positions)
                try:
                    self.buffer.lookup_transform(self.prefix + "/odom", self.prefix + "/base_link", when)
                    actual = [self.buffer.lookup_transform(self.prefix + "/" + value["parent"],
                              self.prefix + "/" + value["child"], when).transform for value in expected]
                except TransformException:
                    continue
                for value, transform in zip(expected, actual):
                    p, q = transform.translation, transform.rotation
                    max_position = max(max_position, math.dist([p.x, p.y, p.z], value["translation_m"]))
                    max_rotation = max(max_rotation, quaternion_error([q.x, q.y, q.z, q.w], value["rotation_xyzw"]))
                checked += 1
                last_stamp = stamp
        if checked < 50 or model is None:
            raise RuntimeError(f"Description and timestamped TF did not become ready ({checked}/50 samples)")
        if self.conflicts or max_position > 1e-7 or max_rotation > 1e-7:
            raise RuntimeError(f"URDF/JointState/TF mismatch or duplicate owners: {self.conflicts}")
        endpoints = self.node.get_publishers_info_by_topic("/tf")
        if (len(endpoints) != 2 or {e.node_name for e in endpoints} !=
                {"mujoco_sim", "robot_state_publisher"}):
            raise RuntimeError("Expected exactly the simulator and robot_state_publisher on /tf")
        fixed_children = {self.prefix + "/" + j.find("child").get("link") for j in model.fixed}
        expected_children = {self.prefix + "/" + child for child in model.links - {"base_link"}} - fixed_children
        expected_children |= {self.prefix + "/base_link", self.prefix + "/base_footprint"}
        if set(self.owners) != expected_children:
            raise RuntimeError("TF does not cover exactly the expected 16 children")
        if self.static_children != fixed_children:
            raise RuntimeError("Fixed sensor mount is missing from /tf_static")
        ownership = self.owners
        for child, owner in ownership.items():
            expected_owner = ("mujoco_sim" if child.rsplit("/", 1)[1] in ("base_link", "base_footprint")
                              else "robot_state_publisher")
            if owner != expected_owner:
                raise RuntimeError(f"Unexpected TF owner for {child}: {owner}")
        return {"passed": True, "read_only": True, "checked_joint_samples": checked,
                "visual_meshes_resolved": len(model.meshes), "links": len(model.links),
                "effective_joints": len(model.movable), "fixed_joints": len(model.fixed),
                "static_children": sorted(self.static_children), "tf_publishers": len(endpoints),
                "tf_owners": ownership, "duplicate_tf_children": sorted(self.conflicts),
                "ownership_evidence": "disjoint TF message groups and live publisher graph",
                "maximum_relative_position_error_m": max_position,
                "maximum_relative_quaternion_error": max_rotation}


def main():
    import argparse
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--frame-prefix", default="xgoduck")
    args = parser.parse_args()
    rclpy.init(args=[])
    node = Node("description_observer", namespace="/sim/xgoduck")
    check = DescriptionCheck(node, args.frame_prefix)
    try:
        print(json.dumps(check.run(), indent=2, allow_nan=False))
    finally:
        check.listener.unregister()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
