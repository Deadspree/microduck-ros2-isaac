"""Live ROS/DDS + HTTP acceptance check for the running XGO simulation."""
import argparse
from io import BytesIO
import json
import math
import time
from urllib.request import Request, urlopen

from PIL import Image
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState


def stamp_ns(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--timeout", type=float, default=30.)
    parser.add_argument("--url", default="http://127.0.0.1:8765")
    args = parser.parse_args()
    if not math.isfinite(args.timeout) or args.timeout <= 0:
        parser.error("timeout must be finite and positive")
    rclpy.init(args=[])
    node = Node("simulation_observer", namespace="/sim/xgoduck")
    joints, clocks = [], []
    node.create_subscription(JointState, "joint_states", joints.append, 100)
    node.create_subscription(Clock, "/clock", lambda msg: clocks.append(stamp_ns(msg.clock)),
                             QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
    try:
        deadline = time.monotonic() + args.timeout
        while time.monotonic() < deadline and (len(joints) < 100 or len(clocks) < 100):
            rclpy.spin_once(node, timeout_sec=.1)
        if min(len(joints), len(clocks)) < 25:
            raise RuntimeError(f"Too few ROS messages: {len(joints)} joint states, {len(clocks)} clocks")
        stamps = [stamp_ns(msg.header.stamp) for msg in joints]
        if any(b <= a for a, b in zip(stamps, stamps[1:])):
            raise RuntimeError("Joint-state timestamps did not strictly advance")
        if any(b <= a for a, b in zip(clocks, clocks[1:])):
            raise RuntimeError("Simulation clock did not strictly advance")
        if not set(stamps).intersection(clocks):
            raise RuntimeError("Clock and joint-state timestamps do not match")
        names = list(joints[0].name)
        for msg in joints:
            if (len(set(msg.name)) != 14 or list(msg.name) != names
                    or len(msg.position) != 14 or len(msg.velocity) != 14
                    or msg.effort or not all(math.isfinite(v) for v in (*msg.position, *msg.velocity))):
                raise RuntimeError("JointState must carry 14 consistent finite output joints; no invented effort")

        def get(path):
            with urlopen(args.url + path, timeout=5) as response:
                return response.read()

        if b"/sim/xgoduck/joint_states" not in get("/"):
            raise RuntimeError("Browser lesson page is missing")
        first = json.loads(get("/state.json"))
        first_frame = get("/frame.jpg")
        image = Image.open(BytesIO(first_frame))
        image.load()
        if image.size != (800, 600) or image.format != "JPEG":
            raise RuntimeError("Browser frame is not the expected rendered image")
        request = Request(args.url + "/camera", data=b'{"view":"side"}',
                          headers={"Content-Type": "application/json"}, method="POST")
        with urlopen(request, timeout=5) as response:
            response.read()
        # Keep observing ROS while allowing another camera frame to render.
        until = time.monotonic() + 1.
        while time.monotonic() < until:
            rclpy.spin_once(node, timeout_sec=.1)
        second = json.loads(get("/state.json"))
        changed_frame = get("/frame.jpg")
        if second["view"] != "side" or second["time_s"] <= first["time_s"]:
            raise RuntimeError("Browser state or camera controls failed to update")
        if second["fallen"] or second["age_s"] > 2 or second["frame_age_s"] > 2:
            raise RuntimeError("Simulation fell or browser data is stale")
        if second["frame_age_s"] >= first["frame_age_s"] + 1.:
            raise RuntimeError("Camera stopped updating")
        if not changed_frame.startswith(b"\xff\xd8") or changed_frame == first_frame:
            raise RuntimeError("Updated camera frame is missing or unchanged")
        # Leave the viewer in its default view after checking the camera.
        with urlopen(Request(args.url + "/camera", data=b'{"view":"follow"}',
                             headers={"Content-Type": "application/json"}, method="POST"), timeout=5):
            pass
        print(json.dumps({
            "passed": True, "joint_messages": len(joints), "clock_messages": len(clocks),
            "joint_count": len(names), "joint_names": names,
            "first_stamp_ns": stamps[0], "last_stamp_ns": stamps[-1],
            "matching_clock_stamps": len(set(stamps).intersection(clocks)),
            "browser_frame_size": list(image.size), "browser_camera_change": True,
            "sim_time_s": second["time_s"], "realtime_factor": second["realtime_factor"],
            "tilt_deg": second["tilt_deg"], "fallen": second["fallen"],
        }, indent=2))
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
