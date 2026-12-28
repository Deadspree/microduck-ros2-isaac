"""Exercise velocity control through real ROS publishers and simulated ground truth."""
import argparse
import json
import math
import time
from urllib.request import urlopen

from geometry_msgs.msg import Twist
import rclpy
from rclpy.node import Node


def twist(forward=0., yaw=0., sideways=0.):
    message = Twist()
    message.linear.x, message.linear.y, message.angular.z = forward, sideways, yaw
    return message


def distance(a, b):
    return math.hypot(*(y - x for x, y in zip(a["root_xyz_m"][:2], b["root_xyz_m"][:2])))


class VelocityCheck:
    def __init__(self, node, url, phase_timeout):
        self.node, self.url, self.phase_timeout = node, url, phase_timeout
        self.publisher = node.create_publisher(Twist, "cmd_vel", 1)

    def read(self):
        with urlopen(self.url + "/state.json", timeout=3) as response:
            state = json.load(response)
        if state.get("age_s") is None or state["age_s"] > 2 or state.get("fallen", True):
            raise RuntimeError("Simulation data is stale or robot has fallen")
        if "command" not in state:
            raise RuntimeError("Rebuild and restart the simulation with velocity support")
        return state

    def run_for(self, simulation_seconds, message=None):
        state = self.read()
        target = state["time_s"] + simulation_seconds
        deadline = time.monotonic() + self.phase_timeout
        next_publish = next_poll = 0.
        while state["time_s"] < target:
            now = time.monotonic()
            if now >= deadline:
                raise RuntimeError("Simulation did not advance enough before the phase deadline")
            if message is not None and now >= next_publish:
                self.publisher.publish(message)
                next_publish = now + .1
            rclpy.spin_once(self.node, timeout_sec=.01)
            if now >= next_poll:
                state = self.read()
                next_poll = now + .05
        return state

    def run(self):
        deadline = time.monotonic() + 10.
        while self.node.count_subscribers("/sim/xgoduck/cmd_vel") == 0:
            if time.monotonic() >= deadline:
                raise RuntimeError("No simulation cmd_vel subscriber discovered")
            rclpy.spin_once(self.node, timeout_sec=.1)
        start = self.run_for(1.2, twist())
        moving = self.run_for(3., twist(forward=.1))
        dx, dy = [moving["root_xyz_m"][i] - start["root_xyz_m"][i] for i in (0, 1)]
        heading = start["root_yaw_rad"]
        progress = dx * math.cos(heading) + dy * math.sin(heading)
        if progress < .15 or moving["command"]["applied"] != [.1, 0., 0.]:
            raise RuntimeError(f"Forward request did not move the body enough: {progress:.3f} m")

        stopped = self.run_for(3., twist())
        explicit_drift = distance(moving, stopped)
        if stopped["command"]["state"] != "stopped" or explicit_drift > .05 or stopped["planar_speed_m_s"] > .03:
            raise RuntimeError("Explicit zero request did not stop and settle")

        arc = self.run_for(3., twist(forward=.1, yaw=.3))
        delta = arc["root_yaw_rad"] - stopped["root_yaw_rad"]
        yaw_change = math.atan2(math.sin(delta), math.cos(delta))
        if yaw_change < .1:
            raise RuntimeError("Forward arc did not change measured body heading")
        self.run_for(2., twist())

        self.run_for(1.5, twist(forward=.1))
        # Remove the publisher without a final zero: only the watchdog can stop travel.
        cut_at = time.monotonic()
        self.node.destroy_publisher(self.publisher)
        self.publisher = None
        deadline = cut_at + 3.
        while True:
            expired = self.read()
            if expired["command"]["state"] == "timed_out":
                break
            if time.monotonic() >= deadline:
                raise RuntimeError("Command did not expire after removing its ROS publisher")
            rclpy.spin_once(self.node, timeout_sec=.02)
        timeout_delay = time.monotonic() - cut_at
        configured_timeout = expired["command"]["timeout_wall_s"]
        if timeout_delay > configured_timeout + .35 or any(expired["command"]["applied"]):
            raise RuntimeError("Watchdog exceeded the timeout plus polling/scheduling allowance")
        settled = self.run_for(3.)
        timeout_drift = distance(expired, settled)
        if timeout_drift > .05 or settled["planar_speed_m_s"] > .03:
            raise RuntimeError("Robot did not settle after the command timeout")

        self.publisher = self.node.create_publisher(Twist, "cmd_vel", 1)
        limited = self.run_for(.8, twist(forward=.8, yaw=2.))
        if limited["command"]["applied"] != [.1, 0., .3] or not limited["command"]["limited"]:
            raise RuntimeError("Velocity bounds were not applied")
        invalid = self.run_for(1., twist(sideways=.1))
        if invalid["command"]["state"] != "invalid" or any(invalid["command"]["applied"]):
            raise RuntimeError("Unsupported Twist axes did not cancel motion")
        final = self.run_for(2., twist())
        return {
            "passed": True, "command_topic": "/sim/xgoduck/cmd_vel",
            "forward_progress_m": progress, "explicit_stop_drift_m": explicit_drift,
            "explicit_stop_final_speed_m_s": stopped["planar_speed_m_s"],
            "arc_heading_change_rad": yaw_change,
            "configured_timeout_wall_s": configured_timeout,
            "publisher_removal_to_timeout_wall_s": timeout_delay,
            "timeout_stop_drift_m": timeout_drift,
            "timeout_stop_final_speed_m_s": settled["planar_speed_m_s"],
            "speed_limits_checked": True, "unsupported_axes_checked": True,
            "final_sim_time_s": final["time_s"], "fallen": final["fallen"],
            "observation_source": "MuJoCo ground truth via HTTP; no ROS odometry is fabricated",
            "phases": {name: state for name, state in (
                ("start", start), ("forward", moving), ("explicit_stop", stopped),
                ("arc", arc), ("timeout", expired), ("timeout_settled", settled),
                ("limited", limited), ("invalid", invalid), ("final", final),
            )},
        }

    def close(self):
        if self.publisher is not None:
            until = time.monotonic() + .25
            while time.monotonic() < until:
                self.publisher.publish(twist())
                rclpy.spin_once(self.node, timeout_sec=.05)
            self.node.destroy_publisher(self.publisher)
            self.publisher = None


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--url", default="http://127.0.0.1:8765")
    parser.add_argument("--phase-timeout", type=float, default=40.)
    args = parser.parse_args()
    if not math.isfinite(args.phase_timeout) or args.phase_timeout <= 0:
        parser.error("phase-timeout must be finite and positive")
    rclpy.init(args=[])
    node = Node("velocity_observer", namespace="/sim/xgoduck")
    check = VelocityCheck(node, args.url, args.phase_timeout)
    try:
        print(json.dumps(check.run(), indent=2, allow_nan=False))
    finally:
        check.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
