"""ROS 2 status bridge with opt-in, bounded ordinary-walking commands."""
import json
import time

from geometry_msgs.msg import Twist
import rclpy
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String

from .client import RuntimeClient, VelocityGate, ZERO, motion_problem


class XgoDuckBridge(Node):
    def __init__(self):
        super().__init__("xgoduck_bridge")
        # Parameters are startup-only: changing a ROS parameter cannot arm this adapter.
        self.declare_parameter("robot_url", "", ParameterDescriptor(read_only=True))
        motion = self.declare_parameter("enable_motion", False, ParameterDescriptor(read_only=True)).value is True
        self.declare_parameter("command_timeout_s", 0.3, ParameterDescriptor(read_only=True))
        timeout = self.declare_parameter(
            "http_timeout_s", .15 if motion else 1.0,
            ParameterDescriptor(read_only=True, description="Read-only requests allow up to 2 s; motion up to 0.25 s"),
        ).value
        self.client = RuntimeClient(
            self.get_parameter("robot_url").value,
            timeout=timeout, allow_motion=motion,
        )
        self.gate = VelocityGate(self.get_parameter("command_timeout_s").value)
        self.forwarded = False
        self.last_problem = None
        self.status_pub = self.create_publisher(String, "xgoduck/runtime_status", 1)
        self.bridge_pub = self.create_publisher(String, "xgoduck/bridge_status", 1)
        # Keep physical commands isolated from the simulation's /cmd_vel.
        self.create_subscription(Twist, "xgoduck/cmd_vel", self.on_velocity, 1)
        self.scheduler = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(.1 if motion else .5, self.tick, clock=self.scheduler)
        self.get_logger().info(
            f"XGO Duck: {self.client.url}; motion forwarding={self.client.allow_motion}"
        )

    def on_velocity(self, message):
        if not self.client.allow_motion:
            return
        try:
            if any(x != 0.0 for x in (message.linear.z, message.angular.x, message.angular.y)):
                raise ValueError("Only planar velocities are supported")
            self.gate.receive(
                (message.linear.x, message.linear.y, message.angular.z), time.monotonic()
            )
        except ValueError as exc:
            self.gate.invalidate()
            self.get_logger().warning(str(exc))

    def tick(self):
        problem = ""
        connected = False
        try:
            status = self.client.status()
            connected = True
            self.status_pub.publish(String(data=json.dumps(status, allow_nan=False)))
            problem = motion_problem(status)
            if self.client.allow_motion:
                values = self.gate.select(time.monotonic(), not problem)
                # Send a final neutral on a fault, then release the web input channel.
                if not problem or self.forwarded:
                    self.client.command(values)
                    self.forwarded = not problem
        except (OSError, ValueError) as exc:
            problem = str(exc)
            self.gate.invalidate()
        self.bridge_pub.publish(String(data=json.dumps({
            "connected": connected,
            "motion_enabled": self.client.allow_motion,
            "runtime_motion_ready": connected and not problem,
            "needs_neutral": self.gate.needs_neutral,
            "problem": problem,
        })))
        if problem != self.last_problem:
            if problem and (not connected or self.client.allow_motion):
                self.get_logger().warning(problem)
            elif problem:
                self.get_logger().info("Read-only connection; motion unavailable: " + problem)
            else:
                self.get_logger().info("Runtime ready")
            self.last_problem = problem

    def stop_motion(self):
        self.gate.invalidate()
        if self.client.allow_motion and self.forwarded:
            try:
                self.client.command(ZERO)
            except (OSError, ValueError):
                pass


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = XgoDuckBridge()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.stop_motion()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
