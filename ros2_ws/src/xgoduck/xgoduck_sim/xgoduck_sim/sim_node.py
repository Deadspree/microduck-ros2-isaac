"""Advance XGO physics, then publish its time and joint states."""
from pathlib import Path
import sys
import time

import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.clock import Clock as SchedulerClock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState, LaserScan
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray

from .web import BrowserView
from .velocity_command import VelocityCommand
from .frames import FrameProjection


class SimulationNode(Node):
    def __init__(self):
        super().__init__("mujoco_sim", namespace="/sim/xgoduck")
        self.simulation = self.web = None
        repo = Path(self.declare_parameter("repo_root", "/workspace").value).resolve()
        host = self.declare_parameter("web_host", "127.0.0.1").value
        port = self.declare_parameter("web_port", 8765).value
        web_enabled = self.declare_parameter(
            "web_enabled", True,
            ParameterDescriptor(read_only=True, description="Enable the optional HTTP camera and frame viewer"),
        ).value
        timeout = self.declare_parameter(
            "command_timeout_s", .5,
            ParameterDescriptor(read_only=True, description="Maximum command age in steady-clock seconds"),
        ).value
        self.commands = VelocityCommand(timeout)
        prefix = self.declare_parameter(
            "frame_prefix", "xgoduck",
            ParameterDescriptor(read_only=True, description="Prefix for odometry and robot TF frame IDs"),
        ).value
        self.frames = FrameProjection(prefix)
        scene = self.declare_parameter(
            "scene", "lab", ParameterDescriptor(read_only=True, description="lab obstacles or flat floor"),
        ).value
        self.publish_articulated_tf = self.declare_parameter(
            "publish_articulated_tf", True,
            ParameterDescriptor(read_only=True, description=(
                "Publish body-link TF when running standalone; launch disables this "
                "because robot_state_publisher owns articulated transforms")),
        ).value
        scripts = repo / "robots/xgoduck/scripts"
        if not (scripts / "xgoduck_simulation.py").is_file():
            raise ValueError(f"repo_root must point to this repository: {repo}")
        sys.path.insert(0, str(scripts))
        from xgoduck_simulation import CONTROL_DT, XgoSimulation

        self.joints = self.create_publisher(JointState, "joint_states", 10)
        self.clock = self.create_publisher(
            Clock, "/clock", QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.odometry = self.create_publisher(Odometry, "odom", 10)
        self.scans = self.create_publisher(LaserScan, "scan", qos_profile_sensor_data)
        self.scene_markers = self.create_publisher(
            MarkerArray, "scene", QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.last_scan_step = -1
        self.tf = TransformBroadcaster(self, qos=10)
        try:
            self.simulation = XgoSimulation(scene=scene)
            self.scan_ticks = round(1 / (self.simulation.scene.sensor["rate_hz"] * CONTROL_DT))
            if self.publish_articulated_tf:
                self.static_tf = StaticTransformBroadcaster(self)
                mount = TransformStamped()
                mount.header.frame_id, mount.child_frame_id = self.frames.frame("base_link"), self.frames.frame("lidar_link")
                p = mount.transform.translation
                p.x, p.y, p.z = self.simulation.scene.sensor["position_m"]
                mount.transform.rotation.w = 1.
                self.static_tf.sendTransform(mount)
            if web_enabled:
                self.web = BrowserView(host, port)
            self.started = time.monotonic()
            self.last_render = -float("inf")
            self.reported_fall = False
            self.velocity_subscription = self.create_subscription(
                Twist, "cmd_vel", self.receive_velocity, 1)
            self.publish(self.simulation.snapshot())
            # The physics driver must tick even when simulation time is zero.
            # Every other simulation consumer can use /clock normally.
            self.scheduler = SchedulerClock(clock_type=ClockType.STEADY_TIME)
            self.timer = self.create_timer(CONTROL_DT, self.tick, clock=self.scheduler)
        except Exception:
            self.close_resources()
            raise
        self.get_logger().info(
            f"XGO simulation ready; browser {'on ' + host + ':' + str(port) if web_enabled else 'disabled'}; "
            f"commands on {self.velocity_subscription.topic_name}; timeout {timeout:g} steady seconds"
        )

    def receive_velocity(self, message):
        linear, angular = message.linear, message.angular
        previous_reason = self.commands.reason
        accepted = self.commands.receive(
            (linear.x, linear.y, linear.z, angular.x, angular.y, angular.z), time.monotonic())
        if not accepted and previous_reason != self.commands.reason:
            self.get_logger().warning(f"Rejected cmd_vel: {self.commands.reason}; requesting zero travel")

    def publish(self, state):
        # Joint states, clock, odometry and TF describe the same MuJoCo instant.
        seconds, nanoseconds = divmod(round(state["time_s"] * 1_000_000_000), 1_000_000_000)
        clock = Clock()
        clock.clock.sec, clock.clock.nanosec = seconds, nanoseconds
        self.clock.publish(clock)
        joints = JointState()
        joints.header.stamp = clock.clock
        joints.name = state["names"]
        joints.position = state["positions_rad"]
        joints.velocity = state["velocities_rad_s"]
        # Effort is omitted: motor torque is not measured output-joint torque.
        self.joints.publish(joints)
        state["ros"] = projection = self.frames.build(state)
        values = projection["odometry"]
        odom = Odometry()
        odom.header.stamp = clock.clock
        odom.header.frame_id, odom.child_frame_id = values["frame_id"], values["child_frame_id"]
        odom.pose.pose.position.x, odom.pose.pose.position.y, odom.pose.pose.position.z = values["position_m"]
        q = odom.pose.pose.orientation
        q.x, q.y, q.z, q.w = values["orientation_xyzw"]
        velocity = odom.twist.twist.linear
        velocity.x, velocity.y, velocity.z = values["linear_velocity_m_s"]
        angular = odom.twist.twist.angular
        angular.x, angular.y, angular.z = values["angular_velocity_rad_s"]
        # Zero covariance describes ideal simulator truth, not a physical estimator.
        self.odometry.publish(odom)
        transforms = []
        for value in projection["transforms"]:
            if (not self.publish_articulated_tf
                    and value["child"] not in (self.frames.frame("base_footprint"),
                                               self.frames.frame("base_link"))):
                continue
            transform = TransformStamped()
            transform.header.stamp = clock.clock
            transform.header.frame_id, transform.child_frame_id = value["parent"], value["child"]
            p, q = transform.transform.translation, transform.transform.rotation
            p.x, p.y, p.z = value["translation_m"]
            q.x, q.y, q.z, q.w = value["rotation_xyzw"]
            transforms.append(transform)
        self.tf.sendTransform(transforms)
        from xgoduck_simulation import CONTROL_DT
        step = round(state["time_s"] / CONTROL_DT)
        if step % self.scan_ticks == 0 and step != self.last_scan_step:
            self.publish_scene(state, clock.clock)
            self.last_scan_step = step

    def publish_scene(self, state, stamp):
        sensor = self.simulation.scene.sensor
        scan = LaserScan()
        scan.header.stamp, scan.header.frame_id = stamp, self.frames.frame(sensor["frame"])
        angles = self.simulation.scene.angles
        scan.angle_min, scan.angle_max = float(angles[0]), float(angles[-1])
        scan.angle_increment = float(angles[1] - angles[0])
        scan.scan_time, scan.time_increment = 1./sensor["rate_hz"], 0.
        scan.range_min, scan.range_max = sensor["range_min_m"], sensor["range_max_m"]
        scan.ranges = self.simulation.scene.scan(self.simulation.data).tolist()
        self.scans.publish(scan)
        markers = MarkerArray()
        for index, box in enumerate(state["scene_boxes"]):
            marker = Marker()
            marker.header.stamp, marker.header.frame_id = stamp, self.frames.frame("odom")
            marker.ns, marker.id, marker.type, marker.action = "lab", index, Marker.CUBE, Marker.ADD
            marker.text = box["name"]
            p, q = marker.pose.position, marker.pose.orientation
            p.x, p.y, p.z = box["position_m"]
            q.x, q.y, q.z, q.w = box["orientation_xyzw"]
            marker.scale.x, marker.scale.y, marker.scale.z = box["size_m"]
            marker.color.r, marker.color.g, marker.color.b, marker.color.a = box["rgba"]
            markers.markers.append(marker)
        self.scene_markers.publish(markers)

    def tick(self):
        selection = self.commands.sample(
            time.monotonic(), ready=self.simulation.data.time >= 1., fallen=self.simulation.fallen)
        state = self.simulation.step(selection["applied"])
        if state["fallen"]:
            selection = self.commands.sample(time.monotonic(), fallen=True)
        state["command"] = selection
        self.publish(state)
        if state["fallen"] and not self.reported_fall:
            self.reported_fall = True
            self.get_logger().error("XGO fell; physics is frozen. Restart the lesson to retry.")
        now = time.monotonic()
        if self.web is None:
            return
        frame = None
        if now - self.last_render >= .1:
            frame = self.simulation.jpeg(self.web.camera())
            self.last_render = time.monotonic()
        elapsed = max(time.monotonic() - self.started, .001)
        state["realtime_factor"] = state["time_s"] / elapsed
        state["joint_topic"] = self.joints.topic_name
        state["command_topic"] = self.velocity_subscription.topic_name
        self.web.update(state, frame)

    def close_resources(self):
        if self.web is not None:
            self.web.close()
            self.web = None
        if self.simulation is not None:
            self.simulation.close()
            self.simulation = None

    def destroy_node(self):
        self.close_resources()
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = SimulationNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
