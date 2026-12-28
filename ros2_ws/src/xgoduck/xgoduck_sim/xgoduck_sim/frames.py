"""Project simulator truth into planar odometry and a connected body-frame tree."""
import math
import re


def unit_quaternion(q):
    if len(q) != 4 or not all(math.isfinite(v) for v in q):
        raise ValueError("Expected a finite XYZW quaternion")
    norm = math.sqrt(sum(v*v for v in q))
    if norm < 1e-12:
        raise ValueError("A quaternion must have nonzero norm")
    return [v/norm for v in q]


def multiply(a, b):
    x, y, z, w = a
    u, v, t, s = b
    return unit_quaternion([w*u+x*s+y*t-z*v, w*v-x*t+y*s+z*u,
                            w*t+x*v-y*u+z*s, w*s-x*u-y*v-z*t])


def inverse(q):
    x, y, z, w = unit_quaternion(q)
    return [-x, -y, -z, w]


def rotate(q, vector):
    x, y, z, w = unit_quaternion(q)
    a, b, c = vector
    return [
        (1-2*(y*y+z*z))*a + 2*(x*y-z*w)*b + 2*(x*z+y*w)*c,
        2*(x*y+z*w)*a + (1-2*(x*x+z*z))*b + 2*(y*z-x*w)*c,
        2*(x*z-y*w)*a + 2*(y*z+x*w)*b + (1-2*(x*x+y*y))*c,
    ]


def relative_pose(parent, child):
    q_inv = inverse(parent["orientation_xyzw"])
    delta = [b-a for a, b in zip(parent["position_m"], child["position_m"])]
    return {"position_m": rotate(q_inv, delta),
            "orientation_xyzw": multiply(q_inv, child["orientation_xyzw"])}


class FrameProjection:
    def __init__(self, prefix="xgoduck"):
        if not re.fullmatch(r"[A-Za-z][A-Za-z0-9_]*(?:/[A-Za-z][A-Za-z0-9_]*)*", prefix):
            raise ValueError("frame_prefix must contain nonempty frame-name segments without leading slashes")
        self.prefix = prefix

    def frame(self, suffix):
        return self.prefix + "/" + suffix

    def build(self, state):
        bodies = {body["name"]: body for body in state["bodies"]}
        if len(bodies) != len(state["bodies"]):
            raise ValueError("Body names must be unique")
        root = bodies["trunk_base"]
        forward = rotate(root["orientation_xyzw"], [1., 0., 0.])
        fx, fy, fz = forward
        horizontal_squared = fx*fx + fy*fy
        if horizontal_squared < 1e-10:
            raise ValueError("Planar heading is undefined with a vertical body X axis")
        yaw = math.atan2(fy, fx)
        yaw_q = [0., 0., math.sin(yaw/2), math.cos(yaw/2)]
        footprint = {"position_m": [*root["position_m"][:2], 0.], "orientation_xyzw": yaw_q}
        vx, vy, _ = state["root_linear_velocity_world_m_s"]
        wx, wy, wz = state["root_angular_velocity_world_rad_s"]
        # Heading derivative from d(forward)/dt = omega_world cross forward.
        dfx, dfy = wy*fz-wz*fy, wz*fx-wx*fz
        yaw_rate = (fx*dfy-fy*dfx)/horizontal_squared
        c, s = math.cos(yaw), math.sin(yaw)
        odometry = {
            "frame_id": self.frame("odom"), "child_frame_id": self.frame("base_footprint"),
            "position_m": footprint["position_m"], "orientation_xyzw": yaw_q,
            "linear_velocity_m_s": [c*vx+s*vy, -s*vx+c*vy, 0.],
            "angular_velocity_rad_s": [0., 0., yaw_rate],
            "source": "mujoco_ground_truth", "yaw_rad": yaw,
        }
        transforms = []

        def append(parent, child, pose):
            transforms.append({"parent": self.frame(parent), "child": self.frame(child),
                               "translation_m": pose["position_m"],
                               "rotation_xyzw": unit_quaternion(pose["orientation_xyzw"])})

        append("odom", "base_footprint", footprint)
        append("base_footprint", "base_link", relative_pose(footprint, root))
        aliases = {name: "base_link" if name == "trunk_base" else body["joint"] + "_link"
                   for name, body in bodies.items()}
        if len(set(aliases.values())) != len(aliases):
            raise ValueError("Each body must have a unique frame")
        for name, body in bodies.items():
            if name != "trunk_base":
                parent = body["parent"]
                append(aliases[parent], aliases[name], relative_pose(bodies[parent], body))
        return {"stamp_ns": round(state["time_s"] * 1_000_000_000),
                "odometry": odometry, "transforms": transforms}
