"""Independent URDF forward kinematics for description validation, without ROS."""
import math
import xml.etree.ElementTree as ET

from .frames import multiply


def rpy_quaternion(rpy):
    roll, pitch, yaw = rpy
    sr, sp, sy = [math.sin(v/2) for v in (roll, pitch, yaw)]
    cr, cp, cy = [math.cos(v/2) for v in (roll, pitch, yaw)]
    return [sr*cp*cy-cr*sp*sy, cr*sp*cy+sr*cp*sy,
            cr*cp*sy-sr*sp*cy, cr*cp*cy+sr*sp*sy]


class RobotDescription:
    def __init__(self, xml):
        self.root = ET.fromstring(xml)
        self.links = {link.get("name") for link in self.root.findall("link")}
        self.joints = self.root.findall("joint")
        self.movable = [j for j in self.joints if j.get("type") == "revolute"]
        self.fixed = [j for j in self.joints if j.get("type") == "fixed"]
        if (self.root.tag != "robot" or len(self.links) != 16
                or len(self.movable) != 14 or len(self.fixed) != 1):
            raise ValueError("Expected 15 XGO links plus virtual lidar, 14 revolute joints and one fixed mount")
        children = [j.find("child").get("link") for j in self.joints]
        if len(set(children)) != 15 or self.links - set(children) != {"base_link"}:
            raise ValueError("Expected a tree rooted at base_link")
        self.meshes = [m.get("filename") for m in self.root.findall(".//visual/geometry/mesh")]

    def transforms(self, positions):
        result = []
        for joint in self.joints:
            origin = joint.find("origin")
            translation = [float(v) for v in origin.get("xyz").split()]
            rotation = rpy_quaternion([float(v) for v in origin.get("rpy").split()])
            motion = [0., 0., 0., 1.]
            if joint.get("type") == "revolute":
                axis = [float(v) for v in joint.find("axis").get("xyz").split()]
                norm = math.sqrt(sum(v*v for v in axis))
                half = positions[joint.get("name")] / 2
                motion = [v*math.sin(half)/norm for v in axis] + [math.cos(half)]
            result.append({"parent": joint.find("parent").get("link"),
                           "child": joint.find("child").get("link"),
                           "translation_m": translation,
                           "rotation_xyzw": multiply(rotation, motion)})
        return result
