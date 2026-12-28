"""Lab geometry, obstacle-only robot contacts and an ideal body-mounted scanner."""
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import mujoco
import numpy as np

CONFIG = Path(__file__).resolve().parents[1] / "simulation/mujoco/lab_scene.json"


def load_scene():
    return json.loads(CONFIG.read_text())


def prepare_lab(scene, mode):
    if mode not in ("flat", "lab"):
        raise ValueError("scene must be flat or lab")
    config = load_scene()
    tree = ET.parse(scene)
    root = tree.getroot()
    trunk = root.find("worldbody/body[@name='trunk_base']")
    sensor = config["sensor"]
    ET.SubElement(trunk, "site", name=sensor["frame"],
                  pos=" ".join(map(str, sensor["position_m"])), size="0.008", group="1")
    if mode == "lab":
        # Bit 1: original foot/floor contacts. Bit 2: robot/obstacle contacts.
        # Robot pairs do not collide with each other; the walking floor model
        # remains unchanged. Explicit MJCF inertials keep mass/inertia unchanged.
        for body in trunk.iter("body"):
            foot = body.find("geom[@class='collision']")
            if foot is not None:
                foot.attrib.update(contype="3", conaffinity="0")
            else:
                visual = body.find("geom[@class='visual']")
                attrs = dict(visual.attrib)
                attrs.pop("class")
                attrs.update(name=body.get("name") + "_obstacle_collision",
                             contype="2", conaffinity="0", group="3", condim="1")
                ET.SubElement(body, "geom", **attrs)
        world = root.find("worldbody")
        for item in config["objects"]:
            parent = world
            pos = item["position_m"]
            if "motion" in item:
                parent = ET.SubElement(world, "body", name=item["name"], mocap="true",
                                       pos=" ".join(map(str, pos)))
                pos = (0, 0, 0)
            ET.SubElement(parent, "geom", name=item["name"], type="box",
                          pos=" ".join(map(str, pos)),
                          size=" ".join(str(v/2) for v in item["size_m"]),
                          rgba=" ".join(map(str, item["rgba"])), group="4",
                          contype="0", conaffinity="3", condim="1")
    tree.write(scene)
    return config


class LabScene:
    def __init__(self, model, config, mode):
        self.model, self.config, self.mode = model, config, mode
        self.site = model.site(config["sensor"]["frame"]).id
        self.objects = []
        self.moving = []
        if mode == "lab":
            for item in config["objects"]:
                self.objects.append((model.geom(item["name"]).id, item))
                if "motion" in item:
                    body = model.body(item["name"]).id
                    self.moving.append((int(model.body_mocapid[body]), item))
        self.sensor = config["sensor"]
        self.angles = -math.pi + np.arange(self.sensor["samples"]) * (2*math.pi/self.sensor["samples"])
        self.rays = np.column_stack((np.cos(self.angles), np.sin(self.angles), np.zeros(len(self.angles))))
        self.groups = np.array([1, 0, 0, 0, 1, 0], dtype=np.uint8)

    def update(self, data, seconds):
        for mocap, item in self.moving:
            pos = np.array(item["position_m"], dtype=float)
            motion = item["motion"]
            pos[motion["axis"]] += motion["amplitude_m"] * math.sin(2*math.pi*motion["frequency_hz"]*seconds)
            data.mocap_pos[mocap] = pos

    def sensor_pose(self, data):
        quaternion = np.zeros(4)
        mujoco.mju_mat2Quat(quaternion, data.site_xmat[self.site])
        return {"position_m": data.site_xpos[self.site].tolist(),
                "orientation_xyzw": quaternion[[1, 2, 3, 0]].tolist()}

    def boxes(self, data):
        result = []
        for geom, item in self.objects:
            quaternion = np.zeros(4)
            mujoco.mju_mat2Quat(quaternion, data.geom_xmat[geom])
            result.append({"name": item["name"], "position_m": data.geom_xpos[geom].tolist(),
                           "orientation_xyzw": quaternion[[1, 2, 3, 0]].tolist(),
                           "size_m": (2*self.model.geom_size[geom]).tolist(), "rgba": item["rgba"]})
        return result

    def scan(self, data):
        world_rays = self.rays @ data.site_xmat[self.site].reshape(3, 3).T
        distances = np.empty(len(self.angles))
        geom_ids = np.empty(len(self.angles), dtype=np.int32)
        mujoco.mj_multiRay(self.model, data, data.site_xpos[self.site], world_rays.ravel(),
                          self.groups, True, -1, geom_ids, distances, None,
                          len(self.angles), self.sensor["range_max_m"])
        missing = (distances < 0) | (distances > self.sensor["range_max_m"])
        too_close = (distances >= 0) & (distances < self.sensor["range_min_m"])
        distances[missing], distances[too_close] = math.inf, -math.inf
        return distances
