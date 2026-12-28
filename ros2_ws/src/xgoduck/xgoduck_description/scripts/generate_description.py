#!/usr/bin/env python3
"""Generate the visualization URDF from verified MJCF; never download inputs."""
import argparse
from copy import deepcopy
import hashlib
import json
import math
from pathlib import Path
import shutil
import xml.etree.ElementTree as ET

PACKAGE = Path(__file__).resolve().parents[1]
ROBOT = "src/mjlab_microduck/robot/xgoduck"


def numbers(value):
    return [float(v) for v in value.split()]


def text(values):
    return " ".join(format(v, ".17g") for v in values)


def rpy(quaternion):
    w, x, y, z = quaternion
    norm = math.sqrt(w*w+x*x+y*y+z*z)
    w, x, y, z = [v/norm for v in (w, x, y, z)]
    return [math.atan2(2*(w*x+y*z), 1-2*(x*x+y*y)),
            math.asin(max(-1., min(1., 2*(w*y-z*x)))),
            math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z))]


def verified_inputs(repo):
    lock = json.loads((repo / "robots/xgoduck/sources.lock.json").read_text())
    source = next(s for s in lock["sources"] if s["repo"] == "LuwuDynamics/xgoduck_rl")
    base = repo / "reference" / source["directory"]
    names = ["LICENSE", f"{ROBOT}/robot_walk_backlash.xml"]
    names += sorted(n for n in source["files"] if n.startswith(f"{ROBOT}/assets/"))
    for name in names:
        path = base / name
        if path.is_symlink() or any(p.is_symlink() for p in path.parents):
            raise ValueError(f"Refusing symlink input: {path}")
        content = path.read_bytes()
        digest = hashlib.sha1(f"blob {len(content)}\0".encode() + content,
                              usedforsecurity=False).hexdigest()
        if digest != source["files"][name]:
            raise ValueError(f"Input differs from source lock: {name}")
    return base, source


def generate(repo):
    base, source = verified_inputs(repo)
    mjcf = ET.parse(base / ROBOT / "robot_walk_backlash.xml").getroot()
    # This conversion intentionally supports only the reviewed manufacturer model.
    # Fail rather than silently approximate new joint/mesh conventions.
    if mjcf.find("compiler").get("angle") != "radian":
        raise ValueError("Expected radian MJCF")
    meshes = {}
    for mesh in mjcf.findall("asset/mesh"):
        name = mesh.get("name", Path(mesh.get("file")).stem)
        if set(mesh.attrib) - {"name", "file", "scale"}:
            raise ValueError("Unsupported mesh transform")
        meshes[name] = mesh
    robot = ET.Element("robot", name="xgoduck")
    robot.append(ET.Comment(f" Generated from xgoduck_rl {source['commit']}; see NOTICE.md. "))
    robot.append(ET.Comment(" Visualization only: effective motor + backlash angles; no independent beak. "))
    material = ET.SubElement(robot, "material", name="xgo_shell")
    ET.SubElement(material, "color", rgba="0.78 0.83 0.88 1")
    backlash = mjcf.find(".//default[@class='backlash']/joint")
    play = numbers(backlash.get("range"))
    joint_names = []

    def visit(body, parent=None):
        driven = [j for j in body.findall("joint") if j.get("class") == "chosen_actuator"]
        link_name = "base_link" if parent is None else driven[0].get("name") + "_link"
        link = ET.SubElement(robot, "link", name=link_name)
        for geom in body.findall("geom"):
            # The source has explicit floor contacts only on the two feet.
            if geom.get("class") not in ("visual", "collision"):
                continue
            mesh = meshes[geom.get("mesh")]
            element = ET.SubElement(link, "visual" if geom.get("class") == "visual" else "collision")
            ET.SubElement(element, "origin", xyz=geom.get("pos", "0 0 0"),
                          rpy=text(rpy(numbers(geom.get("quat", "1 0 0 0")))))
            geometry = ET.SubElement(element, "geometry")
            filename = mesh.get("file")
            if Path(filename).name != filename:
                raise ValueError("Expected flat, verified STL paths")
            ET.SubElement(geometry, "mesh", filename=f"package://xgoduck_description/meshes/{filename}",
                          scale=mesh.get("scale", "1 1 1"))
            if element.tag == "visual":
                ET.SubElement(element, "material", name="xgo_shell")
        if link.find("collision") is None:
            collision = deepcopy(link.find("visual"))
            collision.tag = "collision"
            collision.remove(collision.find("material"))
            link.append(collision)
        if parent is not None:
            if len(driven) != 1 or len(body.findall("joint")) != 2:
                raise ValueError("Expected one motor and one passive hinge per body")
            motor = driven[0]
            passive = body.find(f"joint[@name='passive_{motor.get('name')}_backlash']")
            if (passive is None or passive.get("axis") != motor.get("axis")
                    or any(j.get("pos", "0 0 0") != "0 0 0" or float(j.get("ref", "0")) != 0
                           for j in (motor, passive))):
                raise ValueError("Effective angles require coincident coaxial, zero-reference hinges")
            joint_names.append(motor.get("name"))
            joint = ET.SubElement(robot, "joint", name=motor.get("name"), type="revolute")
            ET.SubElement(joint, "parent", link=parent)
            ET.SubElement(joint, "child", link=link_name)
            ET.SubElement(joint, "origin", xyz=body.get("pos", "0 0 0"),
                          rpy=text(rpy(numbers(body.get("quat", "1 0 0 0")))))
            ET.SubElement(joint, "axis", xyz=motor.get("axis"))
            low, high = numbers(motor.get("range"))
            # These required URDF fields are deliberately zero: not control limits.
            # Joint positions still display normally; dynamics remain in MuJoCo.
            ET.SubElement(joint, "limit", lower=text([low+play[0]]), upper=text([high+play[1]]),
                          effort="0", velocity="0")
        for child in body.findall("body"):
            visit(child, link_name)

    roots = mjcf.findall("worldbody/body")
    if len(roots) != 1 or roots[0].get("name") != "trunk_base":
        raise ValueError("Expected the XGO trunk root")
    visit(roots[0])
    expected = [a.get("joint") for a in mjcf.findall("actuator/position")]
    if joint_names != expected or len(joint_names) != 14 or len(meshes) != 15:
        raise ValueError("Expected the 14-joint, 15-mesh XGO walking model")
    sensor = json.loads((repo / "robots/xgoduck/simulation/mujoco/lab_scene.json").read_text())["sensor"]
    link = ET.SubElement(robot, "link", name=sensor["frame"])
    visual = ET.SubElement(link, "visual")
    ET.SubElement(ET.SubElement(visual, "geometry"), "cylinder", radius="0.018", length="0.016")
    color = ET.SubElement(visual, "material", name="virtual_sensor")
    ET.SubElement(color, "color", rgba="0.15 0.8 0.85 1")
    joint = ET.SubElement(robot, "joint", name="lidar_mount", type="fixed")
    ET.SubElement(joint, "parent", link="base_link")
    ET.SubElement(joint, "child", link=sensor["frame"])
    ET.SubElement(joint, "origin", xyz=text(sensor["position_m"]), rpy="0 0 0")
    ET.indent(robot, space="  ")
    return ET.tostring(robot, encoding="unicode", xml_declaration=True) + "\n", base / ROBOT / "assets"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--repo-root", type=Path, default=PACKAGE.parents[3])
    parser.add_argument("--check", action="store_true", help="Verify checked-in URDF without rewriting it")
    parser.add_argument("--mesh-dir", type=Path, help="Copy verified meshes into a build directory")
    args = parser.parse_args()
    content, assets = generate(args.repo_root.resolve())
    urdf = PACKAGE / "urdf/xgoduck.urdf"
    if args.check:
        if urdf.read_text() != content:
            raise ValueError("URDF differs from pinned MJCF; regenerate and review the change")
    else:
        urdf.parent.mkdir(parents=True, exist_ok=True)
        urdf.write_text(content)
    if args.mesh_dir:
        args.mesh_dir.mkdir(parents=True, exist_ok=True)
        # Only copy the mesh files referenced by the generated description.
        for mesh in ET.fromstring(content).findall(".//visual/geometry/mesh"):
            name = Path(mesh.get("filename")).name
            shutil.copyfile(assets / name, args.mesh_dir / name)
    print("Verified XGO description: 15 robot links + virtual lidar, 14 effective joints, 15 meshes")


if __name__ == "__main__":
    main()
