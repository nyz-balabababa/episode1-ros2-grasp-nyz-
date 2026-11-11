"""URDF -> MuJoCo scene. Preserve manufacturer frames, inertias and joint limits."""
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
from scipy.spatial.transform import Rotation


def numbers(value):
    return np.fromstring(value, sep=" ")


def fmt(values):
    return " ".join(f"{v:.12g}" for v in values)


def origin(element):
    o = element.find("origin")
    if o is None:
        return {"pos": "0 0 0", "quat": "1 0 0 0"}
    q = Rotation.from_euler("xyz", numbers(o.get("rpy", "0 0 0"))).as_quat()
    return {"pos": o.get("xyz", "0 0 0"), "quat": fmt(q[[3, 0, 1, 2]])}


def build_scene(urdf_path, output):
    urdf_path, output = Path(urdf_path).resolve(), Path(output).resolve()
    urdf = ET.parse(urdf_path).getroot()
    links = {e.get("name"): e for e in urdf.findall("link")}
    joints = urdf.findall("joint")
    if len(joints) != 6 or set(links) != {"base_link", *(f"link{i}" for i in range(1, 7))}:
        raise ValueError("This importer expects the manufacturer's Episode1 six-joint model")
    scene = ET.Element("mujoco", model="Episode1 manufacturer URDF + assumed parallel gripper")
    ET.SubElement(scene, "compiler", angle="radian", autolimits="true", inertiafromgeom="false")
    ET.SubElement(scene, "option", timestep="0.002", integrator="implicitfast", cone="elliptic", iterations="80")
    visual = ET.SubElement(scene, "visual")
    ET.SubElement(visual, "global", offwidth="960", offheight="720")
    asset = ET.SubElement(scene, "asset")
    ET.SubElement(asset, "texture", name="floor_tex", type="2d", builtin="checker", width="256", height="256",
                  rgb1="0.16 0.20 0.26", rgb2="0.20 0.25 0.32")
    ET.SubElement(asset, "material", name="floor_mat", texture="floor_tex", texrepeat="4 4", reflectance="0.1")
    default = ET.SubElement(scene, "default")
    ET.SubElement(default, "joint", damping="2", armature="0.02")
    ET.SubElement(default, "geom", friction="1.2 0.01 0.001", solref="0.006 1", solimp="0.95 0.99 0.001")
    world = ET.SubElement(scene, "worldbody")
    ET.SubElement(world, "light", pos="0.2 -0.5 1.5", dir="0 0 -1", diffuse="0.8 0.8 0.8")
    ET.SubElement(world, "geom", name="table", type="plane", size="1 1 .05", material="floor_mat")
    ET.SubElement(world, "camera", name="front", pos="0.8 -0.8 0.65", xyaxes=".707 .707 0 -.35 .35 .868", fovy="48")
    ET.SubElement(world, "camera", name="overhead", pos=".18 0 1.0", xyaxes="1 0 0 0 1 0", fovy="50")
    bodies = {"base_link": ET.SubElement(world, "body", name="base_link")}
    actuators = ET.SubElement(scene, "actuator")
    for link_name, link in links.items():
        if link_name != "base_link":
            joint = next(j for j in joints if j.find("child").get("link") == link_name)
            parent = joint.find("parent").get("link")
            body = ET.SubElement(bodies[parent], "body", name=link_name, gravcomp="1", **origin(joint))
            bodies[link_name] = body
            limit = joint.find("limit")
            ET.SubElement(body, "joint", name=joint.get("name"), type="hinge", axis=joint.find("axis").get("xyz"),
                          range=f"{limit.get('lower')} {limit.get('upper')}")
            idx = int(link_name[-1]) - 1
            force = [40, 35, 25, 10, 8, 4][idx]
            ET.SubElement(actuators, "position", name=f"servo{idx + 1}", joint=joint.get("name"), kp="200", kv="20",
                          forcerange=f"{-force} {force}", ctrlrange=f"{limit.get('lower')} {limit.get('upper')}")
        body = bodies[link_name]
        inertia = link.find("inertial")
        tensor = inertia.find("inertia")
        # Manufacturer inertial rpy is zero. Refuse silently rotated inertia tensors.
        if np.linalg.norm(numbers(inertia.find("origin").get("rpy", "0 0 0"))) > 1e-10:
            raise ValueError("Nonzero inertia rotation needs explicit tensor transform")
        ET.SubElement(body, "inertial", pos=inertia.find("origin").get("xyz"), mass=inertia.find("mass").get("value"),
                      fullinertia=" ".join(tensor.get(k) for k in ("ixx", "iyy", "izz", "ixy", "ixz", "iyz")))
        mesh = link.find("visual/geometry/mesh")
        mesh_path = (urdf_path.parent / mesh.get("filename")).resolve()
        ET.SubElement(asset, "mesh", name=link_name, file=str(mesh_path))
        ET.SubElement(body, "geom", name=f"visual_{link_name}", type="mesh", mesh=link_name,
                      rgba=".82 .86 .90 1", contype="0", conaffinity="0", **origin(link.find("visual")))
        # Collision uses the vendor's collision mesh where provided (MuJoCo convex hull).
        collision = link.find("collision")
        if collision is not None:
            cm = collision.find("geometry/mesh")
            if cm is not None:
                ET.SubElement(asset, "mesh", name=f"collision_{link_name}", file=str((urdf_path.parent / cm.get('filename')).resolve()))
                ET.SubElement(body, "geom", name=f"arm_{link_name}", type="mesh", mesh=f"collision_{link_name}",
                              rgba="0 0 0 0", group="3", **origin(collision))
    tool = ET.SubElement(bodies["link6"], "body", name="gripper", pos="0 0 .018", gravcomp="1")
    ET.SubElement(tool, "inertial", pos="0 0 .02", mass=".12", diaginertia=".0001 .0001 .0001")
    ET.SubElement(tool, "geom", name="palm", type="box", size=".045 .018 .012", pos="0 0 .012", rgba=".12 .15 .2 1")
    ET.SubElement(tool, "site", name="tcp", pos="0 0 .075", size=".003", rgba="0 1 0 1")
    ET.SubElement(tool, "camera", name="wrist", pos="0 -.055 .02", xyaxes="1 0 0 0 -.94 .342", fovy="75")
    for sign, name in ((1, "left"), (-1, "right")):
        finger = ET.SubElement(tool, "body", name=f"{name}_finger", pos=f"{sign * .006} 0 .058", gravcomp="1")
        ET.SubElement(finger, "joint", name=f"{name}_slide", type="slide", axis=f"{sign} 0 0", range="0 .03", damping="1", armature=".001")
        ET.SubElement(finger, "inertial", pos="0 0 0", mass=".025", diaginertia=".00001 .00001 .00001")
        ET.SubElement(finger, "geom", name=f"{name}_pad", type="box", size=".006 .015 .034", rgba=".2 .25 .3 1", friction="2 .02 .001")
        ET.SubElement(actuators, "position", name=f"{name}_grip", joint=f"{name}_slide", kp="120", kv="4", ctrlrange="0 .03", forcerange="-8 8")
    cube = ET.SubElement(world, "body", name="object", pos=".24 0 .015")
    ET.SubElement(cube, "freejoint", name="object_free")
    ET.SubElement(cube, "inertial", pos="0 0 0", mass=".025", diaginertia=".00000375 .00000375 .00000375")
    ET.SubElement(cube, "geom", name="object_geom", type="box", size=".015 .015 .015", rgba=".85 .16 .1 1", friction="2 .02 .001")
    # Explicit adjacent-body exclusions, including fixed palm/finger overlaps.
    contact = ET.SubElement(scene, "contact")
    for joint in joints:
        ET.SubElement(contact, "exclude", body1=joint.find("parent").get("link"), body2=joint.find("child").get("link"))
    ET.SubElement(contact, "exclude", body1="link6", body2="gripper")
    ET.SubElement(contact, "exclude", body1="gripper", body2="left_finger")
    ET.SubElement(contact, "exclude", body1="gripper", body2="right_finger")
    ET.indent(scene)
    output.parent.mkdir(parents=True, exist_ok=True)
    ET.ElementTree(scene).write(output, encoding="utf-8", xml_declaration=True)
    return output
