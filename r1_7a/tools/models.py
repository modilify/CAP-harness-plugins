# Copyright (c) 2026 Modilify
# SPDX-License-Identifier: AGPL-3.0-only

"""Regenerate both CAP modules with: python r1_7a/tools/models.py <SDK root>."""

import argparse
import tarfile
from pathlib import Path, PurePosixPath
from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np

PLUGIN = Path(__file__).resolve().parents[1]
LINKS = ["base_link", *(f"Link{i}" for i in range(1, 8))]
OVERLAPS = [("base_link", "Link1"), ("Link2", "Link4"), ("Link5", "Link7")]


def convert(archive, side, member):
    robot = ET.fromstring(archive.extractfile(member).read())
    links = robot.findall("link")
    joints = robot.findall("joint")
    if [link.get("name") for link in links] != LINKS or len(joints) != 7:
        raise ValueError(f"Unexpected link layout in {member.name}")

    model = ET.Element("mujoco", model=f"R1-7A {side}")
    model.append(
        ET.Comment(" Generated from the R1-7A SDK by r1_7a/tools/models.py. ")
    )
    ET.SubElement(model, "compiler", angle="radian")
    defaults = ET.SubElement(model, "default")
    visual_cls = ET.SubElement(defaults, "default", {"class": "visual"})
    ET.SubElement(
        visual_cls,
        "geom",
        type="mesh",
        contype="0",
        conaffinity="0",
        group="2",
        mass="0",
    )
    collision_cls = ET.SubElement(defaults, "default", {"class": "collision"})
    ET.SubElement(collision_cls, "geom", type="mesh", group="3")
    assets = ET.SubElement(model, "asset")
    ET.SubElement(
        assets,
        "material",
        name="anodized_body",
        rgba="0.82 0.84 0.88 1",
        metallic="0.35",
        roughness="0.32",
    )
    ET.SubElement(
        assets,
        "material",
        name="joint_dark",
        rgba="0.22 0.24 0.29 1",
        metallic="0.45",
        roughness="0.35",
    )
    ET.SubElement(
        assets,
        "material",
        name="wrist_alloy",
        rgba="0.76 0.79 0.85 1",
        metallic="0.55",
        roughness="0.28",
    )
    parent = ET.SubElement(model, "worldbody")
    contact = ET.SubElement(model, "contact")
    contact.append(ET.Comment(" Exclude convex hull overlaps at URDF zero. "))
    for a, b in OVERLAPS:
        ET.SubElement(contact, "exclude", body1=a, body2=b)
    actuators = ET.SubElement(model, "actuator")
    parent.append(
        ET.Comment(
            " joint user = URDF speed limit (rad/s). Damping is for simulation. "
        )
    )
    meshes = {}
    for i, link in enumerate(links):
        name = LINKS[i]
        body = ET.SubElement(parent, "body", name=name)
        if i:
            joint = joints[i - 1]
            if (
                joint.get("name") != f"J{i}"
                or joint.get("type") != "revolute"
                or joint.find("parent").get("link") != LINKS[i - 1]
                or joint.find("child").get("link") != name
            ):
                raise ValueError(f"Unexpected joint at {name}")
            origin = joint.find("origin")
            body.set("pos", origin.get("xyz"))
            # Store fixed-axis URDF RPY as quaternions to survive MJCF attachment.
            if origin.get("rpy") != "0 0 0":
                quat = np.empty(4)
                mj.mju_euler2Quat(
                    quat, np.fromstring(origin.get("rpy"), sep=" "), "XYZ"
                )
                body.set("quat", " ".join(f"{v:.15g}" for v in quat))
            limit = joint.find("limit").attrib
            span = f"{limit['lower']} {limit['upper']}"
            ET.SubElement(
                body,
                "joint",
                name=f"J{i}",
                type="hinge",
                axis=joint.find("axis").get("xyz"),
                range=span,
                user=limit["velocity"],
                damping="2",
            )
            ET.SubElement(
                actuators,
                "position",
                name=f"target_J{i}",
                joint=f"J{i}",
                kp="60",
                kv="0.5",
                ctrlrange=span,
                forcerange=f"-{limit['effort']} {limit['effort']}",
            )

        # This SDK supplies one co-located visual/collision mesh per link.
        mesh = link.find("visual/geometry/mesh").attrib
        if (
            link.find("inertial/origin").get("rpy") != "0 0 0"
            or any(
                link.find(f"{key}/origin").attrib != {"xyz": "0 0 0", "rpy": "0 0 0"}
                for key in ("visual", "collision")
            )
            or link.find("collision/geometry/mesh").attrib != mesh
            or "scale" in mesh
            or PurePosixPath(mesh["filename"]).name != f"{name}.STL"
        ):
            raise ValueError(f"Unsupported geometry or inertia frame at {name}")
        inertia = link.find("inertial/inertia").attrib
        ET.SubElement(
            body,
            "inertial",
            pos=link.find("inertial/origin").get("xyz"),
            mass=link.find("inertial/mass").get("value"),
            fullinertia=" ".join(
                inertia[k] for k in ("ixx", "iyy", "izz", "ixy", "ixz", "iyz")
            ),
        )
        vis_file = f"{side}/visual/{name}.stl"
        col_file = f"{side}/collision/{name}_col.stl"
        for filename in (vis_file, col_file):
            meshes[filename] = (PLUGIN / filename).read_bytes()
        ET.SubElement(assets, "mesh", name=f"{name}_vis", file=vis_file)
        ET.SubElement(assets, "mesh", name=f"{name}_col", file=col_file)
        material = (
            "joint_dark"
            if name in ("base_link", "Link1", "Link6")
            else "wrist_alloy"
            if name == "Link7"
            else "anodized_body"
        )
        ET.SubElement(body, "geom", {"class": "visual"}, mesh=f"{name}_vis", material=material)
        ET.SubElement(body, "geom", {"class": "collision"}, mesh=f"{name}_col")
        parent = body
    ET.SubElement(parent, "body", name="mount")
    ET.indent(model)
    xml = ET.tostring(model, encoding="unicode") + "\n"
    mj.MjModel.from_xml_string(xml, assets=meshes)
    (PLUGIN / f"{side}.xml").write_text(xml, encoding="utf-8", newline="\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("sdk", type=Path)
    with tarfile.open(parser.parse_args().sdk / "urdf/URDF_R1-7A.tar.gz") as archive:
        for side, prefix in (
            ("right", "R1_Robotic_Arm_R_"),
            ("left", "R1_Robotic_Arm_L_"),
        ):
            (member,) = [
                m
                for m in archive.getmembers()
                if m.name.startswith(prefix)
                and "/urdf/" in m.name
                and m.name.endswith(".urdf")
            ]
            convert(archive, side, member)
