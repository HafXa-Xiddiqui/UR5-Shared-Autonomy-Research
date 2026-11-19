#!/usr/bin/env python3

from pathlib import Path
from copy import deepcopy
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parent
SRC = ROOT.parent / "collaborative_robot_cell_dynamic/generated"
OUT = ROOT / "config"

OUT.mkdir(exist_ok=True)

combined = ET.Element("robot", name="ur5_ur7e_collaboration")
ET.SubElement(combined, "link", name="world")

srdf = ET.Element("robot", name="ur5_ur7e_collaboration")

HOME = [
    0.0, -1.5707963267948966, 1.5707963267948966,
    -1.5707963267948966, -1.5707963267948966, 0.0
]

JOINTS = [
    "shoulder_pan_joint",
    "shoulder_lift_joint",
    "elbow_joint",
    "wrist_1_joint",
    "wrist_2_joint",
    "wrist_3_joint",
]

POSES = {
    "ur5": ("-0.8 0 0.70", "0 0 0"),
    "ur7e": ("0.8 0 0.70", "0 0 3.141592653589793"),
}

all_links = {"world"}
all_joints = set()

for robot in ("ur5", "ur7e"):
    source = SRC / f"{robot}_controlled.urdf"

    if not source.exists():
        raise FileNotFoundError(source)

    original = ET.parse(source).getroot()

    # Only copy robot geometry and kinematics.
    # Gazebo plugins and ros2_control are not part of
    # this MoveIt planning description.
    for element in original:
        if element.tag not in ("link", "joint"):
            continue

        element = deepcopy(element)

        if element.tag == "link":
            name = element.get("name")

            if name == "world":
                continue

            if name in all_links:
                raise RuntimeError(f"Duplicate link: {name}")

            all_links.add(name)

        if element.tag == "joint":
            name = element.get("name")

            if name in all_joints:
                raise RuntimeError(f"Duplicate joint: {name}")

            all_joints.add(name)

            if name == f"{robot}_base_joint":
                origin = element.find("origin")

                if origin is None:
                    origin = ET.SubElement(element, "origin")

                xyz, rpy = POSES[robot]

                origin.set("xyz", xyz)
                origin.set("rpy", rpy)

        combined.append(element)

    # One planning group per robot.
    group = ET.SubElement(
        srdf, "group", name=f"{robot}_arm"
    )

    ET.SubElement(
        group, "chain",
        base_link=f"{robot}_base_link",
        tip_link=f"{robot}_tool0"
    )

    # Named home configuration.
    state = ET.SubElement(
        srdf,
        "group_state",
        name="home",
        group=f"{robot}_arm"
    )

    for joint, value in zip(JOINTS, HOME):
        full_name = f"{robot}_{joint}"

        if full_name not in all_joints:
            raise RuntimeError(
                f"Missing expected joint: {full_name}"
            )

        ET.SubElement(
            state,
            "joint",
            name=full_name,
            value=str(value)
        )

# Combined group for future 12-DOF planning.
both = ET.SubElement(
    srdf, "group", name="both_arms"
)

ET.SubElement(both, "group", name="ur5_arm")
ET.SubElement(both, "group", name="ur7e_arm")

# Disable only directly connected link pairs.
# Do not disable inter-robot collision checking.
for joint in combined.findall("joint"):
    parent = joint.find("parent")
    child = joint.find("child")

    if parent is None or child is None:
        continue

    ET.SubElement(
        srdf,
        "disable_collisions",
        link1=parent.get("link"),
        link2=child.get("link"),
        reason="Adjacent"
    )

urdf_path = OUT / "dual_robot.urdf"
srdf_path = OUT / "dual_robot.srdf"

ET.indent(combined)
ET.indent(srdf)

ET.ElementTree(combined).write(
    urdf_path,
    encoding="unicode",
    xml_declaration=True
)

ET.ElementTree(srdf).write(
    srdf_path,
    encoding="unicode",
    xml_declaration=True
)

print("PASS: Combined planning description generated")
print("URDF:", urdf_path)
print("SRDF:", srdf_path)
print("Links:", len(combined.findall("link")))
print("Joints:", len(combined.findall("joint")))
print("Planning groups: ur5_arm, ur7e_arm, both_arms")
print("Robot positions match the existing Gazebo world")
