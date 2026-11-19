#!/usr/bin/env python3

from pathlib import Path
import importlib.util
import math
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
MODELS = ROOT / "generated"
CONFIG = ROOT / "config"

# Reuse our existing gripper generator
GRIPPER_SCRIPT = (
    ROOT.parent
    / "collaborative_robot_cell"
    / "scripts"
    / "build_scene.py"
)

spec = importlib.util.spec_from_file_location(
    "existing_scene", GRIPPER_SCRIPT
)

scene = importlib.util.module_from_spec(spec)
spec.loader.exec_module(scene)

JOINTS = [
    "shoulder_pan_joint",
    "shoulder_lift_joint",
    "elbow_joint",
    "wrist_1_joint",
    "wrist_2_joint",
    "wrist_3_joint",
]

HOME = [
    0.0,
    -math.pi / 2,
    math.pi / 2,
    -math.pi / 2,
    -math.pi / 2,
    0.0,
]


def prepare_robot(robot_name):

    source = MODELS / f"{robot_name}_dynamic.urdf"
    output = MODELS / f"{robot_name}_controlled.urdf"
    controller_yaml = CONFIG / f"{robot_name}_controllers.yaml"

    if not source.is_file():
        raise FileNotFoundError(source)

    if not controller_yaml.is_file():
        raise FileNotFoundError(controller_yaml)

    tree = ET.parse(source)
    robot = tree.getroot()

    if robot.find("ros2_control") is not None:
        raise RuntimeError(
            "Unexpected existing ros2_control configuration"
        )

    prefix = robot_name + "_"

    # Reuse the simple two-finger gripper
    scene.add_gripper(robot, prefix)

    # Gazebo hardware interface
    control = ET.SubElement(
        robot,
        "ros2_control",
        name=f"{robot_name}_gazebo_system",
        type="system",
    )

    hardware = ET.SubElement(control, "hardware")

    ET.SubElement(hardware, "plugin").text = (
        "gz_ros2_control/GazeboSimSystem"
    )

    for suffix, position in zip(JOINTS, HOME):

        joint_name = prefix + suffix

        if robot.find(
            f"./joint[@name='{joint_name}']"
        ) is None:
            raise RuntimeError(
                f"Missing robot joint: {joint_name}"
            )

        joint = ET.SubElement(
            control, "joint", name=joint_name
        )

        ET.SubElement(
            joint, "command_interface", name="position"
        )

        state = ET.SubElement(
            joint, "state_interface", name="position"
        )

        ET.SubElement(
            state, "param", name="initial_value"
        ).text = str(position)

        ET.SubElement(
            joint, "state_interface", name="velocity"
        )

    # Gazebo control plugin
    gazebo = ET.SubElement(robot, "gazebo")

    plugin = ET.SubElement(
        gazebo,
        "plugin",
        filename="libgz_ros2_control-system.so",
        name="gz_ros2_control::GazeboSimROS2ControlPlugin",
    )

    ET.SubElement(
        plugin, "parameters"
    ).text = str(controller_yaml.resolve())

    ros = ET.SubElement(plugin, "ros")

    ET.SubElement(
        ros, "namespace"
    ).text = f"/{robot_name}"

    ET.indent(tree, space="  ")

    tree.write(
        output,
        encoding="utf-8",
        xml_declaration=True,
    )

    print(f"PASS: {robot_name}")
    print(f"  Model: {output}")
    print(f"  Joints: {len(JOINTS)}")
    print(f"  Controller: {controller_yaml}")


if __name__ == "__main__":
    for name in ("ur5", "ur7e"):
        prepare_robot(name)

    print("\nBoth Gazebo-controlled robot descriptions generated.")
