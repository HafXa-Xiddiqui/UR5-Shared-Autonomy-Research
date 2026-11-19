#!/usr/bin/env python3

from pathlib import Path
import xml.etree.ElementTree as ET

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Pose
from shape_msgs.msg import SolidPrimitive
from moveit_msgs.msg import CollisionObject, PlanningScene, PlanningSceneComponents
from moveit_msgs.srv import ApplyPlanningScene, GetPlanningScene


ROOT = Path(__file__).resolve().parents[2]

SDF = (
    ROOT
    / "collaborative_robot_cell_dynamic"
    / "generated"
    / "pick_place_two_robots_dynamic.sdf"
)

ROBOTS = {"ur5_left", "ur7e_right"}


def read_pose(element):
    text = element.findtext("pose", "0 0 0 0 0 0")
    values = [float(x) for x in text.split()]

    if len(values) != 6:
        raise ValueError(f"Unsupported pose: {text}")

    # The extracted scene uses zero rotation for its
    # environment objects. Reject rotations rather than
    # silently calculating incorrect world positions.
    if any(abs(a) > 1e-8 for a in values[3:]):
        raise ValueError(f"Rotated object requires transform: {text}")

    return values[:3]


def add_positions(*positions):
    return [
        sum(position[i] for position in positions)
        for i in range(3)
    ]


def make_object(name, xyz, dimensions):
    obj = CollisionObject()
    obj.header.frame_id = "world"
    obj.id = name
    obj.operation = CollisionObject.ADD

    primitive = SolidPrimitive()
    primitive.type = SolidPrimitive.BOX
    primitive.dimensions = [float(x) for x in dimensions]

    pose = Pose()
    pose.position.x = xyz[0]
    pose.position.y = xyz[1]
    pose.position.z = xyz[2]
    pose.orientation.w = 1.0

    obj.primitives.append(primitive)
    obj.primitive_poses.append(pose)

    return obj


def extract_objects():
    root = ET.parse(SDF).getroot()
    world = root.find("world")

    if world is None:
        raise RuntimeError("SDF world not found")

    objects = []

    for model in world.findall("model"):
        model_name = model.get("name")

        if model_name in ROBOTS:
            continue

        model_xyz = read_pose(model)

        for link in model.findall("link"):
            link_xyz = read_pose(link)

            for collision in link.findall("collision"):
                geometry = collision.find("geometry")

                if geometry is None:
                    continue

                collision_xyz = read_pose(collision)

                xyz = add_positions(
                    model_xyz,
                    link_xyz,
                    collision_xyz,
                )

                box = geometry.find("box")
                plane = geometry.find("plane")

                if box is not None:
                    dimensions = [
                        float(x)
                        for x in box.findtext("size").split()
                    ]

                elif plane is not None:
                    # Represent the horizontal Gazebo floor
                    # with a box whose top is at floor level.
                    normal = [
                        float(x)
                        for x in plane.findtext("normal").split()
                    ]

                    if normal != [0.0, 0.0, 1.0]:
                        raise ValueError(
                            "Only horizontal floors are supported"
                        )

                    size = [
                        float(x)
                        for x in plane.findtext("size").split()
                    ]

                    dimensions = [size[0], size[1], 0.1]
                    xyz[2] -= 0.05

                else:
                    raise ValueError(
                        f"Unsupported collision geometry: {model_name}"
                    )

                name = (
                    f"{model_name}__"
                    f"{link.get('name')}__"
                    f"{collision.get('name')}"
                )

                objects.append(
                    make_object(name, xyz, dimensions)
                )

    return objects


class SceneImporter(Node):

    def __init__(self):
        super().__init__("gazebo_scene_importer")

        self.apply_client = self.create_client(
            ApplyPlanningScene,
            "/apply_planning_scene",
        )

        self.get_client = self.create_client(
            GetPlanningScene,
            "/get_planning_scene",
        )

    def call(self, client, request):
        if not client.wait_for_service(timeout_sec=10.0):
            raise RuntimeError(
                f"Service unavailable: {client.srv_name}"
            )

        future = client.call_async(request)

        rclpy.spin_until_future_complete(
            self,
            future,
            timeout_sec=15.0,
        )

        if not future.done() or future.result() is None:
            raise RuntimeError(
                f"Service call failed: {client.srv_name}"
            )

        return future.result()

    def run(self):
        objects = extract_objects()

        print(f"\nExtracted {len(objects)} collision objects")

        scene = PlanningScene()
        scene.is_diff = True
        scene.world.collision_objects = objects

        request = ApplyPlanningScene.Request()
        request.scene = scene

        response = self.call(self.apply_client, request)

        if not response.success:
            raise RuntimeError("MoveIt rejected planning scene")

        print("MoveIt accepted the planning scene.")

        verify = GetPlanningScene.Request()

        verify.components.components = (
            PlanningSceneComponents.WORLD_OBJECT_GEOMETRY
        )

        result = self.call(self.get_client, verify)

        received = {
            obj.id for obj in result.scene.world.collision_objects
        }

        expected = {obj.id for obj in objects}

        missing = expected - received

        if missing:
            raise RuntimeError(
                f"Missing objects in MoveIt: {sorted(missing)}"
            )

        print("\n========== VERIFIED OBJECTS ==========")

        for name in sorted(expected):
            print(name)

        print(
            f"\nPASS: All {len(expected)} objects "
            "verified in MoveIt."
        )


def main():
    rclpy.init()

    node = SceneImporter()

    try:
        node.run()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
