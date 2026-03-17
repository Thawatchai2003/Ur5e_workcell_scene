#!/usr/bin/env python3

import rclpy
from rclpy.node import Node

from moveit_msgs.msg import CollisionObject, PlanningScene
from moveit_msgs.srv import ApplyPlanningScene
from shape_msgs.msg import SolidPrimitive
from geometry_msgs.msg import Pose


class SimCollisionObjectNode(Node):
    def __init__(self):
        super().__init__('sim_collision_object_node')

        self.cli = self.create_client(ApplyPlanningScene, '/apply_planning_scene')

        self.get_logger().info('Waiting for /apply_planning_scene service...')
        while not self.cli.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('/apply_planning_scene not available, waiting...')

        # delay เล็กน้อยหลัง service พร้อม
        self.timer = self.create_timer(2.0, self.apply_scene_once)
        self.sent = False

    def apply_scene_once(self):
        if self.sent:
            return

        scene = PlanningScene()
        scene.is_diff = True

        # -----------------------------
        # TABLE
        # -----------------------------
        table = CollisionObject()
        table.header.frame_id = "base_link"
        table.id = "table"

        table_primitive = SolidPrimitive()
        table_primitive.type = SolidPrimitive.BOX
        table_primitive.dimensions = [0.8, 1.2, 0.05]   # x, y, z

        table_pose = Pose()
        table_pose.position.x = 0.55
        table_pose.position.y = 0.0
        table_pose.position.z = -0.03
        table_pose.orientation.w = 1.0

        table.primitives.append(table_primitive)
        table.primitive_poses.append(table_pose)
        table.operation = CollisionObject.ADD

        # -----------------------------
        # BOX OBJECT
        # -----------------------------
        box = CollisionObject()
        box.header.frame_id = "base_link"
        box.id = "box_object"

        box_primitive = SolidPrimitive()
        box_primitive.type = SolidPrimitive.BOX
        box_primitive.dimensions = [0.06, 0.06, 0.12]

        box_pose = Pose()
        box_pose.position.x = 0.45
        box_pose.position.y = 0.0
        box_pose.position.z = 0.06
        box_pose.orientation.w = 1.0

        box.primitives.append(box_primitive)
        box.primitive_poses.append(box_pose)
        box.operation = CollisionObject.ADD

        scene.world.collision_objects.append(table)
        scene.world.collision_objects.append(box)

        req = ApplyPlanningScene.Request()
        req.scene = scene

        future = self.cli.call_async(req)
        future.add_done_callback(self.response_callback)

        self.sent = True

    def response_callback(self, future):
        try:
            response = future.result()
            if response.success:
                self.get_logger().info("Applied planning scene successfully: table + box")
            else:
                self.get_logger().warn("ApplyPlanningScene returned success=False")
        except Exception as e:
            self.get_logger().error(f"Service call failed: {e}")


def main(args=None):
    rclpy.init(args=args)
    node = SimCollisionObjectNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()