#!/usr/bin/env python3

import rclpy
from rclpy.node import Node

from visualization_msgs.msg import Marker, MarkerArray
from geometry_msgs.msg import Point


class SimObjectMarkerNode(Node):
    def __init__(self):
        super().__init__('sim_object_marker_node')

        self.pub = self.create_publisher(MarkerArray, '/visualization_marker_array', 10)
        self.timer = self.create_timer(0.5, self.publish_markers)

        self.get_logger().info("Sim object marker node started.")

    def publish_markers(self):
        marker_array = MarkerArray()

        # -----------------------------
        # TABLE (green)
        # -----------------------------
        table = Marker()
        table.header.frame_id = "world"   # ถ้า world ใช้ได้ใน RViz
        table.header.stamp = self.get_clock().now().to_msg()
        table.ns = "workcell"
        table.id = 0
        table.type = Marker.CUBE
        table.action = Marker.ADD

        table.pose.position.x = 0.55
        table.pose.position.y = 0.0
        table.pose.position.z = 0.03
        table.pose.orientation.w = 1.0

        table.scale.x = 0.8
        table.scale.y = 1.2
        table.scale.z = 0.05

        table.color.r = 0.0
        table.color.g = 1.0
        table.color.b = 0.0
        table.color.a = 0.6

        # -----------------------------
        # BOX (red)
        # -----------------------------
        box = Marker()
        box.header.frame_id = "world"
        box.header.stamp = self.get_clock().now().to_msg()
        box.ns = "workcell"
        box.id = 1
        box.type = Marker.CUBE
        box.action = Marker.ADD

        box.pose.position.x = 0.45
        box.pose.position.y = 0.0
        box.pose.position.z = 0.06
        box.pose.orientation.w = 1.0

        box.scale.x = 0.06
        box.scale.y = 0.06
        box.scale.z = 0.12

        box.color.r = 1.0
        box.color.g = 0.0
        box.color.b = 0.0
        box.color.a = 0.9

        # -----------------------------
        # TEXT label
        # -----------------------------
        label = Marker()
        label.header.frame_id = "world"
        label.header.stamp = self.get_clock().now().to_msg()
        label.ns = "workcell"
        label.id = 2
        label.type = Marker.TEXT_VIEW_FACING
        label.action = Marker.ADD

        label.pose.position.x = 0.45
        label.pose.position.y = 0.0
        label.pose.position.z = 0.16
        label.pose.orientation.w = 1.0

        label.scale.z = 0.04

        label.color.r = 1.0
        label.color.g = 1.0
        label.color.b = 1.0
        label.color.a = 1.0

        label.text = "BOX"

        marker_array.markers.append(table)
        marker_array.markers.append(box)
        marker_array.markers.append(label)

        self.pub.publish(marker_array)


def main(args=None):
    rclpy.init(args=args)
    node = SimObjectMarkerNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()