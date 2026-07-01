#!/usr/bin/env python3
"""Bridge Gazebo camera → ROS2 sensor_msgs/Image without ros_gz_bridge.

Uses gz.transport13 Python bindings (bundled with Gazebo Harmonic)
to subscribe to the Gazebo image topic and republish as ROS2 Image.

Usage:
    source /opt/ros/humble/setup.bash
    python3 Tools/simulation/sitl_ros2_demo/gz_camera_relay.py [--model x500_mono_cam_0]

ROS2 output: /drone/camera/image_raw  (sensor_msgs/Image)
"""

import argparse
import sys
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from sensor_msgs.msg import Image

import gz.transport13 as gzt
import gz.msgs10.image_pb2 as gz_image_pb2


class GzCameraRelay(Node):
    def __init__(self, gz_topic: str):
        super().__init__("gz_camera_relay")

        qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self._pub = self.create_publisher(Image, "/drone/camera/image_raw", qos)
        self._frame_count = 0

        # gz transport node (runs in its own thread via callback)
        self._gz_node = gzt.Node()
        ok = self._gz_node.subscribe(
            gz_image_pb2.Image,
            gz_topic,
            self._on_gz_image,
        )
        if not ok:
            self.get_logger().error(f"Failed to subscribe to gz topic: {gz_topic}")
            sys.exit(1)

        self.get_logger().info(
            f"Bridging:\n  gz: {gz_topic}\n  → /drone/camera/image_raw"
        )

    def _on_gz_image(self, gz_img):
        ros_img = Image()
        ros_img.header.stamp = self.get_clock().now().to_msg()
        ros_img.header.frame_id = "camera_link"
        ros_img.width = gz_img.width
        ros_img.height = gz_img.height
        ros_img.step = gz_img.step

        # Map Gazebo pixel format to ROS2 encoding
        pixel_format = gz_img.pixel_format_type
        # Gazebo PixelFormatType: 1=L_INT8(gray), 3=RGB_INT8, 4=RGBA_INT8, 6=BGR_INT8
        fmt_map = {
            1: ("mono8", 1),
            3: ("rgb8", 3),
            4: ("rgba8", 4),
            6: ("bgr8", 3),
        }
        encoding, _ = fmt_map.get(pixel_format, ("rgb8", 3))
        ros_img.encoding = encoding
        ros_img.is_bigendian = False
        ros_img.data = gz_img.data

        self._pub.publish(ros_img)
        self._frame_count += 1
        if self._frame_count % 30 == 0:
            self.get_logger().info(f"Frames relayed: {self._frame_count}")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--model", default="x500_mono_cam_0",
                        help="Gazebo model instance name")
    parser.add_argument("--world", default="default",
                        help="Gazebo world name")
    args = parser.parse_args()

    gz_topic = (
        f"/world/{args.world}/model/{args.model}"
        f"/link/camera_link/sensor/camera/image"
    )

    rclpy.init()
    node = GzCameraRelay(gz_topic)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == "__main__":
    main()
