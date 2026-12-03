#!/usr/bin/env python3
"""Save one unaltered ROS image for visual diagnostics."""
import sys

import cv2
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image


class CaptureFrame(Node):
    """Capture a single camera frame."""

    def __init__(self, topic, path):
        super().__init__('capture_frame')
        self.path = path
        self.bridge = CvBridge()
        self.create_subscription(Image, topic, self.on_image, qos_profile_sensor_data)

    def on_image(self, msg):
        """Write the received pixels without enhancement."""
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        cv2.imwrite(self.path, frame)
        rclpy.shutdown()


def main():
    """Capture the topic given on the command line."""
    rclpy.init()
    node = CaptureFrame(sys.argv[1], sys.argv[2])
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()


if __name__ == '__main__':
    main()
