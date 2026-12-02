#!/usr/bin/env python3
"""Save the first detected target debug frame for the delivery evidence."""
import sys

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import Bool
from geometry_msgs.msg import PointStamped


class CaptureTarget(Node):
    """Capture a debug image once the detector reports the red target."""

    def __init__(self, path):
        super().__init__('capture_target')
        self.path = path
        self.detected = False
        self.vertical_ok = False
        self.create_subscription(Bool, '/vision/target_detected', self.on_detect, 10)
        self.create_subscription(PointStamped, '/vision/target_offset',
                                 self.on_offset, 10)
        self.create_subscription(Image, '/vision/debug_image', self.on_image,
                                 qos_profile_sensor_data)

    def on_detect(self, msg):
        self.detected = msg.data

    def on_offset(self, msg):
        self.vertical_ok = (abs(msg.point.x) < 0.25 and
                            abs(msg.point.y) < 0.7 and
                            0.10 < msg.point.z < 0.45)

    def on_image(self, msg):
        if not self.detected or not self.vertical_ok:
            return
        channels = 3 if msg.encoding.lower() in ('rgb8', 'bgr8') else 4
        frame = np.frombuffer(msg.data, dtype=np.uint8)
        frame = frame.reshape((msg.height, msg.step))[:, :msg.width * channels]
        frame = frame.reshape((msg.height, msg.width, channels))
        if msg.encoding.lower() == 'rgb8':
            frame = cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)
        elif msg.encoding.lower() == 'rgba8':
            frame = cv2.cvtColor(frame, cv2.COLOR_RGBA2BGR)
        elif msg.encoding.lower() == 'bgra8':
            frame = cv2.cvtColor(frame, cv2.COLOR_BGRA2BGR)
        if cv2.imwrite(self.path, frame):
            self.get_logger().info(f'Saved {self.path}')
            rclpy.shutdown()


def main():
    rclpy.init()
    node = CaptureTarget(sys.argv[1])
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()


if __name__ == '__main__':
    main()
