#!/usr/bin/env python3
"""Capture a camera frame containing the orange visual decoy for evidence."""
import os
import sys

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import Bool


class DecoyCapture(Node):
    """Save one raw frame when orange pixels appear without red detection."""

    def __init__(self, out):
        super().__init__('decoy_capture')
        self.out = out
        self.bridge = CvBridge()
        self.detected = False
        self.done = False
        self.create_subscription(Bool, '/vision/target_detected', self.on_detected, 10)
        self.create_subscription(Image, '/camera/image_raw', self.on_image,
                                 qos_profile_sensor_data)

    def on_detected(self, msg):
        """Track the detector decision."""
        self.detected = msg.data

    def on_image(self, msg):
        """Save the unaltered frame if it contains enough orange pixels."""
        if self.detected:
            return
        rgb = self.bridge.imgmsg_to_cv2(msg, desired_encoding='rgb8')
        r, g, b = rgb[:, :, 0], rgb[:, :, 1], rgb[:, :, 2]
        mask = ((r > 120) & (g > 35) & (g < 160) & (b < 90) &
                (r.astype(np.float32) > 1.5 * g.astype(np.float32)))
        pixels = int(np.count_nonzero(mask))
        if pixels < 500:
            return
        cv2.imwrite(self.out, cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))
        with open(self.out + '.txt', 'w') as f:
            f.write(f'orange_pixels={pixels}\ntarget_detected=false\n'
                    f'frame_stamp={msg.header.stamp.sec}.{msg.header.stamp.nanosec:09d}\n')
        self.get_logger().info(f'Orange frame saved: {self.out} ({pixels} pixels)')
        self.done = True


def main():
    """Run until one frame is captured."""
    rclpy.init()
    out = sys.argv[1] if len(sys.argv) > 1 else 'celdirici_kamera.png'
    os.makedirs(os.path.dirname(os.path.abspath(out)), exist_ok=True)
    node = DecoyCapture(out)
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.5)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
