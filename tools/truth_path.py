#!/usr/bin/env python3
"""Visualization-only ground-truth path; never feed it to control or fusion."""
import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data


class TruthPath(Node):
    """Publish Gazebo positions as an RViz Path for evaluation display."""

    def __init__(self):
        super().__init__('truth_path')
        self.path = Path()
        self.path.header.frame_id = 'odom'
        self.pub = self.create_publisher(Path, '/ground_truth/path', 10)
        self.create_subscription(Odometry, '/auv/ground_truth', self.on_truth,
                                 qos_profile_sensor_data)
        self.timer = self.create_timer(0.5, lambda: self.pub.publish(self.path))

    def on_truth(self, msg):
        ps = PoseStamped()
        ps.header = msg.header
        ps.header.frame_id = 'odom'
        ps.pose = msg.pose.pose
        self.path.header.stamp = msg.header.stamp
        self.path.poses.append(ps)


def main():
    rclpy.init()
    node = TruthPath()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
