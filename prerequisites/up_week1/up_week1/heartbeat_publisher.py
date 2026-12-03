"""/up/heartbeat topic'ine saniyede bir mesaj yayınlayan düğüm."""

import signal

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String


class HeartbeatPublisher(Node):
    """Aday adını ve artan sıra numarasını yayınlar."""

    def __init__(self):
        super().__init__('heartbeat_publisher')
        self.publisher_ = self.create_publisher(String, '/up/heartbeat', 10)
        self.timer = self.create_timer(1.0, self.timer_callback)
        self.i = 0

    def timer_callback(self):
        """Bir heartbeat mesajı yayınlar ve sayacı artırır."""
        msg = String()
        msg.data = f'Muhammed Said Eruslu - {self.i}'
        self.publisher_.publish(msg)
        self.get_logger().info(f'Yayinlanan Mesaj: "{msg.data}"')
        self.i += 1


def main(args=None):
    rclpy.init(args=args)
    node = HeartbeatPublisher()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # Ctrl+C: terminal SIGINT'i tum surece, launch da ayrica her dugume gonderir.
        # Temizlik sirasinda gelen ikinci sinyal yok sayilir (KeyboardInterrupt basmasin).
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
