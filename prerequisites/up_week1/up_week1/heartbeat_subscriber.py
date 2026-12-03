"""/up/heartbeat mesajlarını dinleyip terminale yazan düğüm."""

import signal

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String


class HeartbeatSubscriber(Node):
    """Alınan heartbeat mesajlarını loglar."""

    def __init__(self):
        super().__init__('heartbeat_subscriber')
        self.subscription = self.create_subscription(
            String, '/up/heartbeat', self.listener_callback, 10)

    def listener_callback(self, msg):
        """Gelen mesajın içeriğini terminale yazar."""
        self.get_logger().info(f'Alinan Mesaj: "{msg.data}"')


def main(args=None):
    rclpy.init(args=args)
    node = HeartbeatSubscriber()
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
