"""Kamera görüntüsünü izleyen ve kırmızı hedefi tespit eden ROS 2 düğümü."""

import signal

import cv2
from cv_bridge import CvBridge, CvBridgeError
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

# Kırmızı, HSV'de 0 derecenin iki yanına düştüğü için iki aralık gerekir.
RED_HSV_RANGES = (
    (np.array([0, 50, 50], dtype=np.uint8), np.array([10, 255, 255], dtype=np.uint8)),
    (np.array([160, 50, 50], dtype=np.uint8), np.array([180, 255, 255], dtype=np.uint8)),
)
MIN_TARGET_AREA = 100.0  # piksel^2, daha küçük konturlar gürültü sayılır
# Akışı "kesik" saymadan önce art arda kaç saniyelik pencerenin boş kalması
# gerektiği. WSL2 yazılımsal render'ında kare hızı düzensizdir (bir saniye
# birkaç kare, sonraki saniye hiç gelebilir); tek bir boş pencere gerçek
# kesinti sayılmaz, aksi halde akış sağlamken yanlış alarm verilir.
CUT_GRACE_WINDOWS = 3


class CameraMonitor(Node):
    """/camera/image_raw'a abone olur, saniyede bir durum raporu basar."""

    def __init__(self):
        super().__init__('camera_monitor')
        self.subscription = self.create_subscription(
            Image, '/camera/image_raw', self.image_callback, qos_profile_sensor_data)
        # İşlenmiş görüntü rqt_image_view ile izlenebilsin diye ayrı topic'e yayınlanır.
        self.detection_publisher = self.create_publisher(
            Image, '/camera/target_detection', 10)
        self.timer = self.create_timer(1.0, self.timer_callback)

        self.bridge = CvBridge()
        self.msg_count = 0
        self.last_reported_count = 0
        self.img_width = 0
        self.img_height = 0
        self.encoding = '-'
        self.target = None  # (x, y) piksel ya da None
        self.empty_windows = 0  # art arda kare gelmeyen saniye sayısı

    def image_callback(self, msg):
        """Her kamera karesinde sayacı günceller ve kırmızı hedefi arar."""
        self.msg_count += 1
        self.img_width = msg.width
        self.img_height = msg.height
        self.encoding = msg.encoding

        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        except CvBridgeError as e:
            self.get_logger().error(
                f'cv_bridge donusum hatasi: {e}', throttle_duration_sec=5.0)
            self.target = None
            return

        self.target = self.find_red_target(cv_image)
        if self.target is not None:
            x, y = self.target
            cv2.circle(cv_image, (x, y), 8, (0, 255, 0), -1)
            cv2.putText(cv_image, 'HEDEF', (x - 20, y - 15),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 2)

        # Kimse dinlemiyorsa dönüşüm ve yayın maliyetine girme.
        if self.detection_publisher.get_subscription_count() > 0:
            detection_msg = self.bridge.cv2_to_imgmsg(cv_image, 'bgr8')
            detection_msg.header = msg.header
            self.detection_publisher.publish(detection_msg)

    @staticmethod
    def find_red_target(bgr_image):
        """En büyük kırmızı bölgenin kütle merkezini döndürür, yoksa None."""
        hsv = cv2.cvtColor(bgr_image, cv2.COLOR_BGR2HSV)
        mask = cv2.bitwise_or(
            cv2.inRange(hsv, *RED_HSV_RANGES[0]),
            cv2.inRange(hsv, *RED_HSV_RANGES[1]))
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if not contours:
            return None
        largest = max(contours, key=cv2.contourArea)
        if cv2.contourArea(largest) < MIN_TARGET_AREA:
            return None
        moments = cv2.moments(largest)
        if moments['m00'] == 0:
            return None
        return (int(moments['m10'] / moments['m00']),
                int(moments['m01'] / moments['m00']))

    def timer_callback(self):
        """Yaklaşık saniyede bir görüntü bilgisini ve mesaj sayısını raporlar."""
        new_msgs = self.msg_count - self.last_reported_count
        self.last_reported_count = self.msg_count

        if new_msgs == 0:
            self.empty_windows += 1
        else:
            self.empty_windows = 0

        if self.empty_windows >= CUT_GRACE_WINDOWS:
            # Art arda birkaç saniye hiç kare gelmedi -> aktarim gercekten kesik.
            self.target = None
            stream = 'VERI YOK (aktarim kesik)'
        else:
            # Tek bos pencere WSL render gecikmesi olabilir; akisi kesik sayma.
            stream = f'+{new_msgs} mesaj/s'

        if self.target is None:
            target = 'hedef yok'
        else:
            target = f'hedef=({self.target[0]}, {self.target[1]})'

        self.get_logger().info(
            f'genislik={self.img_width} yukseklik={self.img_height} '
            f'encoding={self.encoding} toplam={self.msg_count} | {stream} | {target}')


def main(args=None):
    rclpy.init(args=args)
    node = CameraMonitor()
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
