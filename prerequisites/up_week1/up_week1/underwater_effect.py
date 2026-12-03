"""
Derinlik bilgisiyle RGB görüntüye fiziksel su altı görünümü uygulayan düğüm.

Gazebo Fortress <fog> etiketini render etmediği için su görünümü burada,
basitleştirilmiş su altı görüntü oluşum modeliyle üretilir
(Jaffe-McGlamery / Akkaynak-Treibitz modellerinin tek katsayılı hâli):

    I_c = J_c * T_c + B_c * (1 - T_c),     T_c = exp(-beta_c * d)

    J_c    : sudan bağımsız (temiz) piksel rengi, c = R, G, B
    d      : kamera ile yüzey arasındaki ışın uzunluğu [m]
    beta_c : kanal başına zayıflama katsayısı [1/m]
    B_c    : sonsuz uzaklıktaki suyun rengi (geri saçılma / veiling light)

Kırmızı ışık suda en hızlı söndüğü için uzak nesneler mavi-yeşile kayar.

Kamera sabit olduğu için derinlik düşük hızda (1 Hz) gelir. T ve B*(1-T)
her derinlik karesinde bir kez hesaplanır; her RGB karesinde yalnızca
bir çarpma ve bir toplama yapılır.
"""

import signal

import cv2
from cv_bridge import CvBridge, CvBridgeError
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image


class UnderwaterEffect(Node):
    """/camera/image_raw + /camera/depth -> /camera/underwater."""

    def __init__(self):
        super().__init__('underwater_effect')
        # Varsayılan beta: saf suyun soğurma katsayıları (~650/550/450 nm için
        # yaklaşık 0.34 / 0.057 / 0.009 1/m) üzerine kıyı suyu saçılması eklendi.
        self.declare_parameter('attenuation_rgb', [0.40, 0.10, 0.07])
        self.declare_parameter('water_color_rgb', [0.05, 0.30, 0.40])
        self.declare_parameter('horizontal_fov', 1.047)
        self.declare_parameter('max_range', 30.0)

        self.beta = np.array(
            self.get_parameter('attenuation_rgb').value, dtype=np.float32)
        self.water = np.array(
            self.get_parameter('water_color_rgb').value, dtype=np.float32)
        self.hfov = float(self.get_parameter('horizontal_fov').value)
        self.max_range = float(self.get_parameter('max_range').value)

        self.bridge = CvBridge()
        self.depth = None          # son derinlik karesi (float32, m)
        self.transmission = None   # T, (h, w, 3), RGB çözünürlüğünde
        self.veil = None           # B * (1 - T), (h, w, 3)

        self.publisher = self.create_publisher(Image, '/camera/underwater', 10)
        self.create_subscription(
            Image, '/camera/depth', self.depth_callback, qos_profile_sensor_data)
        self.create_subscription(
            Image, '/camera/image_raw', self.image_callback, qos_profile_sensor_data)
        self.get_logger().info(
            f'beta(RGB)={self.beta.tolist()} 1/m, su rengi={self.water.tolist()}')

    def ray_scale(self, width, height):
        """
        Optik eksen derinliğini (z) ışın uzunluğuna çeviren çarpan haritası.

        d = z * sqrt(1 + x_n^2 + y_n^2); x_n, y_n normalize görüntü koordinatları.
        """
        f = (width / 2.0) / np.tan(self.hfov / 2.0)
        u = (np.arange(width, dtype=np.float32) - (width - 1) / 2.0) / f
        v = (np.arange(height, dtype=np.float32) - (height - 1) / 2.0) / f
        uu, vv = np.meshgrid(u, v)
        return np.sqrt(1.0 + uu * uu + vv * vv)

    def depth_callback(self, msg):
        """Yeni derinlik karesini saklar; T ve B(1-T) bir sonraki RGB'de yenilenir."""
        try:
            depth = self.bridge.imgmsg_to_cv2(msg, 'passthrough').astype(np.float32)
        except CvBridgeError as e:
            self.get_logger().error(f'cv_bridge: {e}', throttle_duration_sec=5.0)
            return
        # Arka plan / menzil dışı (inf, nan) pikseller tamamen su rengine döner.
        depth[~np.isfinite(depth) | (depth <= 0)] = self.max_range
        self.depth = depth
        self.transmission = None

    def update_maps(self, width, height):
        """Derinliği RGB boyutuna getirip geçirgenlik haritalarını hesaplar."""
        depth = self.depth
        if depth.shape[:2] != (height, width):
            # Nesne kenarlarında karışım olmasın diye en yakın komşu.
            depth = cv2.resize(depth, (width, height), interpolation=cv2.INTER_NEAREST)
        dist = np.minimum(depth * self.ray_scale(width, height), self.max_range)
        self.transmission = np.exp(-dist[..., None] * self.beta)
        self.veil = self.water * (1.0 - self.transmission)

    def image_callback(self, msg):
        """Her RGB karesine su altı modelini uygular ve yayınlar."""
        if self.depth is None:
            self.get_logger().info('Derinlik bekleniyor...', throttle_duration_sec=5.0)
            return
        try:
            rgb = self.bridge.imgmsg_to_cv2(msg, 'rgb8')
        except CvBridgeError as e:
            self.get_logger().error(f'cv_bridge: {e}', throttle_duration_sec=5.0)
            return

        h, w = rgb.shape[:2]
        if self.transmission is None or self.transmission.shape[:2] != (h, w):
            self.update_maps(w, h)

        out = rgb.astype(np.float32) * self.transmission + self.veil * 255.0
        out_msg = self.bridge.cv2_to_imgmsg(
            np.clip(out, 0, 255).astype(np.uint8), 'rgb8')
        out_msg.header = msg.header
        self.publisher.publish(out_msg)


def main(args=None):
    rclpy.init(args=args)
    node = UnderwaterEffect()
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
