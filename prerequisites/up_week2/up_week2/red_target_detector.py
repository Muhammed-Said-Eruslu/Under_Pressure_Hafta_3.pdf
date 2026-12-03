"""
Kırmızı hedef tespit düğümü.

Girdi : /camera/image_raw            sensor_msgs/Image (rgb8 veya bgr8)
Çıktı : /vision/detections           vision_msgs/Detection2DArray (alana göre sıralı, boş olabilir)
        /vision/target_detected      std_msgs/Bool (kararlı tespit durumu)
        /vision/target_offset        geometry_msgs/PointStamped (yalnızca tespit varken)
        /vision/debug_image          sensor_msgs/Image (bgr8, kutu + merkez çizili)

Algoritma up_week2/detection.py içinde; bu dosya yalnızca ROS tarafını
(abonelik, yayın, parametreler, akış kesintisi, terminal raporu) yönetir.
"""

from dataclasses import dataclass
import signal
import time

import cv2
from cv_bridge import CvBridge
from geometry_msgs.msg import PointStamped
from rcl_interfaces.msg import ParameterDescriptor, SetParametersResult
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import Bool
from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose

from up_week2.detection import Debouncer, find_candidates, normalized_offset

SUPPORTED_ENCODINGS = ('rgb8', 'bgr8')


@dataclass
class DetectorConfig:
    """Tespiti etkileyen parametrelerin doğrulanmış kopyası."""

    hsv_lower: list
    hsv_upper: list
    min_area: int
    morph_kernel: int
    confirm_frames: int
    lost_frames: int
    stream_timeout: float
    publish_debug: bool


# Parametre adı -> (varsayılan değer, açıklama). Varsayılanlar config/detector.yaml ile aynıdır.
PARAMETERS = {
    'hsv_lower': ([170, 120, 50], 'HSV alt sinir [H, S, V]. H > ust H ise aralik 179->0 sarar'),
    'hsv_upper': ([8, 255, 255], 'HSV ust sinir [H, S, V]'),
    'min_area': (150, 'En kucuk kabul edilen hedef alani (piksel^2), >= 0'),
    'morph_kernel': (5, 'Acma/kapama cekirdek boyu (piksel), 1 = kapali'),
    'confirm_frames': (2, 'Tespit "var" olmasi icin art arda gereken kare sayisi, >= 1'),
    'lost_frames': (2, 'Tespit "yok" olmasi icin art arda gereken kare sayisi, >= 1'),
    'stream_timeout': (1.0, 'Bu kadar saniye goruntu gelmezse tespit yok durumuna gecilir, > 0'),
    'publish_debug': (True, '/vision/debug_image yayinlansin mi'),
}


def readable(value):
    """Tamsayı dizilerini array('q', [...]) yerine [...] olarak yazdırmak için."""
    return value if isinstance(value, (str, bool, int, float)) else list(value)


def validate(values):
    """
    Parametre sözlüğünü doğrular.

    Dönüş: (DetectorConfig, None) veya (None, hata mesajı).
    """
    for name in ('hsv_lower', 'hsv_upper'):
        v = list(values[name])
        if len(v) != 3:
            return None, f'{name} 3 elemanli olmali [H, S, V]'
        if not 0 <= v[0] <= 179:
            return None, f'{name}: H 0-179 araliginda olmali'
        if not (0 <= v[1] <= 255 and 0 <= v[2] <= 255):
            return None, f'{name}: S ve V 0-255 araliginda olmali'
    lower, upper = list(values['hsv_lower']), list(values['hsv_upper'])
    if lower[1] > upper[1] or lower[2] > upper[2]:
        return None, 'S ve V icin alt sinir ust sinirdan buyuk olamaz'
    if values['min_area'] < 0:
        return None, 'min_area negatif olamaz'
    if not 1 <= values['morph_kernel'] <= 31:
        return None, 'morph_kernel 1-31 araliginda olmali'
    if values['confirm_frames'] < 1 or values['lost_frames'] < 1:
        return None, 'confirm_frames ve lost_frames en az 1 olmali'
    if values['stream_timeout'] <= 0.0:
        return None, 'stream_timeout pozitif olmali'

    return DetectorConfig(
        hsv_lower=lower, hsv_upper=upper,
        min_area=int(values['min_area']), morph_kernel=int(values['morph_kernel']),
        confirm_frames=int(values['confirm_frames']), lost_frames=int(values['lost_frames']),
        stream_timeout=float(values['stream_timeout']),
        publish_debug=bool(values['publish_debug'])), None


class RedTargetDetector(Node):
    """/camera/image_raw'daki kırmızı hedefi bulur ve sonuçları yayınlar."""

    def __init__(self):
        super().__init__('red_target_detector')

        # 1) Parametreleri tanımla (değerler launch'ta verilen YAML'dan gelir)
        for name, (default, description) in PARAMETERS.items():
            self.declare_parameter(name, default, ParameterDescriptor(description=description))
        values = {name: self.get_parameter(name).value for name in PARAMETERS}
        self.cfg, error = validate(values)
        if error:
            raise ValueError(f'Gecersiz baslangic parametresi: {error}')
        # 2) Çalışırken yapılan "ros2 param set" çağrılarını doğrula
        self.add_on_set_parameters_callback(self.on_parameters_change)

        self.bridge = CvBridge()
        self.debouncer = Debouncer(self.cfg.confirm_frames, self.cfg.lost_frames)
        self.last_target = None  # son karede görülen en büyük aday

        # QoS: kamera akışında en yeni kare önemlidir. BEST_EFFORT + derinlik 1:
        # işlenemeyen eski kareler kuyrukta beklemez, gecikme birikmez.
        camera_qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                                history=HistoryPolicy.KEEP_LAST, depth=1)
        self.create_subscription(Image, '/camera/image_raw', self.image_callback, camera_qos)

        self.pub_detections = self.create_publisher(Detection2DArray, '/vision/detections', 10)
        self.pub_detected = self.create_publisher(Bool, '/vision/target_detected', 10)
        self.pub_offset = self.create_publisher(PointStamped, '/vision/target_offset', 10)
        self.pub_debug = self.create_publisher(Image, '/vision/debug_image', 1)

        # Akış takibi: duvar saati (time.monotonic) kullanılır. Simülasyon
        # duraklatılınca sim zamanı da durur; kesintiyi ancak gerçek zaman fark eder.
        self.last_image_time = time.monotonic()
        self.stream_ok = True
        self.create_timer(0.1, self.watchdog_callback)

        # Saniyelik rapor sayaçları
        self.frame_count = 0
        self.frames_in_window = 0
        self.proc_time_in_window = 0.0
        self.create_timer(1.0, self.report_callback)

        self.get_logger().info(
            f'Basladi. hsv_lower={self.cfg.hsv_lower} hsv_upper={self.cfg.hsv_upper} '
            f'min_area={self.cfg.min_area}')

    # ------------------------------------------------------------------ parametreler
    def on_parameters_change(self, params):
        """Yeni değerleri mevcutlarla birleştirip doğrular; geçersizse reddeder."""
        values = {name: self.get_parameter(name).value for name in PARAMETERS}
        for p in params:
            if p.name in values:
                values[p.name] = p.value
        cfg, error = validate(values)
        if error:
            self.get_logger().warn(f'Parametre reddedildi: {error}')
            return SetParametersResult(successful=False, reason=error)

        self.cfg = cfg
        self.debouncer.confirm_frames = cfg.confirm_frames
        self.debouncer.lost_frames = cfg.lost_frames
        changed = ', '.join(f'{p.name}={readable(p.value)}' for p in params)
        self.get_logger().info(f'Parametre guncellendi: {changed}')
        return SetParametersResult(successful=True)

    # ------------------------------------------------------------------ görüntü
    def to_bgr(self, msg):
        """Image mesajını BGR numpy dizisine çevirir; bozuk/desteklenmeyen ise None."""
        if msg.encoding not in SUPPORTED_ENCODINGS:
            self.get_logger().warn(
                f'Desteklenmeyen encoding: "{msg.encoding}" (rgb8/bgr8 bekleniyor)',
                throttle_duration_sec=5.0)
            return None
        if (msg.width == 0 or msg.height == 0 or msg.step < msg.width * 3
                or len(msg.data) < msg.height * msg.step):
            self.get_logger().warn('Bos veya bozuk goruntu atlandi', throttle_duration_sec=5.0)
            return None
        try:
            # cv_bridge rgb8 ise kanalları çevirir, bgr8 ise olduğu gibi bırakır.
            return self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        except Exception as e:  # noqa: B902 - bozuk kare düğümü düşürmemeli
            self.get_logger().warn(f'Goruntu cevrilemedi: {e}', throttle_duration_sec=5.0)
            return None

    def image_callback(self, msg):
        """Her karede: tespit et, durumu güncelle, çıktıları yayınla."""
        start = time.perf_counter()
        self.last_image_time = time.monotonic()
        if not self.stream_ok:
            self.stream_ok = True
            self.get_logger().info('Goruntu akisi yeniden basladi')

        bgr = self.to_bgr(msg)
        if bgr is None:
            return

        cfg = self.cfg
        candidates, _ = find_candidates(
            bgr, cfg.hsv_lower, cfg.hsv_upper, cfg.min_area, cfg.morph_kernel)
        detected = self.debouncer.update(len(candidates) > 0)
        if candidates:
            self.last_target = candidates[0]

        self.publish_detections(msg.header, candidates)
        self.pub_detected.publish(Bool(data=detected))
        if detected and self.last_target is not None:
            # Aday yoksa (lost_frames dolana kadar) son bilinen konum kullanılır.
            self.publish_offset(msg.header, self.last_target, msg.width, msg.height)
        if cfg.publish_debug:
            self.publish_debug(msg.header, bgr, candidates, detected)

        self.frame_count += 1
        self.frames_in_window += 1
        self.proc_time_in_window += time.perf_counter() - start

    def publish_detections(self, header, candidates):
        array = Detection2DArray()
        array.header = header
        for i, c in enumerate(candidates):
            det = Detection2D()
            det.header = header
            det.id = str(i)  # 0 = en büyük aday
            det.bbox.center.position.x = c.cx
            det.bbox.center.position.y = c.cy
            det.bbox.size_x = c.width
            det.bbox.size_y = c.height
            hyp = ObjectHypothesisWithPose()
            hyp.hypothesis.class_id = 'red_target'
            # Skor: kontur alanının kutu alanına oranı (dolu dikdörtgen ~1.0)
            hyp.hypothesis.score = min(1.0, c.area / max(1.0, c.width * c.height))
            det.results.append(hyp)
            array.detections.append(det)
        self.pub_detections.publish(array)

    def publish_offset(self, header, target, width, height):
        x, y, z = normalized_offset(target, width, height)
        msg = PointStamped()
        msg.header = header
        msg.point.x, msg.point.y, msg.point.z = x, y, z
        self.pub_offset.publish(msg)

    def publish_debug(self, header, bgr, candidates, detected):
        img = bgr.copy()
        for i, c in enumerate(candidates):
            x0, y0 = int(c.cx - c.width / 2), int(c.cy - c.height / 2)
            x1, y1 = int(c.cx + c.width / 2), int(c.cy + c.height / 2)
            color, thick = ((0, 255, 0), 2) if i == 0 else ((0, 255, 255), 1)
            cv2.rectangle(img, (x0, y0), (x1, y1), color, thick)
        if candidates:
            t = candidates[0]
            cx, cy = int(t.cx), int(t.cy)
            cv2.drawMarker(img, (cx, cy), (0, 255, 0), cv2.MARKER_CROSS, 16, 2)
            label_pos = (int(t.cx - t.width / 2), int(t.cy - t.height / 2) - 6)
            cv2.putText(img, f'({cx},{cy}) A={int(t.area)}', label_pos,
                        cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 0), 1)
        status = 'TESPIT: VAR' if detected else 'TESPIT: YOK'
        cv2.putText(img, f'{status}  aday={len(candidates)}', (10, 22),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0) if detected else (0, 0, 255), 2)
        # Görüntü merkezi (offset'in referansı)
        h, w = img.shape[:2]
        cv2.drawMarker(img, (w // 2, h // 2), (255, 255, 255), cv2.MARKER_TILTED_CROSS, 10, 1)
        out = self.bridge.cv2_to_imgmsg(img, 'bgr8')
        out.header = header
        self.pub_debug.publish(out)

    # ------------------------------------------------------------------ zamanlayıcılar
    def watchdog_callback(self):
        """stream_timeout'tan uzun süre kare gelmezse tespit yok durumuna geç."""
        silence = time.monotonic() - self.last_image_time
        if self.stream_ok and silence > self.cfg.stream_timeout:
            self.stream_ok = False
            self.debouncer.reset()
            self.last_target = None
            self.pub_detected.publish(Bool(data=False))
            self.get_logger().warn(
                f'Goruntu akisi {silence:.1f} s yok -> tespit yok durumuna gecildi')

    def report_callback(self):
        """Saniyede bir durum satırı."""
        n = self.frames_in_window
        avg_ms = f'{1000.0 * self.proc_time_in_window / n:.1f} ms' if n else '-'
        self.frames_in_window = 0
        self.proc_time_in_window = 0.0

        if not self.stream_ok:
            silence = time.monotonic() - self.last_image_time
            self.pub_detected.publish(Bool(data=False))  # geç bağlanan dinleyiciler için
            self.get_logger().info(
                f'kare={self.frame_count} (+0/s) | AKIS YOK ({silence:.1f} s) | durum=YOK')
            return

        if self.debouncer.state and self.last_target is not None:
            t = self.last_target
            target = f'durum=VAR | merkez=({t.cx:.0f}, {t.cy:.0f}) px | alan={t.area:.0f} px2'
        else:
            target = 'durum=YOK | merkez=- | alan=-'
        self.get_logger().info(
            f'kare={self.frame_count} (+{n}/s) | {target} | ort_sure={avg_ms}')


def main(args=None):
    rclpy.init(args=args)
    node = RedTargetDetector()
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
