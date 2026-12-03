"""
Tespit başarımını ölçen düğüm.

Referans (doğru cevap): hedefin sahnedeki bilinen konumu.
  - target_mover her komutta hedefin konumunu /target_mover/pose'a yazar
    (sim zamanıyla). Her kamera karesi için, karenin zaman damgasından
    önceki son konum alınır.
  - Bu konumdaki küpün 8 köşesi kamera modeliyle görüntüye izdüşürülür
    -> beklenen sınırlayıcı kutu ve merkezi.
  - Küp üzerindeki 27 örnek noktadan kaçının görünür olduğuna bakılır
    (kadraj içinde ve önünde engel yok):
        hepsi görünür -> TAM,  hiçbiri -> GÖRÜNMEZ,  arası -> KISMİ.

Tespit tarafı:
  - /vision/detections: her kare için bir mesaj (boş olabilir). Zaman damgası
    = kamera karesinin damgası; kareyi bu damga tanımlar.
  - /vision/target_offset: yalnızca kararlı tespit "var"ken yayınlanır.
    Aynı damgalı offset geldiyse o karede target_detected = true'dur.

Ölçütler (istenen hedefler):
  - Tespit oranı      = TAM karelerde tespit var / TAM kare      (>= %90)
  - Yanlış tespit     = GÖRÜNMEZ karelerde tespit var / GÖRÜNMEZ (<= %5)
  - Ort. merkez hatası = TAM ve tespitli karelerde |tespit merkezi - beklenen| (<= 10 px)
  - Çeldirici: merkezi bir çeldiricinin izdüşüm kutusuna düşen aday sayısı (0 olmalı)
KISMİ kareler tespit/yanlış tespit oranlarına katılmaz, ayrıca raporlanır.

Kullanım (sistem çalışırken, ayrı terminalde):
  ros2 run up_week2 detection_evaluator --ros-args -p label:=normal
Bir tam yol turu (+ en az min_frames kare) sonunda raporu yazar ve kapanır.
"""

import bisect
import csv
from datetime import datetime
import os
import signal

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PointStamped, PoseStamped
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile
from vision_msgs.msg import Detection2DArray

from up_week2.scene_geometry import Scene
from up_week2.target_path import TargetPath

GOALS = {'detection_rate': 0.90, 'false_rate': 0.05, 'center_error': 10.0}


def stamp_ns(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


class DetectionEvaluator(Node):

    def __init__(self):
        super().__init__('detection_evaluator')
        share = get_package_share_directory('up_week2')
        self.declare_parameter('label', 'normal')
        self.declare_parameter('world_file', os.path.join(share, 'worlds', 'test_world_w2.sdf'))
        self.declare_parameter('path_file', os.path.join(share, 'config', 'target_path.yaml'))
        self.declare_parameter('output_dir', 'eval_results')
        self.declare_parameter('min_frames', 100)
        self.declare_parameter('cycles', 1.0)
        self.declare_parameter(
            'distractors', ['distractor_orange', 'obstacle_box', 'obstacle_cylinder'])

        self.label = self.get_parameter('label').value
        self.output_dir = self.get_parameter('output_dir').value
        self.min_frames = int(self.get_parameter('min_frames').value)
        self.scene = Scene(self.get_parameter('world_file').value)
        path = TargetPath.from_yaml(self.get_parameter('path_file').value)
        self.duration_ns = int(path.duration * float(self.get_parameter('cycles').value) * 1e9)

        cam = self.scene.camera
        self.distractor_boxes = {
            name: cam.projected_bbox(self.scene.boxes[name].corners())
            for name in self.get_parameter('distractors').value}

        self.pose_times = []   # sim zamanı (ns), artan sırada
        self.pose_values = []  # (x, y, z)
        self.frames = {}       # damga (ns) -> kare kaydı
        self.first_stamp = None
        self.finished = False

        qos = QoSProfile(depth=50)
        self.create_subscription(PoseStamped, '/target_mover/pose', self.pose_callback, qos)
        self.create_subscription(
            Detection2DArray, '/vision/detections', self.detections_callback, qos)
        self.create_subscription(PointStamped, '/vision/target_offset', self.offset_callback, qos)
        self.create_timer(2.0, self.progress_callback)
        self.get_logger().info(
            f'[{self.label}] Bekleniyor: /target_mover/pose ve /vision/detections. '
            f'Sure: {self.duration_ns / 1e9:.1f} s sim zamani, en az {self.min_frames} kare.')

    # ------------------------------------------------------------------ veri toplama
    def pose_callback(self, msg):
        t = stamp_ns(msg.header.stamp)
        if self.pose_times and t <= self.pose_times[-1]:
            if t < self.pose_times[-1] - 1_000_000_000:   # sim yeniden başladı
                self.pose_times.clear()
                self.pose_values.clear()
            else:
                return
        p = msg.pose.position
        self.pose_times.append(t)
        self.pose_values.append((p.x, p.y, p.z))

    def pose_at(self, t):
        """Verilen t anında (ya da hemen öncesinde) hedefe verilmiş son konum."""
        i = bisect.bisect_right(self.pose_times, t) - 1
        return self.pose_values[i] if i >= 0 else None

    def detections_callback(self, msg):
        if self.finished or not self.pose_times:
            return  # hedef yolu başlamadan ölçüm yapma
        t = stamp_ns(msg.header.stamp)
        if self.first_stamp is None:
            self.first_stamp = t
            self.get_logger().info(f'[{self.label}] Olcum basladi')
        dets = [(d.bbox.center.position.x, d.bbox.center.position.y, d.bbox.size_x * d.bbox.size_y)
                for d in msg.detections]
        self.frames[t] = {'stamp': t, 'dets': dets, 'detected': False}

        elapsed = t - self.first_stamp
        if elapsed >= self.duration_ns and len(self.frames) >= self.min_frames:
            self.finish()

    def offset_callback(self, msg):
        frame = self.frames.get(stamp_ns(msg.header.stamp))
        if frame is not None:
            frame['detected'] = True

    def progress_callback(self):
        if self.first_stamp is None or self.finished:
            return
        last = max(self.frames)
        self.get_logger().info(
            f'[{self.label}] {len(self.frames)} kare, '
            f'{(last - self.first_stamp) / 1e9:.1f} / {self.duration_ns / 1e9:.1f} s')

    # ------------------------------------------------------------------ değerlendirme
    def evaluate_frame(self, frame):
        pos = self.pose_at(frame['stamp'])
        if pos is None:
            return None  # bu kare hedef yolu başlamadan önce çekilmiş
        bbox, visible = self.scene.target_reference(pos)
        ref_u, ref_v = (bbox[0] + bbox[2]) / 2.0, (bbox[1] + bbox[3]) / 2.0
        if visible >= 1.0:
            visibility = 'TAM'
        elif visible <= 0.0:
            visibility = 'GORUNMEZ'
        else:
            visibility = 'KISMI'

        error = None
        if frame['dets'] and visibility == 'TAM':
            du, dv, _ = frame['dets'][0]
            error = float(np.hypot(du - ref_u, dv - ref_v))

        # Merkezi bir çeldiricinin izdüşüm kutusuna düşen adaylar
        distractor_hits = 0
        for du, dv, _ in frame['dets']:
            for (u0, v0, u1, v1) in self.distractor_boxes.values():
                if u0 <= du <= u1 and v0 <= dv <= v1:
                    distractor_hits += 1
        return {
            'stamp_s': frame['stamp'] / 1e9, 'target_x': pos[0], 'target_y': pos[1],
            'visibility': visibility, 'visible_fraction': round(visible, 3),
            'ref_u': round(ref_u, 1), 'ref_v': round(ref_v, 1),
            'detected': frame['detected'], 'raw_candidates': len(frame['dets']),
            'det_u': round(frame['dets'][0][0], 1) if frame['dets'] else '',
            'det_v': round(frame['dets'][0][1], 1) if frame['dets'] else '',
            'center_error_px': round(error, 2) if error is not None else '',
            'distractor_hits': distractor_hits,
        }

    def finish(self):
        self.finished = True
        # Son karenin offset mesajı henüz gelmemiş olabilir -> son kare dışarıda.
        frames = [f for _, f in sorted(self.frames.items())][:-1]
        rows = [r for r in map(self.evaluate_frame, frames) if r is not None]
        full = [r for r in rows if r['visibility'] == 'TAM']
        hidden = [r for r in rows if r['visibility'] == 'GORUNMEZ']
        partial = [r for r in rows if r['visibility'] == 'KISMI']
        errors = [r['center_error_px'] for r in full
                  if r['detected'] and r['center_error_px'] != '']

        def rate(subset, key=lambda r: r['detected']):
            return sum(1 for r in subset if key(r)) / len(subset) if subset else float('nan')

        m = {
            'frames': len(rows), 'full': len(full), 'partial': len(partial), 'hidden': len(hidden),
            'detection_rate': rate(full),
            'false_rate': rate(hidden),
            'partial_rate': rate(partial),
            'raw_detection_rate': rate(full, lambda r: r['raw_candidates'] > 0),
            'raw_false_rate': rate(hidden, lambda r: r['raw_candidates'] > 0),
            'center_error': float(np.mean(errors)) if errors else float('nan'),
            'center_error_median': float(np.median(errors)) if errors else float('nan'),
            'center_error_max': float(np.max(errors)) if errors else float('nan'),
            'distractor_hits': sum(r['distractor_hits'] for r in rows),
            'duration': (rows[-1]['stamp_s'] - rows[0]['stamp_s']) if rows else 0.0,
        }
        report = self.format_report(m)
        os.makedirs(self.output_dir, exist_ok=True)
        base = os.path.join(self.output_dir, f'eval_{self.label}')
        with open(base + '.csv', 'w', newline='', encoding='utf-8') as f:
            writer = csv.DictWriter(f, fieldnames=list(rows[0].keys()), lineterminator='\n')
            writer.writeheader()
            writer.writerows(rows)
        with open(base + '.md', 'w', encoding='utf-8') as f:
            f.write(report)
        print(report, flush=True)
        self.get_logger().info(f'Rapor yazildi: {os.path.abspath(base)}.md / .csv')
        raise SystemExit

    def format_report(self, m):
        def pct(x):
            return 'yok' if x != x else f'%{100 * x:.1f}'

        def ok(cond):
            return 'GECTI' if cond else 'KALDI'

        g = GOALS
        return '\n'.join([
            f'# Tespit basarimi: {self.label}',
            '',
            f'Tarih: {datetime.now():%Y-%m-%d %H:%M}  |  sure: {m["duration"]:.1f} s sim  |  '
            f'kare: {m["frames"]} (TAM {m["full"]}, KISMI {m["partial"]}, GORUNMEZ {m["hidden"]})',
            '',
            '| Olcut | Deger | Hedef | Sonuc |',
            '|---|---|---|---|',
            f'| Tespit orani (hedef tam gorunur) | {pct(m["detection_rate"])} | >= %90 | '
            f'{ok(m["detection_rate"] >= g["detection_rate"])} |',
            f'| Yanlis tespit orani (hedef gorunmez) | {pct(m["false_rate"])} | <= %5 | '
            f'{ok(m["false_rate"] <= g["false_rate"])} |',
            f'| Ortalama merkez hatasi | {m["center_error"]:.2f} px | <= 10 px | '
            f'{ok(m["center_error"] <= g["center_error"])} |',
            f'| Celdiriciye dusen aday | {m["distractor_hits"]} | 0 | '
            f'{ok(m["distractor_hits"] == 0)} |',
            '',
            'Ek bilgiler:',
            f'- Merkez hatasi medyan / en buyuk: {m["center_error_median"]:.2f} / '
            f'{m["center_error_max"]:.2f} px',
            f'- Kismi gorunurken tespit orani: {pct(m["partial_rate"])}',
            f'- Ham (kararlilik filtresi oncesi) tespit / yanlis tespit: '
            f'{pct(m["raw_detection_rate"])} / {pct(m["raw_false_rate"])}',
            '',
        ])


def main(args=None):
    rclpy.init(args=args)
    node = DetectionEvaluator()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException, SystemExit):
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
