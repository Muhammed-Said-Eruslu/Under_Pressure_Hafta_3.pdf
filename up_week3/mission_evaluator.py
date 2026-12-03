#!/usr/bin/env python3
"""
mission_evaluator: gorev ve kestirim basarimini olcen degerlendirme araci.

GERCEK konum bilgisi (ground truth) YALNIZCA burada kullanilir. Carpismalar govde
temas sensoru (/auv/contacts) ile tespit edilir. Fuzyon (/odometry/filtered) ve
ham odometri (/odometry/raw) kestirimleri gercek konuma gore kiyaslanir.

Kosu bittiginde (gorev tamamlandi veya zaman asimi) sunlari raporlar:
  gorev basarisi, tamamlanma suresi, carpisma sayisi, kat edilen yol,
  fuzyon ve ham odometri icin ayri konum RMSE'si, kosu sonundaki konum/yonelim
  hatasi (yolun %'si), gorev sonundaki hedefe mesafe ve merkez hatasi.

Ciktilar (out_dir):
  eval_<label>.md   ozet tablo
  eval_<label>.csv  zaman serisi (t, gercek/fuzyon/ham konum, hatalar)
  eval_<label>.png  ustten gorunus: gercek yol + ham + fuzyon
  eval_<label>_err.png  konum hatasinin zamana gore degisimi
"""
import math
import os

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt    # noqa: E402

import rclpy                       # noqa: E402
from rclpy.node import Node        # noqa: E402
from rclpy.qos import qos_profile_sensor_data   # noqa: E402

from geometry_msgs.msg import PointStamped  # noqa: E402
from nav_msgs.msg import Odometry  # noqa: E402
from std_msgs.msg import Bool      # noqa: E402

try:
    from ros_gz_interfaces.msg import Contacts
    HAVE_CONTACTS = True
except ImportError:
    HAVE_CONTACTS = False


class MissionEvaluator(Node):
    """Gorev ve kestirim basarimini olcup raporlayan dugum."""

    def __init__(self):
        """Parametreleri yukle ve aboneliklari kur."""
        super().__init__('mission_evaluator')
        self.declare_parameter('label', 'run')
        self.declare_parameter('out_dir', 'eval_results')
        self.declare_parameter('timeout', 600.0)       # sim s (10 dk)
        self.declare_parameter('target_x', 0.0)
        self.declare_parameter('target_y', 0.0)
        self.declare_parameter('target_distance', 1.0)
        self.declare_parameter('maze', 'a')
        self.declare_parameter('lighting', 'normal')

        self._label = self.get_parameter('label').value
        self._out = self.get_parameter('out_dir').value
        self._timeout = float(self.get_parameter('timeout').value)
        self._tx = float(self.get_parameter('target_x').value)
        self._ty = float(self.get_parameter('target_y').value)
        self._tdist = float(self.get_parameter('target_distance').value)
        os.makedirs(self._out, exist_ok=True)

        self._t0 = None
        self._truth = []      # (t, x, y, yaw)
        self._filt = []       # (t, x, y)
        self._raw = []        # (t, x, y)
        self._last_filt = None
        self._last_raw = None
        self._err_series = []  # (t, e_filt, e_raw, filt_x, filt_y, raw_x, raw_y)
        self._collisions = 0
        self._last_contact_t = -10.0
        self._path_len = 0.0
        self._prev_truth = None
        self._success = False
        self._done = False
        self._last_offset = None

        self.create_subscription(Odometry, '/auv/ground_truth',
                                 self._on_truth, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odometry/filtered',
                                 self._on_filt, 10)
        self.create_subscription(Odometry, '/odometry/raw', self._on_raw, 10)
        self.create_subscription(Bool, '/mission/complete', self._on_done, 1)
        self.create_subscription(PointStamped, '/vision/target_offset',
                                 self._on_offset, 10)
        if HAVE_CONTACTS:
            self.create_subscription(Contacts, '/auv/contacts',
                                     self._on_contacts, qos_profile_sensor_data)

        self.timer = self.create_timer(0.5, self._check_timeout)
        self.get_logger().info(
            f'mission_evaluator basladi: label={self._label}, '
            f'timeout={self._timeout:.0f}s, hedef=({self._tx:.2f},{self._ty:.2f})')

    def _now(self):
        """Sim zamani (s)."""
        return self.get_clock().now().nanoseconds * 1e-9

    @staticmethod
    def _yaw(q):
        """Quaternion'dan yaw."""
        return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                          1.0 - 2.0 * (q.y * q.y + q.z * q.z))

    def _on_truth(self, msg):
        """Gercek konumu kaydet, yolu ve kestirim hatasini guncelle."""
        if self._done:
            return
        if self._t0 is None:
            self._t0 = self._now()
        t = self._now() - self._t0
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        yaw = self._yaw(msg.pose.pose.orientation)
        self._truth.append((t, x, y, yaw))
        if self._prev_truth is not None:
            self._path_len += math.hypot(x - self._prev_truth[0],
                                         y - self._prev_truth[1])
        self._prev_truth = (x, y)
        e_f = e_r = float('nan')
        if self._last_filt is not None:
            e_f = math.hypot(x - self._last_filt[0], y - self._last_filt[1])
        if self._last_raw is not None:
            e_r = math.hypot(x - self._last_raw[0], y - self._last_raw[1])
        fx, fy = self._last_filt[:2] if self._last_filt is not None else (float('nan'),) * 2
        rx, ry = self._last_raw if self._last_raw is not None else (float('nan'),) * 2
        self._err_series.append((t, e_f, e_r, fx, fy, rx, ry))

    def _on_filt(self, msg):
        """Fuzyon kestirimini sakla."""
        if self._done or self._t0 is None:
            return
        t = self._now() - self._t0
        p = (msg.pose.pose.position.x, msg.pose.pose.position.y,
             self._yaw(msg.pose.pose.orientation))
        self._last_filt = p
        self._filt.append((t, p[0], p[1]))

    def _on_raw(self, msg):
        """Ham odometri kestirimini sakla."""
        if self._done or self._t0 is None:
            return
        t = self._now() - self._t0
        p = (msg.pose.pose.position.x, msg.pose.pose.position.y)
        self._last_raw = p
        self._raw.append((t, p[0], p[1]))

    def _on_contacts(self, msg):
        """Zemin ve aracin kendi parcalari haric engel temaslarini say."""
        if self._done:
            return
        obstacles = []
        for contact in msg.contacts:
            names = (contact.collision1.name, contact.collision2.name)
            if any('ground_plane' in name for name in names):
                continue
            external = [name for name in names if not name.startswith('auv::')]
            if external:
                obstacles.append(external[0])
        if not obstacles:
            return
        t = self._now()
        if t - self._last_contact_t > 1.0:
            self._collisions += 1
            self.get_logger().warn(
                f'CARPISMA #{self._collisions} (sim t={t:.1f}, '
                f'engel={obstacles[0]})')
        self._last_contact_t = t

    def _on_done(self, msg):
        """Gorev tamamlandi bildirimi -> raporu yaz."""
        if msg.data and not self._done:
            distance = self._surface_distance()
            self._success = (distance is not None and
                             abs(distance - self._tdist) <= 0.25 and
                             self._last_offset is not None and
                             abs(self._last_offset) <= 0.1)
            self._finish('gorev tamamlandi' if self._success
                         else 'tamamlama bildirimi, hedef toleransi disinda')

    def _on_offset(self, msg):
        """Goruntuye gore normalize yatay merkez hatasini izle."""
        if not self._done:
            self._last_offset = msg.point.x

    def _surface_distance(self):
        """Kamera ile hedef kutusunun en yakin yuzeyi arasindaki mesafe."""
        if not self._truth:
            return None
        _, x, y, yaw = self._truth[-1]
        cam_x = x + 0.26 * math.cos(yaw)
        cam_y = y + 0.26 * math.sin(yaw)
        dx = max(0.0, abs(cam_x - self._tx) - 0.25)
        dy = max(0.0, abs(cam_y - self._ty) - 0.25)
        return math.hypot(dx, dy)

    def _check_timeout(self):
        """Sim zaman asimini kontrol et."""
        if self._done or self._t0 is None:
            return
        if (self._now() - self._t0) >= self._timeout:
            self._finish('zaman asimi')

    # ---------- metrikler ve rapor ----------
    @staticmethod
    def _rmse(series, idx_pairs):
        """Hata serisinden RMSE (NaN'lar atlanir)."""
        vals = [e for e in idx_pairs if not math.isnan(e)]
        if not vals:
            return float('nan')
        return math.sqrt(sum(e * e for e in vals) / len(vals))

    def _finish(self, reason):
        """Metrikleri hesapla, dosyalari ve grafikleri yaz."""
        if self._done:
            return
        self._done = True
        comp_t = (self._now() - self._t0) if self._t0 else 0.0
        rmse_f = self._rmse(None, [e[1] for e in self._err_series])
        rmse_r = self._rmse(None, [e[2] for e in self._err_series])

        final_pos_err = float('nan')
        final_yaw_err = float('nan')
        if self._truth and self._last_filt is not None:
            tx, ty, tyaw = self._truth[-1][1], self._truth[-1][2], self._truth[-1][3]
            final_pos_err = math.hypot(tx - self._last_filt[0],
                                       ty - self._last_filt[1])
            final_yaw_err = abs(self._wrap(tyaw - self._last_filt[2]))
        pct = (final_pos_err / self._path_len * 100.0) if self._path_len > 0 else float('nan')

        # Gorev sonundaki hedef hatalari (gercek konuma gore)
        mission_dist_err = float('nan')
        mission_center_err = float('nan')
        surface_distance = self._surface_distance()
        if surface_distance is not None:
            mission_dist_err = abs(surface_distance - self._tdist)
        if self._last_offset is not None:
            mission_center_err = abs(self._last_offset)

        self._write_md(reason, comp_t, rmse_f, rmse_r, final_pos_err,
                       final_yaw_err, pct, mission_dist_err, mission_center_err)
        self._write_csv()
        self._plot_traj()
        self._plot_err()
        self.get_logger().info(
            f'=== DEGERLENDIRME ({reason}) ===\n'
            f'  basari={self._success}  sure={comp_t:.1f}s  carpisma={self._collisions}\n'
            f'  yol={self._path_len:.1f}m  RMSE fuzyon={rmse_f:.3f}  ham={rmse_r:.3f}\n'
            f'  son konum hatasi={final_pos_err:.3f}m ({pct:.1f}% yol)\n'
            f'  gorev mesafe hatasi={mission_dist_err:.3f}m  '
            f'merkez hatasi={mission_center_err:.3f}m\n'
            f'  dosyalar: {self._out}/eval_{self._label}.*')

    @staticmethod
    def _wrap(a):
        """Aciyi [-pi,pi]."""
        return math.atan2(math.sin(a), math.cos(a))

    def _write_md(self, reason, comp_t, rmse_f, rmse_r, fpe, fye, pct,
                  mde, mce):
        """Ozet markdown tablosu yaz."""
        path = os.path.join(self._out, f'eval_{self._label}.md')
        maze = self.get_parameter('maze').value
        light = self.get_parameter('lighting').value
        with open(path, 'w') as f:
            f.write(f'# Degerlendirme: {self._label}\n\n')
            f.write(f'- Labirent: {maze}, Aydinlatma: {light}\n')
            f.write(f'- Bitis nedeni: {reason}\n\n')
            f.write('| Olcut | Deger | Hedef |\n|---|---|---|\n')
            f.write(f'| Gorev basarisi | {"EVET" if self._success else "HAYIR"} '
                    f'| basarili |\n')
            f.write(f'| Tamamlanma suresi | {comp_t:.1f} s | <= 600 s |\n')
            f.write(f'| Carpisma sayisi | {self._collisions} | 0 |\n')
            f.write(f'| Kat edilen yol | {self._path_len:.2f} m | - |\n')
            f.write(f'| Konum RMSE (fuzyon) | {rmse_f:.3f} m | ham\'dan dusuk |\n')
            f.write(f'| Konum RMSE (ham odometri) | {rmse_r:.3f} m | - |\n')
            f.write(f'| Son konum hatasi | {fpe:.3f} m ({pct:.1f}%) | < %3 yol |\n')
            f.write(f'| Son yonelim hatasi | {math.degrees(fye):.2f} derece | - |\n')
            f.write(f'| Gorev mesafe hatasi | {mde:.3f} m | - |\n')
            f.write(f'| Gorev merkez hatasi (norm x) | {mce:.3f} | <= 0.1 |\n')

    def _write_csv(self):
        """Zaman serisini CSV yaz."""
        path = os.path.join(self._out, f'eval_{self._label}.csv')
        with open(path, 'w') as f:
            f.write('t,truth_x,truth_y,truth_yaw,err_filtered,err_raw,'
                    'filtered_x,filtered_y,raw_x,raw_y\n')
            emap = {round(e[0], 2): e[1:] for e in self._err_series}
            for t, x, y, yaw in self._truth:
                vals = emap.get(round(t, 2), (float('nan'),) * 6)
                fields = ','.join(f'{v:.4f}' for v in vals)
                f.write(f'{t:.3f},{x:.4f},{y:.4f},{yaw:.4f},{fields}\n')

    def _plot_traj(self):
        """Gercek yol + ham + fuzyon ustten gorunus."""
        if not self._truth:
            return
        fig, ax = plt.subplots(figsize=(6, 6))
        tx = [p[1] for p in self._truth]
        ty = [p[2] for p in self._truth]
        ax.plot(tx, ty, 'g-', lw=2, label='Gercek yol (ground truth)')
        if self._raw:
            ax.plot([p[1] for p in self._raw], [p[2] for p in self._raw],
                    'r--', lw=1.2, label='Ham odometri')
        if self._filt:
            ax.plot([p[1] for p in self._filt], [p[2] for p in self._filt],
                    'b-', lw=1.2, label='Fuzyon (EKF)')
        ax.plot(self._tx, self._ty, 'r*', ms=16, label='Kirmizi hedef')
        ax.plot(tx[0], ty[0], 'ko', ms=8, label='Baslangic')
        ax.set_aspect('equal')
        ax.set_xlabel('x (m)')
        ax.set_ylabel('y (m)')
        ax.set_title(f'Yorungeler - {self._label}')
        ax.legend(fontsize=8)
        ax.grid(True, alpha=0.3)
        fig.tight_layout()
        fig.savefig(os.path.join(self._out, f'eval_{self._label}.png'), dpi=110)
        plt.close(fig)

    def _plot_err(self):
        """Konum hatasinin zamana gore degisimi."""
        if not self._err_series:
            return
        fig, ax = plt.subplots(figsize=(7, 4))
        t = [e[0] for e in self._err_series]
        ax.plot(t, [e[1] for e in self._err_series], 'b-', label='Fuzyon (EKF)')
        ax.plot(t, [e[2] for e in self._err_series], 'r--', label='Ham odometri')
        ax.set_xlabel('sim zaman (s)')
        ax.set_ylabel('konum hatasi (m)')
        ax.set_title(f'Konum hatasi - {self._label}')
        ax.legend()
        ax.grid(True, alpha=0.3)
        fig.tight_layout()
        fig.savefig(os.path.join(self._out, f'eval_{self._label}_err.png'), dpi=110)
        plt.close(fig)


def main(args=None):
    """Dugumu baslat."""
    rclpy.init(args=args)
    node = MissionEvaluator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
