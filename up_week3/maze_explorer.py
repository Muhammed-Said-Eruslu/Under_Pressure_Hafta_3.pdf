#!/usr/bin/env python3
"""
maze_explorer: otonom labirent kesfi + kirmizi hedefe gorsel servolama.

Yalnizca sensor verilerini (lidar /scan) ve kendi kestirdigi konumu
(/odometry/filtered) kullanir. Labirent DUZENI (duvar konumlari, hedef yeri)
onceden BILINMEZ; yalnizca bir izgara varsayimi (hucre boyu) ve kendi baslangic
pozu bilinir (launch parametresi). Duvarlar her hucrede lidar ile algilanir.

Durum makinesi:
  EXPLORE  : hucre-tabanli SAG-EL kurali. Her hucre merkezinde lidar ile sag/on/
             sol yonlerdeki duvarlar algilanir; oncelik sag > on > sol > geri.
             Bu, grid simulasyonunda (tools/make_maze.py) hedefe ulastigi
             dogrulanan ayrik kuralin surekli karsiligidir -> cikmaz ve dongulerde
             takilmaz, hedefe ulasir.
  APPROACH : kirmizi hedef kararli tespit edilince /vision/target_offset ile
             hedefi merkeze alip on lidar mesafesiyle 1.0 m'ye yaklasir.
  DONE     : gorev tamam; arac durur, /mission/complete=true (latch).

Cikti: /auv/cmd_vel (Twist), /explorer/path (Path), /mission/complete (Bool).
Kontrol parametreleri config/controller.yaml'dan; ros2 param set ile degistirilebilir.
"""
import math
import statistics
from collections import deque

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rcl_interfaces.msg import SetParametersResult

from geometry_msgs.msg import PointStamped, PoseStamped, Twist
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool
from vision_msgs.msg import Detection2DArray

# Yon indeksleri: 0=Dogu(+x), 1=Kuzey(+y), 2=Bati(-x), 3=Guney(-y)
DIRV = {0: (1, 0), 1: (0, 1), 2: (-1, 0), 3: (0, -1)}
DIRYAW = {0: 0.0, 1: math.pi / 2, 2: math.pi, 3: -math.pi / 2}


def clamp(val, lo, hi):
    """Degeri [lo, hi] araligina sinirla."""
    return max(lo, min(hi, val))


def wrap(a):
    """Aciyi [-pi, pi] araligina indir."""
    return math.atan2(math.sin(a), math.cos(a))


class MazeExplorer(Node):
    """Hucre-tabanli sag-el kesfi + gorsel servolama ile otonom gorev dugumu."""

    EXPLORE = 'EXPLORE'
    APPROACH = 'APPROACH'
    DONE = 'DONE'

    def __init__(self):
        """Parametreleri yukle, ROS arayuzunu ve durum makinesini kur."""
        super().__init__('maze_explorer')
        self._declare_params()
        self.add_on_set_parameters_callback(self._validate_params)

        self._state = self.EXPLORE
        self._nav = 'DECIDE'
        c = self._p('cell_size')
        self._cell = (max(0, int(self._p('start_x') / c)),
                      max(0, int(self._p('start_y') / c)))
        self._heading = int(round(self._p('start_yaw') / (math.pi / 2))) % 4
        self._goal_xy = None
        self._try_heading = self._heading     # denenen yon (henuz onaylanmadi)
        self._blocked = set()                 # bu hucrede gercek duvar cikan yonler
        self._try_pos = None                  # deneme basi poz (ilerleme kontrolu)
        self._try_time = None

        self._scan = None
        self._pose = None
        self._target_detected = False
        self._target_offset = None
        self._detect_count = 0
        self._vis_samples = deque(maxlen=120)
        self._vis_scales = deque(maxlen=25)
        self._visual_distance = None
        self._target_height = None
        self._good_since = None
        self._hold_pose = None
        self._done = False

        self._path = Path()
        self._path.header.frame_id = self._p('odom_frame')
        self._last_path_t = 0.0

        self.create_subscription(LaserScan, '/scan', self._on_scan,
                                 qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odometry/filtered', self._on_odom, 10)
        self.create_subscription(Bool, '/vision/target_detected',
                                 self._on_detected, 10)
        self.create_subscription(PointStamped, '/vision/target_offset',
                                 self._on_offset, 10)
        self.create_subscription(Detection2DArray, '/vision/detections',
                                 self._on_detections, 10)
        self.pub_cmd = self.create_publisher(Twist, '/auv/cmd_vel', 10)
        self.pub_path = self.create_publisher(Path, '/explorer/path', 10)
        self.pub_done = self.create_publisher(Bool, '/mission/complete', 1)

        self.timer = self.create_timer(0.05, self._control_loop)
        self.get_logger().info(
            f'maze_explorer basladi: EXPLORE (hucre-tabanli sag-el), '
            f'hucre={self._p("cell_size")}m, yon={self._heading}')

    # ---------- parametreler ----------
    def _declare_params(self):
        """Kontrol parametrelerini tanimla."""
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('start_x', 0.9)
        self.declare_parameter('start_y', 0.9)
        self.declare_parameter('start_yaw', 1.5708)
        self.declare_parameter('cell_size', 1.8)
        self.declare_parameter('open_thresh', 1.3)      # m: bu ustu = gecilebilir
        self.declare_parameter('cruise_speed', 0.32)
        self.declare_parameter('turn_speed', 0.9)
        self.declare_parameter('yaw_tol', 0.12)         # rad: once don, sonra git
        self.declare_parameter('cell_tol', 0.22)        # m: hucreye varma
        self.declare_parameter('drive_kp', 1.6)         # yon duzeltme kazanci
        self.declare_parameter('center_kp', 0.5)        # koridor ortalama kazanci
        self.declare_parameter('safety_margin', 0.28)   # m carpisma guvenlik
        # Gorsel yaklasma
        self.declare_parameter('approach_speed', 0.22)
        self.declare_parameter('vis_kp_ang', 1.2)
        self.declare_parameter('approach_kp', 0.6)
        self.declare_parameter('target_distance', 1.1)
        self.declare_parameter('camera_forward_offset', 0.26)
        self.declare_parameter('distance_tol', 0.15)
        self.declare_parameter('offset_tol', 0.1)
        self.declare_parameter('hold_time', 5.0)
        self.declare_parameter('confirm_frames', 4)
        self.declare_parameter('min_target_area_entry', 0.002)
        self.declare_parameter('min_target_area_keep', 0.0005)
        self.declare_parameter('min_target_height_hold', 52.0)
        self.declare_parameter('max_target_height_hold', 76.0)
        self.declare_parameter('max_target_area_hold', 0.08)
        self.declare_parameter('max_target_vertical_entry', 0.95)

    def _validate_params(self, params):
        """Gecersiz parametre degerlerini reddet."""
        positive = {'cell_size', 'open_thresh', 'cruise_speed', 'turn_speed',
                    'cell_tol', 'drive_kp', 'safety_margin', 'approach_speed',
                    'vis_kp_ang', 'approach_kp', 'target_distance', 'distance_tol',
                    'offset_tol', 'hold_time', 'min_target_area_entry',
                    'min_target_area_keep', 'min_target_height_hold',
                    'max_target_height_hold',
                    'max_target_area_hold',
                    'max_target_vertical_entry'}
        for p in params:
            if p.name in positive and p.value is not None and p.value <= 0.0:
                return SetParametersResult(
                    successful=False,
                    reason=f'{p.name} pozitif olmali, verilen: {p.value}')
            if p.name == 'confirm_frames' and p.value is not None and p.value < 1:
                return SetParametersResult(
                    successful=False, reason='confirm_frames >= 1 olmali')
            if (p.name == 'camera_forward_offset' and p.value is not None and
                    p.value < 0.0):
                return SetParametersResult(
                    successful=False, reason='camera_forward_offset negatif olamaz')
        return SetParametersResult(successful=True)

    def _p(self, name):
        """Parametre degerini oku."""
        return self.get_parameter(name).value

    # ---------- geri cagrilar ----------
    def _now(self):
        """Sim zamani (s)."""
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_scan(self, msg):
        """Lidar taramasini sakla."""
        self._scan = msg

    def _on_odom(self, msg):
        """Kestirilen konumu sakla ve yola ekle."""
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self._pose = (msg.pose.pose.position.x, msg.pose.pose.position.y, yaw)
        t = self._now()
        if t - self._last_path_t > 0.3:
            self._last_path_t = t
            ps = PoseStamped()
            ps.header = msg.header
            ps.pose = msg.pose.pose
            self._path.poses.append(ps)
            self._path.header.stamp = msg.header.stamp
            self.pub_path.publish(self._path)

    def _on_detected(self, msg):
        """Kararli kirmizi tespit durumunu izle."""
        self._detect_count = self._detect_count + 1 if msg.data else 0
        self._target_detected = msg.data
        if not msg.data:
            self._vis_samples.clear()
            self._vis_scales.clear()
            self._visual_distance = None
            self._target_height = None

    def _on_offset(self, msg):
        """Hedef merkezinin normalize sapmasini sakla (PointStamped: x,y,z)."""
        self._target_offset = (msg.point.x, msg.point.y, msg.point.z)

    def _on_detections(self, msg):
        """Hedefin piksel yuksekliginden hareket tabanli menzil kestir."""
        if msg.detections:
            self._target_height = msg.detections[0].bbox.size_y
            self._update_visual_range(self._target_height)
        else:
            self._target_height = None

    def _update_visual_range(self, size):
        """
        Gorunur boyutun hareketle degisiminden hedef menzilini kestir.

        Sabit hedefin gorunur piksel yuksekligi s icin s=k/d'dir.
        Iki poz arasindaki ilerleme ve boyut degisimi k'yi verir; hedefin dunya
        koordinati veya fiziksel boyutu gerekmez. Medyan tek karelik kirpilmaya
        dayaniklidir. Yalniz benzer bakis yonlu olcumler karsilastirilir.
        """
        if self._pose is None or size <= 0.0:
            return
        x, y, yaw = self._pose
        candidates = []
        for px, py, pyaw, psize in self._vis_samples:
            moved = math.hypot(x - px, y - py)
            if not (0.25 <= moved <= 0.8 and abs(wrap(yaw - pyaw)) < 0.25):
                continue
            delta = abs(size - psize)
            if delta < 0.15 * min(size, psize):
                continue
            scale = moved * size * psize / delta
            if 30.0 < scale < 600.0:
                candidates.append((abs(moved - 0.45), scale))
        if candidates:
            self._vis_scales.append(min(candidates)[1])
        self._vis_samples.append((x, y, yaw, size))
        if len(self._vis_scales) >= 3:
            self._visual_distance = statistics.median(self._vis_scales) / size

    # ---------- lidar ----------
    def _sector_min(self, lo_deg, hi_deg):
        """[lo_deg, hi_deg] (derece, 0=on) aralgindaki en kucuk gecerli menzil."""
        s = self._scan
        if s is None:
            return float('inf')
        lo, hi = math.radians(lo_deg), math.radians(hi_deg)
        best = float('inf')
        for i in range(len(s.ranges)):
            ang = s.angle_min + i * s.angle_increment
            if ang < lo or ang > hi:
                continue
            r = s.ranges[i]
            if math.isinf(r) or math.isnan(r) or r <= s.range_min:
                r = s.range_max
            best = min(best, r)
        return best

    def _cell_center(self, i, j):
        """Hucre (i, j) merkezinin dunya koordinati."""
        c = self._p('cell_size')
        return ((i + 0.5) * c, (j + 0.5) * c)

    # ---------- kontrol dongusu ----------
    def _control_loop(self):
        """Durum makinesini isletir ve cmd_vel yayinlar."""
        self._publish_done(self._done)
        if self._done:
            self.pub_cmd.publish(Twist())
            return
        if self._scan is None or self._pose is None:
            return

        vis_near = (self._visual_distance is not None and
                    0.2 < self._visual_distance < 1.8)
        visible = self._target_offset is not None
        early_entry = (visible and vis_near and
                       abs(self._target_offset[1]) <
                       self._p('max_target_vertical_entry') and
                       self._target_offset[2] > self._p('min_target_area_entry'))
        close_entry = (visible and abs(self._target_offset[1]) < 0.7 and
                       self._target_offset[2] > 0.10)
        if (self._state == self.EXPLORE and
                self._detect_count >= self._p('confirm_frames') and
                (early_entry or close_entry)):
            self._state = self.APPROACH
            self.get_logger().info('Hedef kararli tespit edildi -> APPROACH')

        cmd = self._approach() if self._state == self.APPROACH else self._explore()
        self.pub_cmd.publish(cmd)
        self._debug(cmd)

    # ---------- EXPLORE: hucre-tabanli sag-el ----------
    def _explore(self):
        """Hucre-tabanli sag-el: DECIDE (algila+sec) ve DRIVE (ilerle+onayla)."""
        now = self._now()
        if self._nav == 'DECIDE':
            return self._decide(now)
        return self._drive(now)

    def _decide(self, now):
        """
        Yan duvarlari (guvenilir) algila, sag-el ile bir yon SEC ve denemeye basla.

        WSL gpu_lidar'da ON okuma, iki yani duvarla cevrili duz koridorda zemine
        carpip hayalet yakin duvar verebilir; YAN okumalar guvenilirdir. Bu yuzden:
        sag/sol okumaya guvenilir, ON ise kisa okusa bile iki yan da duvarsa (duz
        koridor) muhtemelen artefakttir ve DENENIR. Yon kesin degil: komsu hucreye
        fiilen ILERLERSE acikti (_drive onaylar), TAKILIRSA gercek duvardi ve o yon
        bu hucrede 'blocked' isaretlenip yeniden karar verilir.

        Baslangic hucresi (0,0) guneybati kosesidir; i<0/j<0 hucreleri labirent
        disidir ve asla secilmez. Algilamadan once arac kisa sure hizalanir.
        """
        ts = self._p('turn_speed')
        _, _, yaw = self._pose
        align_err = wrap(DIRYAW[self._heading] - yaw)
        if abs(align_err) > self._p('yaw_tol'):
            cmd = Twist()
            cmd.angular.z = clamp(1.8 * align_err, -ts, ts)
            return cmd                    # hizalaniyor; DECIDE'da kal
        th = self._p('open_thresh')
        h = self._heading
        right = self._sector_min(-90, -72)
        front = self._sector_min(-9, 9)
        left = self._sector_min(72, 90)
        flanked = right < th and left < th
        # on: net acik VEYA (kisa ama iki yan duvar -> muhtemel artefakt, dene)
        front_try = front > th or flanked
        opts = [((h - 1) % 4, right > th),     # sag (yan: guvenilir)
                (h, front_try),                # on: dene-ve-onayla
                ((h + 1) % 4, left > th),       # sol (yan: guvenilir)
                ((h + 2) % 4, True)]            # geri: son care
        nh = None
        for cand, ok in opts:
            ni = self._cell[0] + DIRV[cand][0]
            nj = self._cell[1] + DIRV[cand][1]
            if ni < 0 or nj < 0 or cand in self._blocked:
                continue                  # labirent disi veya onceden duvar cikti
            if ok:
                nh = cand
                break
        if nh is None:                    # gecici bloklari temizle, sinir disina cikma
            self._blocked = set()
            for cand, ok in opts:
                ni = self._cell[0] + DIRV[cand][0]
                nj = self._cell[1] + DIRV[cand][1]
                if ni >= 0 and nj >= 0 and ok:
                    nh = cand
                    break
            if nh is None:
                return Twist()             # guvenli komsu bulunamadi
        self.get_logger().info(
            f'[DECIDE] hucre={self._cell} h={h} sag={right:.2f} on={front:.2f} '
            f'sol={left:.2f} blok={sorted(self._blocked)} -> dene={nh}')
        self._try_heading = nh
        self._heading = nh
        ni = self._cell[0] + DIRV[nh][0]
        nj = self._cell[1] + DIRV[nh][1]
        self._goal_xy = self._cell_center(ni, nj)
        self._try_pos = (self._pose[0], self._pose[1])
        self._try_time = now
        self._nav = 'DRIVE'
        return Twist()

    def _drive(self, now):
        """
        Denenen komsu hucre merkezine poz-tabanli git; ILERLEME ile onayla.

        Hedefe varirsa (ILERLEME) yon acikti -> hucre islenir. 4.5 s icinde yeterli
        ilerleme olmazsa gercek duvardir -> o yon bu hucrede 'blocked' ve yeniden
        karar. Boylece sahte ON okumasi gerçek duvardan ayrilir.
        """
        cmd = Twist()
        x, y, yaw = self._pose
        gx, gy = self._goal_xy
        dx, dy = gx - x, gy - y
        dist = math.hypot(dx, dy)
        if dist < self._p('cell_tol'):              # vardi -> yon acikti, ONAYLA
            # Hucreyi kestirilen poza GORE yeniden hesapla: artimli sayim zamanla
            # EKF pozundan kopuyor; poza sabitlemek ic tutarliligi korur.
            c = self._p('cell_size')
            ci = max(0, int(x / c))
            cj = max(0, int(y / c))
            self._cell = (ci, cj)
            self._blocked = set()
            self._nav = 'DECIDE'
            return cmd
        moved = math.hypot(x - self._try_pos[0], y - self._try_pos[1])
        if now - self._try_time > 4.5 and moved < 0.4:   # ilerleyemedi -> gercek duvar
            self.get_logger().info(
                f'[BLOK] hucre={self._cell} yon={self._try_heading} gercek duvar')
            self._blocked.add(self._try_heading)
            self._nav = 'DECIDE'
            return cmd
        if now - self._try_time > 12.0:
            self.get_logger().info(
                f'[BLOK] hucre={self._cell} yon={self._try_heading} '
                'hedef hucreye sure asimi')
            self._blocked.add(self._try_heading)
            self._nav = 'DECIDE'
            return cmd
        bearing = math.atan2(dy, dx)
        yaw_err = wrap(bearing - yaw)
        ts = self._p('turn_speed')
        if abs(yaw_err) > self._p('yaw_tol'):
            cmd.angular.z = clamp(1.8 * yaw_err, -ts, ts)   # yerinde don
            cmd.linear.x = 0.0
        else:
            d_l = self._sector_min(55, 90)
            d_r = self._sector_min(-90, -55)
            center = 0.0
            if d_l < 1.3 and d_r < 1.3:    # iki yan duvar yakin -> koridoru ortala
                center = self._p('center_kp') * (d_l - d_r)
            cmd.angular.z = clamp(self._p('drive_kp') * yaw_err + center, -ts, ts)
            front = self._sector_min(-25, 25)
            v = self._p('cruise_speed') * (0.5 if dist < 0.5 else 1.0)
            if front < self._p('safety_margin'):
                v = -0.05
            cmd.linear.x = v
        return cmd

    # ---------- APPROACH: gorsel servolama ----------
    def _approach(self):
        """Hedefi merkeze al, 1.0 m'ye yaklas, gorevi tamamla."""
        cmd = Twist()
        now = self._now()
        if not self._target_detected or self._target_offset is None:
            self.get_logger().info('Hedef kayboldu -> EXPLORE')
            self._good_since = None
            self._hold_pose = None
            self._state = self.EXPLORE
            self._nav = 'DECIDE'
            return Twist()

        if self._target_offset[2] < self._p('min_target_area_keep'):
            self.get_logger().info('Hedef gorunur alani kucuk -> EXPLORE')
            self._good_since = None
            self._hold_pose = None
            self._state = self.EXPLORE
            self._nav = 'DECIDE'
            return Twist()

        off_x = self._target_offset[0]
        front = self._sector_min(-5, 5)
        # Lidar govde merkezinde, kamera 0.26 m ileride. PDF kameradan hedef
        # yuzeyine 1.0 m ister; lidar menzilinden bu ofseti cikar.
        lidar_camera_dist = front - self._p('camera_forward_offset')
        camera_dist = (self._visual_distance if self._visual_distance is not None
                       and 0.2 < self._visual_distance < 3.0 else lidar_camera_dist)
        if self._good_since is not None:
            moved = math.hypot(self._pose[0] - self._hold_pose[0],
                               self._pose[1] - self._hold_pose[1])
            if abs(off_x) <= self._p('offset_tol') and moved < 0.10:
                # Robot dururken tek karelik menzil/alan titremesi fiziksel
                # mesafeyi degistirmez; 5 s'lik tutma bu durumda devam eder.
                if now - self._good_since >= self._p('hold_time'):
                    self._finish(camera_dist, off_x)
                return Twist()
            self._good_since = None
            self._hold_pose = None
        dist_err = camera_dist - self._p('target_distance')
        ts = self._p('turn_speed')
        cmd.angular.z = clamp(-self._p('vis_kp_ang') * off_x, -ts, ts)
        v = clamp(self._p('approach_kp') * dist_err, -0.08, self._p('approach_speed'))
        if abs(off_x) > 0.25:
            v = min(v, 0.05)
        cmd.linear.x = v

        in_tol = (abs(off_x) <= self._p('offset_tol') and
                  self._target_height is not None and
                  self._p('min_target_height_hold') <= self._target_height <=
                  self._p('max_target_height_hold') and
                  self._target_offset[2] <= self._p('max_target_area_hold') and
                  abs(dist_err) <= self._p('distance_tol'))
        if in_tol:
            # 5 saniyelik tutma boyunca geri surmek yan duvara carpabiliyordu.
            cmd.linear.x = 0.0
            cmd.angular.z = 0.0
            if self._good_since is None:
                self._good_since = now
                self._hold_pose = self._pose[:2]
                self.get_logger().info(
                    f'Hedef toleransta (|x|={abs(off_x):.3f}, '
                    f'kamera mesafesi={camera_dist:.2f}m); '
                    f'{self._p("hold_time"):.0f}s tutuluyor')
        return cmd

    def _finish(self, front, off_x):
        """Gorevi tamamla: dur ve /mission/complete=true."""
        self._done = True
        self._state = self.DONE
        self.pub_cmd.publish(Twist())
        self.get_logger().info(
            f'GOREV TAMAM: hedefe {front:.2f} m, |x|={abs(off_x):.3f}. '
            f'/mission/complete=true')

    def _publish_done(self, value):
        """/mission/complete durumunu yayinla."""
        msg = Bool()
        msg.data = bool(value)
        self.pub_done.publish(msg)

    def _debug(self, cmd):
        """~1 Hz tanilama logu."""
        self._dbg = getattr(self, '_dbg', 0) + 1
        if self._dbg % 20 != 0:
            return
        p = self._pose
        ps = f'({p[0]:.2f},{p[1]:.2f},{math.degrees(p[2]):.0f})' if p else '-'
        extra = (f'hucre={self._cell} yon={self._heading} nav={self._nav}'
                 if self._state == self.EXPLORE else
                 f'tespit={self._detect_count} gorsel_menzil={self._visual_distance}')
        self.get_logger().info(
            f'[{self._state}] poz={ps} {extra} v={cmd.linear.x:.2f} w={cmd.angular.z:.2f}')


def main(args=None):
    """Dugumu baslat."""
    rclpy.init(args=args)
    node = MazeExplorer()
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
