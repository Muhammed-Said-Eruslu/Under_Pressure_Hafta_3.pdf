"""
Kırmızı hedefi config/target_path.yaml'daki yol boyunca taşıyan düğüm.

Yöntem: Gazebo'nun /world/up_test_world/set_pose servisi (UserCommands
sistemi). ros_gz_bridge bu servisi ROS'a ros_gz_interfaces/srv/SetEntityPose
olarak açar. Düğüm saniyede 'rate' kez yolun o anki konumunu hesaplar ve
hedefi oraya koyar. Hedef statik model olduğu için fizik (yerçekimi,
kaldırma kuvveti) onu etkilemez; konumu tamamen bu düğüm belirler.

Zaman: yol, simülasyon zamanına göre ilerler. Böylece
 - Gazebo gerçek zamandan yavaş çalışsa da hedef sahnede hep aynı yolu izler,
 - simülasyon duraklatılınca hedef de durur,
 - her çalıştırmada yol, düğümün başladığı andan itibaren aynıdır.
Sim zamanı /world/up_test_world/stats (WorldStatistics, ~10 Hz) mesajından
okunur; iki mesaj arasındaki süre gerçek saatle tamamlanır (SimClock).
/clock kullanılmaz: Gazebo onu her fizik adımında (1000 Hz) yayınlar ve
Python düğümünde ~%80 CPU harcatıp WSL'de kamera çizimini yavaşlatıyordu.

Ek çıktı: /target_mover/pose (geometry_msgs/PoseStamped). Her komutun
konumu ve sim zamanı; detection_evaluator referans konum olarak kullanır.
"""

import os
import signal
import time

from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Time
from geometry_msgs.msg import PoseStamped
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from ros_gz_interfaces.msg import Entity, WorldStatistics
from ros_gz_interfaces.srv import SetEntityPose

from up_week2.target_path import TargetPath

NS = 1_000_000_000


class SimClock:
    """
    Seyrek gelen sim zamanı ölçümlerinden "şu anki" sim zamanını tahmin eder.

    sim_now = son ölçülen sim zamanı + (o ölçümden beri geçen gerçek süre) * RTF
    Simülasyon duraklatılmışsa tahmin yapılmaz, son ölçüm döner.
    Ölçüm 'max_gap' saniyeden eskiyse (Gazebo durdu/kapandı) None döner.
    """

    def __init__(self, max_gap=1.0):
        self.max_gap = max_gap
        self.sim_ns = None      # son ölçülen sim zamanı (ns)
        self.wall = 0.0         # o ölçümün geldiği gerçek an (time.monotonic)
        self.paused = False
        self.rtf = 1.0          # gerçek zaman oranı (sim saniyesi / gerçek saniye)
        self.last_ns = 0        # dönen değerler hiç geri gitmesin

    def update(self, sim_ns, paused, rtf):
        if self.sim_ns is not None and sim_ns < self.sim_ns - NS:
            self.last_ns = 0    # sim sıfırlandı / yeniden başladı
        self.sim_ns, self.paused = sim_ns, paused
        self.rtf = rtf if 0.0 < rtf < 2.0 else 1.0
        self.wall = time.monotonic()

    def now_ns(self):
        if self.sim_ns is None:
            return None
        elapsed = time.monotonic() - self.wall
        if elapsed > self.max_gap:
            return None
        estimate = self.sim_ns if self.paused else self.sim_ns + int(elapsed * self.rtf * NS)
        self.last_ns = max(self.last_ns, estimate)
        return self.last_ns


class TargetMover(Node):

    def __init__(self):
        super().__init__('target_mover')
        default_path = os.path.join(
            get_package_share_directory('up_week2'), 'config', 'target_path.yaml')
        self.declare_parameter('path_file', default_path)
        self.declare_parameter('model_name', 'red_target')
        self.declare_parameter('world_name', 'up_test_world')
        self.declare_parameter('rate', 30.0)

        path_file = self.get_parameter('path_file').value
        self.model = self.get_parameter('model_name').value
        world = self.get_parameter('world_name').value
        rate = float(self.get_parameter('rate').value)

        self.path = TargetPath.from_yaml(path_file)
        self.clock = SimClock()
        self.create_subscription(
            WorldStatistics, f'/world/{world}/stats', self.stats_callback, 10)
        self.client = self.create_client(SetEntityPose, f'/world/{world}/set_pose')
        self.pub_pose = self.create_publisher(PoseStamped, '/target_mover/pose', 10)

        self.t0 = None        # yolun başladığı sim zamanı (ns)
        self.last_t = None    # son komut verilen sim zamanı (ns)
        self.pending = None   # cevabı beklenen servis çağrısı
        self.pending_since = 0.0
        self.phase = None     # şu anki aşama adı (log için)
        self.create_timer(1.0 / rate, self.tick)

        self.get_logger().info(
            f'Yol yuklendi: {path_file} ({len(self.path.segments)} parca, '
            f'tur suresi {self.path.duration:.2f} s)')

    def stats_callback(self, msg):
        sim_ns = msg.sim_time.sec * NS + msg.sim_time.nanosec
        if self.clock.sim_ns is not None and sim_ns < self.clock.sim_ns - NS:
            self.t0 = None    # simülasyon yeniden başladı -> yol da baştan
        self.clock.update(sim_ns, msg.paused, msg.real_time_factor)

    def tick(self):
        now = self.clock.now_ns()
        if now is None:
            self.get_logger().info('Gazebo sim zamani bekleniyor...', throttle_duration_sec=5.0)
            return
        if not self.client.service_is_ready():
            self.get_logger().info('set_pose servisi bekleniyor...', throttle_duration_sec=5.0)
            return
        if self.t0 is None:
            self.t0 = now
            self.get_logger().info('Hedef yolu basladi')
        if now == self.last_t:
            return  # sim duraklatılmış; hedef zaten yerinde
        if self.pending is not None and not self.pending.done():
            # Önceki komut henüz işlenmedi; istek yığma. 1 s'de cevap gelmezse
            # (ör. köprü yeniden başladı) o çağrıdan vazgeç ki hedef takılı kalmasın.
            if time.monotonic() - self.pending_since < 1.0:
                return
            self.client.remove_pending_request(self.pending)
            self.get_logger().warn('set_pose cevap vermedi, komut yeniden gonderiliyor')

        t = (now - self.t0) / NS
        (x, y, z), phase = self.path.at(t)

        request = SetEntityPose.Request()
        request.entity.name = self.model
        request.entity.type = Entity.MODEL
        request.pose.position.x, request.pose.position.y, request.pose.position.z = x, y, z
        request.pose.orientation.w = 1.0
        self.pending = self.client.call_async(request)
        self.pending_since = time.monotonic()
        self.last_t = now

        pose = PoseStamped()
        pose.header.stamp = Time(sec=now // NS, nanosec=now % NS)
        pose.header.frame_id = 'world'
        pose.pose = request.pose
        self.pub_pose.publish(pose)

        if phase != self.phase:
            self.phase = phase
            self.get_logger().info(
                f'Asama: {phase}  (t={t % self.path.duration:.1f} s, '
                f'konum=({x:.2f}, {y:.2f}, {z:.2f}))')


def main(args=None):
    rclpy.init(args=args)
    node = TargetMover()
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
