#!/usr/bin/env python3
"""
state_estimator: aday tarafindan yazilmis EKF ile sensor fuzyonu.

Durum vektoru:  s = [x, y, theta, v, omega]
  x, y    : odom (= dunya) cercevesinde konum (m)
  theta   : yonelim (rad)
  v       : ileri (govde x) hiz (m/s)
  omega   : yaw hizi (rad/s)

Surec modeli (sabit hiz / unicycle):
  x'     = x + v cos(theta) dt
  y'     = y + v sin(theta) dt
  theta' = theta + omega dt
  v', omega' = sabit (+ surec gurultusu)

Olcumler ve duzelttikleri durum:
  Manyetometre (mutlak yaw)  -> theta   (yon suruklenmesini sinirlar)
  IMU yaw hizi (gyro z)      -> omega
  DVL ileri hiz (vx)         -> v

Manyetometre yaw'i: dunya manyetik alani +x dogrultusunda oldugundan govde
cercevesindeki olcumden yaw = atan2(-my, mx). Mutlaktir (surukلenmez), yalnizca
gurultuludur -> fuzyon yonu sinirli tutar.

Yayinlar:
  /odometry/filtered : fuzyon kestirimi (kovaryansli), >= 20 Hz, TF odom->base_link
  /odometry/raw      : yalnizca gyro yaw hizi (surukلenir) + bias'li DVL hizi ile
                       olu hesap -> fuzyonun katkisi kiyaslanabilsin

Baslangic pozu (start_x, start_y, start_yaw) launch parametresidir (calisma-ani
ground truth degil); EKF burada baslatilir, boylece odom cercevesi dunya ile
cakisir ve kestirim degerlendirme araciyla dogrudan kiyaslanabilir.

Dayaniklilik: bir olcum 2 saniyeden uzun gelmezse ilgili duzeltme atlanir, dugum
calismaya devam eder ve durumu bildirir. Olcum geri gelince kendiliginden kullanilir.
"""
import math

import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from geometry_msgs.msg import TransformStamped, TwistStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, MagneticField
from tf2_ros import TransformBroadcaster


def wrap(angle):
    """Aciyi [-pi, pi] araligina indir."""
    return math.atan2(math.sin(angle), math.cos(angle))


def quat_from_yaw(yaw):
    """Yaw acisindan (x, y, z, w) quaternion dondur."""
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


class StateEstimator(Node):
    """[x, y, theta, v, omega] durumunu EKF ile kestiren dugum."""

    def __init__(self):
        """Parametreleri yukle, EKF'i ve ROS arayuzunu kur."""
        super().__init__('state_estimator')
        self.declare_parameter('rate', 50.0)
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('publish_tf', True)
        self.declare_parameter('q_std', [0.02, 0.02, 0.01, 0.30, 0.50])
        self.declare_parameter('r_yaw', 0.03)       # rad (manyetometre)
        self.declare_parameter('r_omega', 0.02)     # rad/s (gyro)
        self.declare_parameter('r_v', 0.08)         # m/s (DVL)
        self.declare_parameter('sensor_timeout', 2.0)
        self.declare_parameter('start_x', 0.0)
        self.declare_parameter('start_y', 0.0)
        self.declare_parameter('start_yaw', 0.0)

        self._rate = float(self.get_parameter('rate').value)
        self._odom_frame = self.get_parameter('odom_frame').value
        self._base_frame = self.get_parameter('base_frame').value
        self._publish_tf = bool(self.get_parameter('publish_tf').value)
        q = np.array(self.get_parameter('q_std').value, dtype=float)
        self._Q = np.diag(q ** 2)
        self._r_yaw = float(self.get_parameter('r_yaw').value)
        self._r_omega = float(self.get_parameter('r_omega').value)
        self._r_v = float(self.get_parameter('r_v').value)
        self._timeout = float(self.get_parameter('sensor_timeout').value)
        sx = float(self.get_parameter('start_x').value)
        sy = float(self.get_parameter('start_y').value)
        syaw = float(self.get_parameter('start_yaw').value)

        # EKF durumu: bilinen baslangic pozunda baslat
        self._s = np.array([sx, sy, syaw, 0.0, 0.0])
        self._P = np.diag([0.05, 0.05, 0.05, 0.1, 0.1])
        self._last_predict = None

        self._mag_yaw = None
        self._mag_time = -1e9
        self._imu_omega = None
        self._imu_time = -1e9
        self._dvl_v = None
        self._dvl_time = -1e9
        self._mag_down = False
        self._imu_down = False
        self._dvl_down = False

        # Ham odometri (olu hesap): baslangic pozunda baslat
        self._raw = np.array([sx, sy, syaw])
        self._raw_last = None

        self.sub_mag = self.create_subscription(
            MagneticField, '/mag', self._on_mag, qos_profile_sensor_data)
        self.sub_imu = self.create_subscription(
            Imu, '/imu/data', self._on_imu, qos_profile_sensor_data)
        self.sub_dvl = self.create_subscription(
            TwistStamped, '/dvl/twist', self._on_dvl, 10)
        self.pub_filt = self.create_publisher(Odometry, '/odometry/filtered', 10)
        self.pub_raw = self.create_publisher(Odometry, '/odometry/raw', 10)
        self._tf = TransformBroadcaster(self)

        self.timer = self.create_timer(1.0 / self._rate, self._on_timer)
        self.get_logger().info(
            f'state_estimator (EKF) basladi: {self._rate:.0f} Hz, '
            f'baslangic=({sx:.2f},{sy:.2f},{math.degrees(syaw):.0f}deg)')

    def _now(self):
        """Sim zamani (s)."""
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_mag(self, msg: MagneticField):
        """Manyetometreden mutlak yaw: dunya alani +x -> yaw = atan2(-my, mx)."""
        mx = msg.magnetic_field.x
        my = msg.magnetic_field.y
        self._mag_yaw = math.atan2(-my, mx)
        self._mag_time = self._now()

    def _on_imu(self, msg: Imu):
        """IMU yaw hizini (gyro z) sakla."""
        self._imu_omega = msg.angular_velocity.z
        self._imu_time = self._now()

    def _on_dvl(self, msg: TwistStamped):
        """DVL ileri hiz olcumunu sakla."""
        self._dvl_v = msg.twist.linear.x
        self._dvl_time = self._now()

    def _predict(self, dt):
        """Durumu surec modeliyle ileri tasi ve kovaryansi guncelle."""
        x, y, th, v, w = self._s
        self._s[0] = x + v * math.cos(th) * dt
        self._s[1] = y + v * math.sin(th) * dt
        self._s[2] = wrap(th + w * dt)
        F = np.eye(5)
        F[0, 2] = -v * math.sin(th) * dt
        F[0, 3] = math.cos(th) * dt
        F[1, 2] = v * math.cos(th) * dt
        F[1, 3] = math.sin(th) * dt
        F[2, 4] = dt
        self._P = F @ self._P @ F.T + self._Q * dt

    def _update(self, z, h, H, r, angle=False):
        """Tek olcumlu (skaler) EKF guncellemesi."""
        H = np.array(H, dtype=float).reshape(1, 5)
        y = z - h
        if angle:
            y = wrap(y)
        S = (H @ self._P @ H.T)[0, 0] + r
        K = (self._P @ H.T) / S
        self._s = self._s + (K.flatten() * y)
        self._s[2] = wrap(self._s[2])
        self._P = (np.eye(5) - K @ H) @ self._P

    def _on_timer(self):
        """Predict + mevcut olcumlerle update + yayinla."""
        now = self._now()
        if self._last_predict is None:
            self._last_predict = now
            return
        dt = now - self._last_predict
        self._last_predict = now
        if dt <= 0.0 or dt > 1.0:
            return

        self._predict(dt)

        # Manyetometre: mutlak yaw
        if (now - self._mag_time) <= self._timeout and self._mag_yaw is not None:
            self._update(self._mag_yaw, self._s[2], [0, 0, 1, 0, 0],
                         self._r_yaw, angle=True)
            self._flag('_mag_down', False, 'Manyetometre')
        else:
            self._flag('_mag_down', True, 'Manyetometre')

        # IMU: yaw hizi
        if (now - self._imu_time) <= self._timeout and self._imu_omega is not None:
            self._update(self._imu_omega, self._s[4], [0, 0, 0, 0, 1],
                         self._r_omega)
            self._flag('_imu_down', False, 'IMU')
        else:
            self._flag('_imu_down', True, 'IMU')

        # DVL: ileri hiz
        if (now - self._dvl_time) <= self._timeout and self._dvl_v is not None:
            self._update(self._dvl_v, self._s[3], [0, 0, 0, 1, 0], self._r_v)
            self._flag('_dvl_down', False, 'DVL')
        else:
            self._flag('_dvl_down', True, 'DVL')

        self._update_raw(now)
        self._publish(now)

    def _flag(self, attr, down, name):
        """Sensor kesinti/geri gelme durumunu bir kez bildir."""
        was = getattr(self, attr)
        if down and not was:
            self.get_logger().warn(f'{name} 2s+ veri yok; kalan sensorlerle devam')
        elif not down and was:
            self.get_logger().info(f'{name} verisi geri geldi')
        setattr(self, attr, down)

    def _update_raw(self, now):
        """Ham odometri: gyro yaw hizi (surukлenir) + bias'li DVL ile olu hesap."""
        if self._raw_last is None:
            self._raw_last = now
            return
        dt = now - self._raw_last
        self._raw_last = now
        if dt <= 0 or dt > 1.0:
            return
        v = self._dvl_v if self._dvl_v is not None else 0.0
        w = self._imu_omega if self._imu_omega is not None else 0.0
        self._raw[2] = wrap(self._raw[2] + w * dt)
        self._raw[0] += v * math.cos(self._raw[2]) * dt
        self._raw[1] += v * math.sin(self._raw[2]) * dt

    def _make_odom(self, x, y, th, v, w, cov_xy, cov_yaw):
        """nav_msgs/Odometry mesaji olustur."""
        msg = Odometry()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self._odom_frame
        msg.child_frame_id = self._base_frame
        msg.pose.pose.position.x = float(x)
        msg.pose.pose.position.y = float(y)
        qx, qy, qz, qw = quat_from_yaw(th)
        msg.pose.pose.orientation.x = qx
        msg.pose.pose.orientation.y = qy
        msg.pose.pose.orientation.z = qz
        msg.pose.pose.orientation.w = qw
        pc = [0.0] * 36
        pc[0] = cov_xy
        pc[7] = cov_xy
        pc[35] = cov_yaw
        msg.pose.covariance = pc
        msg.twist.twist.linear.x = float(v)
        msg.twist.twist.angular.z = float(w)
        tc = [0.0] * 36
        tc[0] = self._r_v
        tc[35] = self._r_omega
        msg.twist.covariance = tc
        return msg

    def _publish(self, now):
        """Fuzyon ve ham odometriyi ve TF'i yayinla."""
        x, y, th, v, w = self._s
        self.pub_filt.publish(self._make_odom(
            x, y, th, v, w, self._P[0, 0], self._P[2, 2]))
        self.pub_raw.publish(self._make_odom(
            self._raw[0], self._raw[1], self._raw[2],
            self._dvl_v or 0.0, self._imu_omega or 0.0, 0.0, 0.0))

        if self._publish_tf:
            t = TransformStamped()
            t.header.stamp = self.get_clock().now().to_msg()
            t.header.frame_id = self._odom_frame
            t.child_frame_id = self._base_frame
            t.transform.translation.x = float(x)
            t.transform.translation.y = float(y)
            qx, qy, qz, qw = quat_from_yaw(th)
            t.transform.rotation.x = qx
            t.transform.rotation.y = qy
            t.transform.rotation.z = qz
            t.transform.rotation.w = qw
            self._tf.sendTransform(t)


def main(args=None):
    """Dugumu baslat."""
    rclpy.init(args=args)
    node = StateEstimator()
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
