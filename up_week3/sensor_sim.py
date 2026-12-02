#!/usr/bin/env python3
"""
sensor_sim: gurultulu DVL (hiz) olcumu ureten dugum.

Gazebo'nun verdigi GERCEK govde hizini (/auv/ground_truth, OdometryPublisher,
twist base_link cercevesinde) alir, uzerine Gauss gurultusu VE sabit bir SAPMA
(bias) ekleyerek DVL benzeri bir hiz sensoru ciktisi uretir: /dvl/twist.

Onemli: gercek konum (ground truth) yalnizca BURADA, gurultulu bir OLCUM uretmek
icin kullanilir. Uretilen /dvl/twist bir olcumdur, ground truth degildir; fuzyon
(state_estimator) ve kesif (maze_explorer) yalnizca bu gurultulu olcumu gorur.

Sensor kesintisi gosterimi: dropout_start >= 0 ise, sim zamani bu degerden
baslayip dropout_dur saniye boyunca DVL YAYINI DURDURULUR (degerlendirme araci ve
demo icin tekrarlanabilir kesinti). Kesinti bitince yayin kendiliginden devam eder.
"""
import random

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry


class SensorSim(Node):
    """Gercek hizdan gurultulu + bias'li DVL hiz olcumu uretir."""

    def __init__(self):
        """Parametreleri yukle, abonelik ve yayinciyi kur."""
        super().__init__('sensor_sim')
        self.declare_parameter('dvl_noise_std', 0.02)       # m/s, Gauss std
        self.declare_parameter('dvl_bias_x', 0.03)          # m/s, sabit sapma (ileri)
        self.declare_parameter('dvl_bias_y', -0.015)        # m/s, sabit sapma (yanal)
        self.declare_parameter('publish_rate', 20.0)        # Hz
        self.declare_parameter('dropout_start', -1.0)       # s (sim), <0 = kapali
        self.declare_parameter('dropout_dur', 5.0)          # s
        self.declare_parameter('seed', 12345)

        self._rng = random.Random(self.get_parameter('seed').value)
        self._std = self.get_parameter('dvl_noise_std').value
        self._bias_x = self.get_parameter('dvl_bias_x').value
        self._bias_y = self.get_parameter('dvl_bias_y').value
        self._drop_start = self.get_parameter('dropout_start').value
        self._drop_dur = self.get_parameter('dropout_dur').value

        self._last_twist = None     # (vx, vy) gercek govde hizi
        self._dropout_announced = False

        self.sub = self.create_subscription(
            Odometry, '/auv/ground_truth', self._on_truth, qos_profile_sensor_data)
        self.pub = self.create_publisher(TwistStamped, '/dvl/twist', 10)

        rate = self.get_parameter('publish_rate').value
        self.timer = self.create_timer(1.0 / rate, self._on_timer)
        self.get_logger().info(
            f'sensor_sim basladi: DVL gurultu std={self._std} m/s, '
            f'bias=({self._bias_x}, {self._bias_y}) m/s')

    def _on_truth(self, msg: Odometry):
        """Gercek govde hizini sakla (base_link cercevesi)."""
        self._last_twist = (msg.twist.twist.linear.x, msg.twist.twist.linear.y)

    def _sim_now(self):
        """Sim zamanini saniye olarak dondur."""
        return self.get_clock().now().nanoseconds * 1e-9

    def _in_dropout(self):
        """Simdi planli kesinti penceresinde miyiz."""
        if self._drop_start < 0.0:
            return False
        t = self._sim_now()
        return self._drop_start <= t < (self._drop_start + self._drop_dur)

    def _on_timer(self):
        """Gurultulu + bias'li DVL olcumunu yayinla (kesinti disinda)."""
        if self._last_twist is None:
            return
        if self._in_dropout():
            if not self._dropout_announced:
                self.get_logger().warn(
                    f'DVL kesintisi basladi (sim t={self._sim_now():.1f}s, '
                    f'{self._drop_dur:.0f}s)')
                self._dropout_announced = True
            return
        if self._dropout_announced:
            self.get_logger().info('DVL yayini yeniden basladi')
            self._dropout_announced = False

        vx, vy = self._last_twist
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.twist.linear.x = vx + self._bias_x + self._rng.gauss(0.0, self._std)
        msg.twist.linear.y = vy + self._bias_y + self._rng.gauss(0.0, self._std)
        self.pub.publish(msg)


def main(args=None):
    """Dugumu baslat."""
    rclpy.init(args=args)
    node = SensorSim()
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
