#!/usr/bin/env python3
"""Measure EKF and raw position errors around a five-second DVL outage."""
import csv
import math
import os
import statistics
import sys

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402


class DropoutAudit(Node):
    """Independent evaluation: ground truth is read only here."""

    def __init__(self):
        super().__init__('dropout_audit')
        self.filtered = None
        self.raw = None
        self.rows = []
        self.done = False
        self.create_subscription(Odometry, '/odometry/filtered', self.on_filtered, 10)
        self.create_subscription(Odometry, '/odometry/raw', self.on_raw, 10)
        self.create_subscription(Odometry, '/auv/ground_truth', self.on_truth,
                                 qos_profile_sensor_data)

    def on_filtered(self, msg):
        p = msg.pose.pose.position
        self.filtered = (p.x, p.y)

    def on_raw(self, msg):
        p = msg.pose.pose.position
        self.raw = (p.x, p.y)

    def on_truth(self, msg):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if t >= 45.0:
            self.done = True
            return
        if t < 30.0 or self.filtered is None or self.raw is None:
            return
        p = msg.pose.pose.position
        ef = math.hypot(p.x - self.filtered[0], p.y - self.filtered[1])
        er = math.hypot(p.x - self.raw[0], p.y - self.raw[1])
        self.rows.append((t, ef, er))


def main():
    out = sys.argv[1] if len(sys.argv) > 1 else 'docs/olcum/dvl_kesinti'
    os.makedirs(os.path.dirname(os.path.abspath(out)), exist_ok=True)
    rclpy.init()
    node = DropoutAudit()
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=1.0)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

    with open(out + '.csv', 'w', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(('sim_t', 'err_filtered_m', 'err_raw_m'))
        writer.writerows((f'{t:.3f}', f'{ef:.4f}', f'{er:.4f}')
                         for t, ef, er in node.rows)

    windows = ((30, 35, 'Kesinti oncesi'), (35, 40, 'DVL yok'),
               (40, 45, 'DVL geri geldi'))
    with open(out + '.md', 'w') as f:
        f.write('# DVL kesintisi: bagimsiz konum hatasi olcumu\n\n')
        f.write('`dropout_start:=35`, `dropout_dur:=5`; zaman Gazebo sim '
                'saniyesidir. Ground truth yalniz bu olcum dugumunde kullanilir.\n\n')
        f.write('| Pencere | Ornek | EKF hata ort. (m) | Ham hata ort. (m) |\n')
        f.write('|---|---:|---:|---:|\n')
        for start, end, label in windows:
            rows = [r for r in node.rows if start <= r[0] < end]
            if not rows:
                raise RuntimeError(f'{label}: olcum yok')
            ef = statistics.mean(r[1] for r in rows)
            er = statistics.mean(r[2] for r in rows)
            f.write(f'| {label} ({start}–{end} s) | {len(rows)} | '
                    f'{ef:.3f} | {er:.3f} |\n')
    fig, ax = plt.subplots(figsize=(7, 4))
    ax.plot([r[0] for r in node.rows], [r[1] for r in node.rows],
            label='EKF', color='tab:blue')
    ax.plot([r[0] for r in node.rows], [r[2] for r in node.rows],
            label='Ham', color='tab:red', linestyle='--')
    ax.axvspan(35, 40, color='orange', alpha=0.2, label='DVL kesintisi')
    ax.set(xlabel='Simulasyon zamani (s)', ylabel='Konum hatasi (m)',
           title='Bes saniyelik DVL kesintisi')
    ax.grid(alpha=0.3)
    ax.legend()
    fig.tight_layout()
    fig.savefig(out + '.png', dpi=130)
    plt.close(fig)
    print(open(out + '.md').read())


if __name__ == '__main__':
    main()
