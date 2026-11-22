#!/usr/bin/env python3
"""Pantau /scan, /odom, /amcl_pose bersamaan -- cetak age tiap 1s supaya
kelihatan kalau salah satu topik berhenti mengalir (freeze)."""
import sys
import time
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseWithCovarianceStamped

DURATION_S = float(sys.argv[1]) if len(sys.argv) > 1 else 90.0


class FreezeMonitor(Node):
    def __init__(self):
        super().__init__('freeze_monitor')
        self.counts = {'scan': 0, 'odom': 0, 'amcl_pose': 0}
        self.last_stamp = {'scan': None, 'odom': None, 'amcl_pose': None}
        self.create_subscription(LaserScan, '/scan', lambda m: self.cb('scan', m), 10)
        self.create_subscription(Odometry, '/odom', lambda m: self.cb('odom', m), 10)
        self.create_subscription(
            PoseWithCovarianceStamped, '/amcl_pose', lambda m: self.cb('amcl_pose', m), 10)

    def cb(self, key, msg):
        self.counts[key] += 1
        self.last_stamp[key] = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


def main():
    rclpy.init()
    node = FreezeMonitor()
    deadline = time.monotonic() + DURATION_S
    last_report = 0.0
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.2)
        if time.monotonic() - last_report > 1.0:
            last_report = time.monotonic()
            now = time.time()
            parts = []
            for key in ('scan', 'odom', 'amcl_pose'):
                age = (now - node.last_stamp[key]) if node.last_stamp[key] else -1
                parts.append(f'{key}: count={node.counts[key]} age={age:.2f}s')
            print(f'[{now:.1f}] ' + ' | '.join(parts), flush=True)
    print(f'[{time.time():.1f}] DONE {node.counts}', flush=True)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
