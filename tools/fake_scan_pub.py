#!/usr/bin/env python3
"""Simulasi lidar: publish sensor_msgs/LaserScan @30Hz.
frame_id = 'base_footprint' langsung (bukan 'laser') supaya tes ini tidak
butuh URDF/robot_state_publisher sama sekali -- cukup untuk cek apakah
pipeline AMCL/nav2 jalan normal, bukan untuk akurasi geometri sensor."""
import math
import random

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan

RATE_HZ = 30.0
NUM_POINTS = 360
RANGE_M = 3.0  # jarak ke "dinding" simulasi (ruangan test_room 10x10m, robot di tengah)


class FakeScanPub(Node):
    def __init__(self):
        super().__init__('fake_scan_pub')
        self.pub = self.create_publisher(LaserScan, '/scan', 10)
        self.timer = self.create_timer(1.0 / RATE_HZ, self.tick)

    def tick(self):
        msg = LaserScan()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_footprint'
        msg.angle_min = -math.pi
        msg.angle_max = math.pi
        msg.angle_increment = 2 * math.pi / NUM_POINTS
        msg.time_increment = 0.0
        msg.scan_time = 1.0 / RATE_HZ
        msg.range_min = 0.1
        msg.range_max = 10.0
        msg.ranges = [RANGE_M + random.uniform(-0.02, 0.02) for _ in range(NUM_POINTS)]
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = FakeScanPub()
    rclpy.spin(node)


if __name__ == '__main__':
    main()
