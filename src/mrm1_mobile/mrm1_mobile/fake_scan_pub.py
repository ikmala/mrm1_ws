#!/usr/bin/env python3
"""Simulasi lidar untuk mode=simulasi: publish sensor_msgs/LaserScan.
frame_id = 'laser' (frame asli dari mrm1_description/urdf/mrm1.urdf.xacro) --
TF base_link->laser disediakan oleh robot_state_publisher yang sudah jalan
bareng (mobile.launch.py/bringup/mapping), jadi dipakai yang sebenarnya.

Raycasting ke RUANGAN STATIS (kotak tetap di dunia, default 10x10m -- sama
dengan mrm1_bringup/maps/test_room.yaml) berdasarkan pose laser SEBENARNYA
(lookup TF odom->laser). Versi lama cuma kirim jarak konstan relatif ke
robot (lingkaran yang ikut robot ke mana-mana) -- cukup untuk tes AMCL/Nav2
waktu robot relatif diam di dekat titik awal, TAPI salah total untuk
mapping/SLAM (robot keliling ruangan): dinding yang "ikut robot" bikin
SLAM Toolbox menggambar lingkaran menumpuk, bukan satu ruangan konsisten.

PENTING (ketemu nyata di Jetson/ARM, bukan di laptop x86): versi awal raycast
ini pakai loop Python murni (360 iterasi trig satu-satu per tick, 30Hz) --
di ARM makan ~29% CPU satu core, cukup berat sampai timing publish jadi
tidak stabil dan slam_toolbox mulai "Message Filter dropping message:
...queue is full" terus-menerus (gara-gara TF/scan telat, BUKAN bug
slam_toolbox). Sekarang di-vectorize pakai numpy (hitung semua sudut
sekaligus) + rate diturunkan ke 12Hz (LiDAR murah umumnya segitu, tidak
perlu 30Hz utk SLAM/AMCL) -- jauh lebih ringan di ARM.
"""
import math

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import LaserScan

import tf2_ros

RATE_HZ = 12.0
NUM_POINTS = 360

ANGLE_MIN = -math.pi
ANGLE_MAX = math.pi
ANGLE_INCREMENT = (ANGLE_MAX - ANGLE_MIN) / NUM_POINTS
LOCAL_ANGLES = ANGLE_MIN + np.arange(NUM_POINTS) * ANGLE_INCREMENT


class FakeScanPub(Node):
    def __init__(self):
        super().__init__('fake_scan_pub')
        self.declare_parameter('frame_id', 'laser')
        self.declare_parameter('world_frame', 'odom')
        self.declare_parameter('room_half_x', 5.0)
        self.declare_parameter('room_half_y', 5.0)
        self.frame_id = self.get_parameter('frame_id').value
        self.world_frame = self.get_parameter('world_frame').value
        self.half_x = self.get_parameter('room_half_x').value
        self.half_y = self.get_parameter('room_half_y').value

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.pub = self.create_publisher(LaserScan, '/scan', 10)
        self.timer = self.create_timer(1.0 / RATE_HZ, self.tick)

        self.get_logger().info(
            f'fake_scan_pub (raycasting, vectorized) siap. ruangan '
            f'{2*self.half_x}x{2*self.half_y}m, world_frame={self.world_frame}')

    def tick(self):
        # Pose laser sebenarnya di dunia -- BUKAN jarak konstan relatif robot
        # (lihat docstring modul kenapa ini penting utk mapping).
        try:
            t = self.tf_buffer.lookup_transform(self.world_frame, self.frame_id, Time())
        except Exception:
            return  # TF belum siap (baru start) -- lewati tick ini, coba lagi nanti
        tr = t.transform.translation
        r = t.transform.rotation
        laser_yaw = math.atan2(2.0 * (r.w * r.z + r.x * r.y), 1.0 - 2.0 * (r.y * r.y + r.z * r.z))

        world_angles = laser_yaw + LOCAL_ANGLES
        dx = np.cos(world_angles)
        dy = np.sin(world_angles)
        # Hindari div-by-zero: ganti dx/dy==0 dengan epsilon kecil bertanda sama
        # (hasil t jadi sangat besar, nanti ke-clip oleh range_max di bawah).
        dx_safe = np.where(dx == 0, 1e-9, dx)
        dy_safe = np.where(dy == 0, 1e-9, dy)
        t_x = (np.where(dx > 0, self.half_x, -self.half_x) - tr.x) / dx_safe
        t_y = (np.where(dy > 0, self.half_y, -self.half_y) - tr.y) / dy_safe
        t_x = np.where(t_x > 0, t_x, np.inf)
        t_y = np.where(t_y > 0, t_y, np.inf)
        dist = np.minimum(t_x, t_y)
        dist += np.random.uniform(-0.01, 0.01, size=NUM_POINTS)  # noise sensor kecil

        msg = LaserScan()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        msg.angle_min = ANGLE_MIN
        msg.angle_max = ANGLE_MAX
        msg.angle_increment = ANGLE_INCREMENT
        msg.time_increment = 0.0
        msg.scan_time = 1.0 / RATE_HZ
        msg.range_min = 0.1
        msg.range_max = 10.0
        dist = np.where(dist <= msg.range_max, dist, np.inf)
        msg.ranges = dist.astype(np.float32).tolist()
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = FakeScanPub()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
