#!/usr/bin/env python3
"""Pengganti kamera ZED untuk mode=simulasi (tanpa hardware/ZED SDK sungguhan)
-- publish sensor_msgs/Image sintetis (pola warna bergerak + jam) di topic
NAMA YANG SAMA dengan ZED asli, supaya web_video_server & dashboard tidak
perlu tahu bedanya (sama seperti fake_scan_pub/fake_motor_plant di
mrm1_mobile, pola yang sama dipakai di seluruh project ini).
"""
import time

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image

RATE_HZ = 10.0
WIDTH, HEIGHT = 640, 480


class FakeCameraPub(Node):
    def __init__(self):
        super().__init__('fake_camera_pub')
        self.pub = self.create_publisher(Image, '/zed/zed_node/rgb/color/rect/image', 2)
        self.start = time.monotonic()
        self.create_timer(1.0 / RATE_HZ, self.tick)
        self.get_logger().info(
            'fake_camera_pub siap (simulasi, tanpa ZED SDK sungguhan) -> '
            '/zed/zed_node/rgb/color/rect/image')

    def tick(self):
        t = time.monotonic() - self.start
        # Pola warna bergerak (gradient horizontal bergeser) -- cukup buat
        # membuktikan pipeline MJPEG (web_video_server + dashboard) jalan,
        # bukan untuk uji visual sungguhan (tidak ada kamera asli di sini).
        shift = int((t * 60) % WIDTH)
        row = np.roll(np.linspace(0, 255, WIDTH, dtype=np.uint8), shift)
        frame = np.zeros((HEIGHT, WIDTH, 3), dtype=np.uint8)
        frame[:, :, 0] = row
        frame[:, :, 1] = 255 - row
        frame[:, :, 2] = 128
        # Garis tengah horizontal+vertikal supaya kelihatan "live" (bergerak).
        bar = int(HEIGHT / 2 + 100 * np.sin(t))
        frame[max(0, bar - 3):bar + 3, :, :] = 255

        msg = Image()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'camera_color_optical_frame'
        msg.height = HEIGHT
        msg.width = WIDTH
        msg.encoding = 'rgb8'
        msg.is_bigendian = 0
        msg.step = WIDTH * 3
        msg.data = frame.tobytes()
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = FakeCameraPub()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
