#!/usr/bin/env python3
"""Pengganti esp32_servo_bridge.py untuk mode=simulasi (tanpa ESP32/serial
sungguhan) -- subscribe topic yang SAMA, cuma simpan state & balas status,
tanpa kirim apa pun ke hardware. Pola yang sama dengan arm_sim_bridge.py.
"""
import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32, String

HOME_TILT_ANGLE = 90


class FakeCameraServo(Node):
    def __init__(self):
        super().__init__('fake_camera_servo')
        self.tilt_angle = HOME_TILT_ANGLE
        self.pan_speed = 0

        self.create_subscription(Int32, '/camera/ds04/speed', self._on_ds04, 10)
        self.create_subscription(Int32, '/camera/ds3218/angle', self._on_ds3218, 10)
        self.status_pub = self.create_publisher(String, '/camera/servo_status', 10)
        self.create_timer(2.0, self._publish_status)
        self.get_logger().info('fake_camera_servo siap (simulasi, tanpa ESP32 sungguhan)')

    def _on_ds04(self, msg):
        self.pan_speed = max(-100, min(100, int(msg.data)))

    def _on_ds3218(self, msg):
        self.tilt_angle = max(0, min(180, int(msg.data)))

    def _publish_status(self):
        msg = String()
        msg.data = f'OK tilt={self.tilt_angle} pan_speed={self.pan_speed} (simulasi)'
        self.status_pub.publish(msg)


def main():
    rclpy.init()
    node = FakeCameraServo()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
