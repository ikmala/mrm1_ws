#!/usr/bin/env python3
"""Pengganti motor+driver asli untuk mode=simulasi (tanpa Gazebo, tanpa hardware):
subscribe /cmd_vel (yang dikirim controller_server Nav2), ubah jadi kecepatan
roda kiri/kanan (kinematika kebalikan differential-drive), lalu publish
mrm1_msgs/WheelVelocities -- masuk ke odom_bridge_node ASLI (pola yang sama
dengan mrm1_arm/arm_sim_bridge.py utk lengan).

Tidak ada physics/inersia (respons instan), tapi closed-loop-nya nyata:
kalau controller_server berhenti kirim /cmd_vel, robot berhenti (timeout).
"""
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist

from mrm1_msgs.msg import WheelVelocities

RATE_HZ = 20.0
CMD_VEL_TIMEOUT_S = 0.5


class FakeMotorPlant(Node):
    def __init__(self):
        super().__init__('fake_motor_plant')
        self.declare_parameter('wheel_separation', 0.31)
        self.wheel_separation = self.get_parameter('wheel_separation').value

        self.linear_x = 0.0
        self.angular_z = 0.0
        self.last_cmd_wall = 0.0

        self.create_subscription(Twist, '/cmd_vel', self.cmd_vel_cb, 10)
        self.pub = self.create_publisher(WheelVelocities, '/wheel_velocities', 20)
        self.create_timer(1.0 / RATE_HZ, self.tick)

        self.get_logger().info(
            f'fake_motor_plant siap. wheel_separation={self.wheel_separation} m'
        )

    def cmd_vel_cb(self, msg: Twist):
        self.linear_x = msg.linear.x
        self.angular_z = msg.angular.z
        self.last_cmd_wall = time.monotonic()

    def tick(self):
        if time.monotonic() - self.last_cmd_wall > CMD_VEL_TIMEOUT_S:
            self.linear_x = 0.0
            self.angular_z = 0.0

        left = self.linear_x - self.angular_z * self.wheel_separation / 2.0
        right = self.linear_x + self.angular_z * self.wheel_separation / 2.0

        msg = WheelVelocities()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.left = left
        msg.right = right
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = FakeMotorPlant()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
