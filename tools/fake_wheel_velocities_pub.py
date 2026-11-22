#!/usr/bin/env python3
"""Simulasi driver motor: publish mrm1_msgs/WheelVelocities @20Hz, robot
maju pelan terus (2cm/s tiap roda) -- supaya odom_bridge_node (REAL node,
bukan fake) punya data untuk diintegrasi, dan AMCL (update_min_a/d=0.05)
tetap terlampaui threshold-nya."""
import rclpy
from rclpy.node import Node
from mrm1_msgs.msg import WheelVelocities

RATE_HZ = 20.0
WHEEL_SPEED = 0.02  # m/s, maju lurus (kiri=kanan)


class FakeWheelVelocitiesPub(Node):
    def __init__(self):
        super().__init__('fake_wheel_velocities_pub')
        self.pub = self.create_publisher(WheelVelocities, '/wheel_velocities', 20)
        self.timer = self.create_timer(1.0 / RATE_HZ, self.tick)

    def tick(self):
        msg = WheelVelocities()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.left = WHEEL_SPEED
        msg.right = WHEEL_SPEED
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = FakeWheelVelocitiesPub()
    rclpy.spin(node)


if __name__ == '__main__':
    main()
