#!/usr/bin/env python3
"""
Relay /joint_states dari micro-ROS dan ganti stamp nol dengan waktu host.

Firmware tidak dapat mengukur lift stepper atau posisi servo pan continuous, sehingga
kedua joint tersebut tidak ada dalam /joint_states. Tambahkan posisi visual default agar
robot_state_publisher tetap dapat membentuk seluruh rantai TF untuk RViz.
"""
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState


class JointStateStamper(Node):
    def __init__(self):
        super().__init__('joint_state_stamper')
        self._pub = self.create_publisher(JointState, '/joint_states_stamped', 10)
        self._sub = self.create_subscription(
            JointState, '/joint_states', self._cb, 10)

    def _cb(self, msg: JointState):
        if msg.header.stamp.sec == 0 and msg.header.stamp.nanosec == 0:
            msg.header.stamp = self.get_clock().now().to_msg()

        names = list(msg.name)
        positions = list(msg.position)
        velocities = list(msg.velocity)
        efforts = list(msg.effort)

        # Nilai visual saja: ketiga joint ini tidak memiliki feedback posisi
        # dari firmware arm (/joint_states firmware cuma 5 servo + diagnostik
        # d2-d5/tc, lihat arm.ino). camera_tilt_joint sebelumnya tidak ada di
        # sini sama sekali, sehingga robot_state_publisher gagal membentuk
        # rantai TF base_footprint->camera_color_optical_frame (dua pohon TF
        # terpisah). Default 0.8727 rad (50 deg) sama dengan initial_value di
        # mrm1.urdf.xacro dan default arm_bridge.py/arm_sim_bridge.py --
        # bukan pembacaan servo asli, murni supaya TF lengkap.
        missing_joints = {
            'lift_joint': 0.18,
            'camera_pan_joint': 0.0,
            'camera_tilt_joint': 0.8727,
        }
        for name, position in missing_joints.items():
            if name not in names:
                names.append(name)
                positions.append(position)
                if velocities:
                    velocities.append(0.0)
                if efforts:
                    efforts.append(0.0)

        msg.name = names
        msg.position = positions
        msg.velocity = velocities
        msg.effort = efforts
        self._pub.publish(msg)


def main():
    rclpy.init()
    node = JointStateStamper()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
