#!/usr/bin/env python3
"""
Bridge: /arm/joint_command (sensor_msgs/JointState)
    --> /arm_position_controller/commands (std_msgs/Float64MultiArray)

Keeps the simulation interface identical to the real robot's micro-ROS interface.
Joint order in the controller: [lift, pan, shoulder, elbow, wrist, gripper, camera_pan, camera_tilt]

lift_joint di /arm/joint_command = ARAH (-1/0/+1) seperti firmware OpenRB; posisi
lift diintegrasi di sini dengan LIFT_SPEED dalam batas DL_MIN..DL_MAX, sehingga
loop tertutup lift di arm_ik_node diuji sama seperti di robot asli.

Dipakai cuma kalau ros2_control + controller_manager aktif (Gazebo physics
sim asli). Untuk simulasi ringan tanpa Gazebo, pakai arm_sim_bridge.py.
"""
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

JOINT_ORDER = ['lift_joint', 'pan_joint', 'shoulder_joint', 'elbow_joint',
               'wrist_joint', 'gripper_joint', 'camera_pan_joint', 'camera_tilt_joint']
LIFT_LIMITS = (0.18, 0.41)       # DL_MIN/DL_MAX arm_links.urdf.xacro
LIFT_SPEED = 0.02                # m/s (firmware ~0.011 m/s; dipercepat untuk simulasi)
RATE_HZ = 50.0


class ArmBridge(Node):
    def __init__(self):
        super().__init__('arm_bridge')
        self.pub = self.create_publisher(
            Float64MultiArray, '/arm_position_controller/commands', 10)
        self.sub = self.create_subscription(
            JointState, '/arm/joint_command', self._cb, 10)
        self.current = {j: 0.0 for j in JOINT_ORDER}
        self.current['lift_joint'] = LIFT_LIMITS[0]  # initial_value ros2_control = DL_MIN (limit bawah)
        self.current['camera_tilt_joint'] = 0.8727  # cocok dengan initial_value di mrm1.urdf.xacro (tilt 50°)
        self.lift_dir = 0.0
        self.create_timer(1.0 / RATE_HZ, self._tick)

    def _cb(self, msg: JointState):
        for i, name in enumerate(msg.name):
            if i >= len(msg.position):
                continue
            if name == 'lift_joint':
                value = msg.position[i]
                self.lift_dir = 1.0 if value > 0.01 else -1.0 if value < -0.01 else 0.0
            elif name in self.current:
                self.current[name] = msg.position[i]

    def _tick(self):
        lift = self.current['lift_joint'] + self.lift_dir * LIFT_SPEED / RATE_HZ
        self.current['lift_joint'] = min(max(lift, LIFT_LIMITS[0]), LIFT_LIMITS[1])
        out = Float64MultiArray()
        out.data = [self.current[j] for j in JOINT_ORDER]
        self.pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = ArmBridge()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
