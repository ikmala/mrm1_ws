#!/usr/bin/env python3
"""
Gabungkan umpan balik lengan MRM1 dari telemetry TCP -> satu JointState lengkap
(jalan di LAPTOP, menggantikan joint_state_publisher nol di remote_visualization).

Firmware OpenRB hanya menerbitkan 5 sendi servo; lift (stepper) hanya berupa
hitungan step dan tilt kamera hanya perintah servo DS3218 (derajat). Node ini
mengubah keduanya menjadi posisi joint URDF supaya robot_state_publisher
membentuk TF kamera -> mast_link (Pers. 3.6) dan arm_ik_node / arm_fk_verifier
membaca posisi lengan sebenarnya.

Subscribes:
  /remote/arm_joint_states     sensor_msgs/JointState  pan..gripper (rad, URDF)
  /remote/lift/steps           std_msgs/Int32          step lift dari limit bawah
  /remote/camera/ds3218/angle  std_msgs/Int32          perintah tilt kamera (deg)
Publishes:
  /remote_joint_states         sensor_msgs/JointState  seluruh joint non-fixed URDF

Lift: lift_joint = lift_min + steps / LIFT_STEPS_PER_M. Firmware me-nol-kan step
saat menyentuh limit switch bawah, jadi nilainya baru benar setelah homing
(arm_ik_node melakukannya otomatis sebelum eksekusi pertama).

Tilt: camera_tilt_joint = tilt_ref_rad + tilt_scale * (servo - tilt_servo_ref_deg)
dalam derajat -> rad. Nilainya dibaca dari mrm1_description/config/
camera_extrinsic.yaml (file yang sama dengan URDF; ditulis
tools/calibrate_camera_floor.py). Tanpa perintah tilt, servo dianggap di
tilt_servo_ref_deg.
"""
import math
import os

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Int32

LIFT_STEPS_PER_M = 184600.0      # firmware arm: 1846 step/cm
ARM_JOINTS = ('pan_joint', 'shoulder_joint', 'elbow_joint', 'wrist_joint', 'gripper_joint')
# Posisi istirahat lengan (dipakai sebelum telemetry pertama tiba).
REST = {'pan_joint': 0.0, 'shoulder_joint': 0.0, 'elbow_joint': 0.0,
        'wrist_joint': 0.0, 'gripper_joint': 0.0}


class RemoteJointStateMerger(Node):
    def __init__(self):
        super().__init__('remote_joint_state_merger')
        default_file = os.path.join(get_package_share_directory('mrm1_description'),
                                    'config', 'camera_extrinsic.yaml')
        self.declare_parameter('lift_min', 0.18)              # DL_MIN arm_links.urdf.xacro
        self.declare_parameter('extrinsic_file', default_file)
        self.declare_parameter('output_topic', '/remote_joint_states')
        self.lift_min = float(self.get_parameter('lift_min').value)
        with open(self.get_parameter('extrinsic_file').value) as handle:
            cam = yaml.safe_load(handle)['camera_extrinsic']
        self.tilt_servo_ref = float(cam['tilt_servo_ref_deg'])
        self.tilt_ref = float(cam['tilt_ref_rad'])
        self.tilt_scale = float(cam['tilt_scale'])
        if not cam.get('calibrated'):
            self.get_logger().warn('camera_extrinsic.yaml belum dikalibrasi: TF kamera masih asumsi.')

        self.arm = dict(REST)
        self.steps = 0
        self.tilt_servo = self.tilt_servo_ref
        self.pub = self.create_publisher(JointState, self.get_parameter('output_topic').value, 10)
        self.create_subscription(JointState, '/remote/arm_joint_states', self._on_arm, 20)
        self.create_subscription(Int32, '/remote/lift/steps', self._on_steps, 20)
        self.create_subscription(Int32, '/remote/camera/ds3218/angle', self._on_tilt, 10)
        self.create_timer(0.05, self._publish)
        self.get_logger().info(
            f'Merger joint aktif: tilt = {self.tilt_ref:.4f} rad + {self.tilt_scale} x (servo - '
            f'{self.tilt_servo_ref:.0f} deg), lift = {self.lift_min} m + step/{LIFT_STEPS_PER_M:.0f}')

    def _on_arm(self, msg):
        for name, position in zip(msg.name, msg.position):
            if name in self.arm:
                self.arm[name] = position

    def _on_steps(self, msg):
        self.steps = msg.data

    def _on_tilt(self, msg):
        self.tilt_servo = float(msg.data)

    def camera_tilt(self):
        return self.tilt_ref + math.radians(self.tilt_scale * (self.tilt_servo - self.tilt_servo_ref))

    def _publish(self):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        joints = dict(self.arm)
        joints['lift_joint'] = self.lift_min + self.steps / LIFT_STEPS_PER_M
        joints['camera_pan_joint'] = 0.0
        joints['camera_tilt_joint'] = self.camera_tilt()
        joints['left_wheel_joint'] = 0.0
        joints['right_wheel_joint'] = 0.0
        msg.name = list(joints)
        msg.position = [float(joints[n]) for n in msg.name]
        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = RemoteJointStateMerger()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
