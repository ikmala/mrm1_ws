#!/usr/bin/env python3
"""
Jembatan visual (BUKAN Gazebo) untuk lengan MRM1: /arm/joint_command -> /joint_states.

Kenapa node ini ada: pasangan aslinya, arm_bridge.py, mengubah /arm/joint_command
jadi command ke /arm_position_controller/commands (ros2_control), yang cuma berguna
kalau ada controller_manager + Gazebo. Untuk simulasi ringan tanpa Gazebo (pola yang
dipakai di seluruh project ini -- lihat tools/ di root workspace), node ini gantinya:
untuk 6 sendi yang di-command sebagai POSISI (sama seperti firmware arm.ino
memperlakukannya), posisi itu langsung dipakai apa adanya. TAPI 2 sendi --
lift_joint & camera_pan_joint -- di /arm/joint_command dikirim MENTAH
(arah/kecepatan, bukan posisi; lihat arm_joy_teleop.py utk alasannya, ini kontrak
yang sama dipakai firmware asli), jadi keduanya diintegrasi jadi posisi DI SINI
(satu-satunya node yang tahu ini simulasi, bukan hardware) memakai timer periodik.

Subscribes:
  /arm/joint_command  sensor_msgs/JointState
    - pan_joint, shoulder_joint, elbow_joint, wrist_joint, gripper_joint, camera_tilt_joint
      -> posisi absolut, dipakai langsung
    - lift_joint       -> arah  (>0.01 naik, <-0.01 turun, sekitar 0 stop)
    - camera_pan_joint -> kecepatan putar -1..1

Publishes:
  /joint_states        sensor_msgs/JointState  (semua 8 sendi lengan+kamera, periodik)

Jalankan bareng joystick (arm_joy_teleop) atau GUI slider (arm_teleop):
  ros2 run mrm1_arm arm_joy_teleop
  ros2 run mrm1_arm arm_teleop
"""
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

POSITION_JOINTS = ['pan_joint', 'shoulder_joint', 'elbow_joint', 'wrist_joint',
                    'gripper_joint', 'camera_tilt_joint']
RATE_JOINTS = ['lift_joint', 'camera_pan_joint']
JOINT_ORDER = POSITION_JOINTS + RATE_JOINTS

LIFT_LIMITS = (0.18, 0.41)              # samakan DL_MIN/DL_MAX arm_links.urdf.xacro
CAMERA_PAN_LIMITS = (-1.5708, 1.5708)    # samakan limit camera_pan_joint di mrm1.urdf.xacro
LIFT_VISUAL_SPEED = 0.08       # m/s, kecepatan animasi lift di RViz
CAM_PAN_VISUAL_SPEED = 1.0     # rad/s, kecepatan animasi kamera pan di RViz


def clip(v, lo, hi):
    return max(lo, min(hi, v))


class ArmSimBridge(Node):
    def __init__(self):
        super().__init__('arm_sim_bridge')
        self.declare_parameter('rate_hz', 30.0)
        rate_hz = self.get_parameter('rate_hz').value

        self.pub = self.create_publisher(JointState, '/joint_states', 10)
        self.sub = self.create_subscription(
            JointState, '/arm/joint_command', self._cb, 10)

        self.pos = {j: 0.0 for j in POSITION_JOINTS}
        self.pos['camera_tilt_joint'] = 0.8727  # cocok default tilt 50 derajat
        self.rate_cmd = {j: 0.0 for j in RATE_JOINTS}
        self.lift_pos = 0.18       # cocok initial_value ros2_control (home/limit-switch)
        self.cam_pan_pos = 0.0

        self.dt = 1.0 / rate_hz
        self.create_timer(self.dt, self._step)
        self.get_logger().info(
            'arm_sim_bridge jalan (bukan Gazebo -- lift/camera_pan diintegrasi dari arah/kecepatan, '
            'sendi lain posisi langsung)')

    def _cb(self, msg: JointState):
        for i, name in enumerate(msg.name):
            if i >= len(msg.position):
                continue
            if name in self.pos:
                self.pos[name] = msg.position[i]
            elif name in self.rate_cmd:
                self.rate_cmd[name] = msg.position[i]

    def _step(self):
        self.lift_pos = clip(
            self.lift_pos + self.rate_cmd['lift_joint'] * LIFT_VISUAL_SPEED * self.dt,
            *LIFT_LIMITS)
        self.cam_pan_pos = clip(
            self.cam_pan_pos + self.rate_cmd['camera_pan_joint'] * CAM_PAN_VISUAL_SPEED * self.dt,
            *CAMERA_PAN_LIMITS)

        out = JointState()
        out.header.stamp = self.get_clock().now().to_msg()
        out.name = JOINT_ORDER
        out.position = [self.pos[j] for j in POSITION_JOINTS] + [self.lift_pos, self.cam_pan_pos]
        self.pub.publish(out)


def main():
    rclpy.init()
    node = ArmSimBridge()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
