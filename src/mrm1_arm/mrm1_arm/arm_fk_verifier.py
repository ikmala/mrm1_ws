#!/usr/bin/env python3
"""
Node verifikasi Forward Kinematik (Subbab 3.4.3 proposal) -- jalan di LAPTOP.

Menghitung posisi ujung gripper HANYA dari variabel sendi (Pers. 3.27-3.33),
tanpa besaran bantu IK, lalu galat e_pos = ||G_fk - G_base|| (Pers. 3.34)
terhadap target terakhir dari arm_ik_node. Lolos bila e_pos < 5 mm dan
theta2 + theta3 + theta4 = 0 (gripper mendatar).

Subscribes:
  <joint_topic>        sensor_msgs/JointState      default /arm/ik_solution (verifikasi
                                                   model); /joint_states = posisi aktual
  /arm/ik_target_base  geometry_msgs/PointStamped  target dalam {0}

Publishes:
  /arm/fk_position     geometry_msgs/PointStamped  G_fk dalam {0} (mast_link)
  /arm/fk_status       std_msgs/String (JSON)      e_pos, sudut gripper, lolos/tidak

Parameter csv_path (opsional): setiap hasil ditambahkan ke CSV untuk Bab 4.
Parameter pitch_tol_deg: toleransi gripper mendatar (model: ~0; servo asli
beresolusi 0,088 deg dan punya backlash, pakai mis. 1 deg).
Mode posisi aktual: satu baris dicatat setelah lengan BERGERAK lalu DIAM
(perubahan sendi < SETTLE_RAD selama SETTLE_S), lolos ataupun gagal; bila
lengan tidak bergerak sama sekali, dicatat setelah ARRIVE_TIMEOUT_S.
"""
import csv
import json
import math
import os

import rclpy
from geometry_msgs.msg import PointStamped
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String

from mrm1_algorithms.arm_kinematics import (
    MRM1_REAL_PARAMS,
    PROPOSAL_PARAMS,
    forward_kinematics,
    position_error,
    urdf_to_proposal,
)

E_POS_MAX = 0.005          # ambang desain 5 mm (Subbab 3.3.11)
SETTLE_S = 1.0             # lengan dianggap tiba bila diam selama ini
SETTLE_RAD = 0.003         # rad / m perubahan maksimum saat diam
ARRIVE_TIMEOUT_S = 60.0    # homing + lift penuh < 50 s
NEEDED = ('lift_joint', 'pan_joint', 'shoulder_joint', 'elbow_joint', 'wrist_joint')
CSV_HEADER = ['stamp', 'x_t', 'y_t', 'z_t', 'x_fk', 'y_fk', 'z_fk', 'e_pos_mm',
              'dL', 'theta1_deg', 'theta2_deg', 'theta3_deg', 'theta4_deg', 'pitch_deg', 'lolos']


class ArmFkVerifier(Node):
    def __init__(self):
        super().__init__('arm_fk_verifier')
        self.declare_parameter('base_frame', 'mast_link')
        self.declare_parameter('params_set', 'real')
        self.declare_parameter('joint_topic', '/arm/ik_solution')
        self.declare_parameter('csv_path', '')
        self.declare_parameter('pitch_tol_deg', 0.0573)     # 1e-3 rad
        # Mode aktual: '/arm/ik_target_executed' = arm_ik_node selesai (termasuk koreksi
        # servo), jadi cukup tunggu lengan diam tanpa syarat "sudah bergerak".
        self.declare_parameter('target_topic', '/arm/ik_target_base')
        self.base_frame = self.get_parameter('base_frame').value
        self.params = (PROPOSAL_PARAMS if self.get_parameter('params_set').value == 'proposal'
                       else MRM1_REAL_PARAMS)
        self.csv_path = os.path.expanduser(self.get_parameter('csv_path').value)
        self.target = None
        self.pending = False      # target baru yang belum dicatat
        self.joints = {}
        self.from_solution = self.get_parameter('joint_topic').value == '/arm/ik_solution'
        self.pitch_tol = math.radians(float(self.get_parameter('pitch_tol_deg').value))
        self.last_config = None
        self.still_since = None
        self.moved = False
        self.target_time = 0.0

        self.pub_fk = self.create_publisher(PointStamped, '/arm/fk_position', 10)
        self.pub_status = self.create_publisher(String, '/arm/fk_status', 10)
        self.target_topic = self.get_parameter('target_topic').value
        self.create_subscription(PointStamped, self.target_topic, self._on_target, 10)
        self.create_subscription(JointState, self.get_parameter('joint_topic').value,
                                 self._on_joints, 10)
        self.get_logger().info(f'FK verifier mendengar {self.get_parameter("joint_topic").value}')

    def _on_target(self, msg):
        self.target = (msg.point.x, msg.point.y, msg.point.z)
        self.pending = True
        self.moved = False
        self.target_time = self.get_clock().now().nanoseconds * 1e-9

    def _on_joints(self, msg):
        for name, pos in zip(msg.name, msg.position):
            self.joints[name] = pos
        if not all(n in self.joints for n in NEEDED):
            return
        d_l, t1, t2, t3, t4 = urdf_to_proposal(self.joints, self.params)
        config = (d_l, t1, t2, t3, t4)
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.last_config is None or max(abs(a - b) for a, b in zip(config, self.last_config)) > SETTLE_RAD:
            self.still_since = now
            self.moved = self.moved or (self.pending and self.last_config is not None)
        self.last_config = config
        fk = forward_kinematics(d_l, t1, t2, t3, t4, self.params)

        out = PointStamped()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = self.base_frame
        out.point.x, out.point.y, out.point.z = fk.position
        self.pub_fk.publish(out)

        status = {'fk': fk.position, 'pitch_deg': math.degrees(fk.gripper_pitch),
                  'dL': d_l, 'theta_deg': [math.degrees(v) for v in (t1, t2, t3, t4)]}
        if self.target is not None:
            e_pos = position_error(fk.position, self.target)
            passed = e_pos < E_POS_MAX and abs(fk.gripper_pitch) < self.pitch_tol
            status.update({'target': self.target, 'e_pos_mm': e_pos * 1000.0, 'lolos': passed})
            # Catat sekali per target. Mode posisi aktual: tunggu lengan diam
            # (sudah tiba atau berhenti), bukan saat masih bergerak.
            moved = self.moved or self.target_topic == '/arm/ik_target_executed'
            arrived = ((moved and now - self.still_since >= SETTLE_S)
                       or now - self.target_time >= ARRIVE_TIMEOUT_S)
            if self.pending and (self.from_solution or arrived):
                self.pending = False
                self._log(status)
        self.pub_status.publish(String(data=json.dumps(status)))

    def _log(self, s):
        verdict = 'LOLOS' if s['lolos'] else 'GAGAL'
        self.get_logger().info(
            f'FK {verdict}: G_fk=({s["fk"][0]:.4f}, {s["fk"][1]:.4f}, {s["fk"][2]:.4f}) '
            f'e_pos={s["e_pos_mm"]:.4f} mm, sudut gripper={s["pitch_deg"]:.3f} deg')
        if not self.csv_path:
            return
        new_file = not os.path.exists(self.csv_path)
        with open(self.csv_path, 'a', newline='') as handle:
            writer = csv.writer(handle)
            if new_file:
                writer.writerow(CSV_HEADER)
            writer.writerow([self.get_clock().now().nanoseconds * 1e-9, *s['target'], *s['fk'],
                             s['e_pos_mm'], s['dL'], *s['theta_deg'], s['pitch_deg'], s['lolos']])


def main(args=None):
    rclpy.init(args=args)
    node = ArmFkVerifier()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
