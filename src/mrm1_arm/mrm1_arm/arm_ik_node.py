#!/usr/bin/env python3
"""
Node Inverse Kinematik lengan MRM1 (Subbab 3.4.2 proposal) -- jalan di LAPTOP atau
JETSON (edge role, lihat MRM1_DEPLOYMENT_ROLE/ROS_DOMAIN_ID di bawah).

Alur (Subbab 3.3.10): titik target -> transformasi ke kerangka {0} (= mast_link,
pangkal lift) via tf2 (Pers. 3.6) -> cek jangkauan (3.7-3.11) -> IK geometris
(3.12-3.26) -> pilih kandidat dengan perubahan terkecil -> kirim JointState.
Seluruh matematika ada di mrm1_algorithms.arm_kinematics (tanpa ROS, ter-unit-test).

Subscribes (role-aware default, lihat soil_target.py untuk pola yang sama):
  /arm/ik_target       geometry_msgs/PointStamped  titik target (frame apa pun di TF)
  <joint_states_topic> sensor_msgs/JointState      posisi lengan saat ini (opsional)
                       default /joint_states (sim); LAPTOP (robot asli): /remote_joint_states;
                       EDGE (Jetson): /joint_states_stamped (joint_state_stamper, selalu
                       jalan bersama mrm1-arm-driver.service mode=real -- lift/camera/roda
                       TIDAK ada di /joint_states firmware mentah, lihat joint_state_stamper.py)
  <lift_steps_topic>   std_msgs/Int32              feedback lift firmware (opsional)
                       default /lift/steps; LAPTOP: /remote/lift/steps; EDGE: /lift/steps (lokal)
  <odom_topic>         nav_msgs/Odometry           odometri platform (reposisi)
                       LAPTOP: /remote/odom; EDGE: /odom (lokal, mega_mdds10_bridge)
Services:
  /arm/home_lift       std_srvs/Trigger            turunkan lift ke limit switch bawah

Reposisi platform (Subbab 3.3.5, parameter reposition=true, hanya execute=gateway):
bila p di luar [p_min, p_max] (Pers. 3.8), target disimpan di frame odom,
platform berputar menghadap phi_target (3.9) lalu maju/mundur |dp| (3.10-3.11)
lewat POST /api/cmd_vel (kanal teleop dashboard, wajib "Aktifkan kontrol"),
kemudian target diambil kembali dari pohon TF yang diperbarui odometri dan IK
diulang (maks. max_reposition kali). Base/Nav2 tidak diubah sama sekali.

Publishes:
  /arm/ik_solution     sensor_msgs/JointState      solusi (nama joint URDF)
  /arm/ik_target_base  geometry_msgs/PointStamped  target dalam {0}, untuk arm_fk_verifier
  /arm/ik_status       std_msgs/String (JSON)      semua besaran antara (p, dL, r, s, d, beta, theta)
  /arm/ik_target_executed geometry_msgs/PointStamped target setelah eksekusi + koreksi selesai
                       (pemicu arm_fk_verifier mode posisi aktual)

Koreksi servo (correct_servos=true): Dynamixel mode posisi hanya ber-gain P,
sehingga lengan melorot beberapa derajat akibat gravitasi. Setelah lengan diam,
perintah tiap sendi ditambah (target - terukur) dan dikirim ulang, maks.
max_corrections kali atau sampai semua galat < SERVO_TOLERANCE.

Parameter execute (default 'none' = hanya hitung, lengan TIDAK bergerak):
  'none'    -> hanya publish solusi
  'sim'     -> publish /arm/joint_command lokal (arm_sim_bridge / RViz)
  'gateway' -> POST ke http://127.0.0.1:9091/api/arm (kanal TCP ke Jetson);
               tetap tunduk pada tombol ARM di dashboard & batas joint gateway.
Lift di firmware hanya menerima ARAH (-1/0/+1), jadi posisi lift dicapai dengan
loop tertutup di sini memakai feedback lift_joint (/joint_states) atau /lift/steps.
Tanpa feedback lift, lift tidak digerakkan dan node menolak eksekusi.
Hitungan step firmware baru bermakna setelah lift menyentuh limit bawah (step
di-nol-kan di sana), jadi bila feedback berasal dari step, eksekusi pertama
didahului homing otomatis.

Contoh:
  ros2 run mrm1_arm arm_ik_node --ros-args -p execute:=sim
  ros2 launch mrm1_arm arm_ik_real.launch.py          # robot asli via gateway
  ros2 topic pub --once /arm/ik_target geometry_msgs/msg/PointStamped \
    "{header: {frame_id: mast_link}, point: {x: 0.45, y: 0.0, z: 0.30}}"
"""
import dataclasses
import json
import math
import os
import time
import urllib.request

# Default = domain laptop lama (7 + Cyclone loopback). Dikunci SEBELUM rclpy dimuat
# supaya node ini tidak "tuli" bila terminal lupa export; nilainya bisa diganti lewat
# MRM1_ROS_DOMAIN_ID/MRM1_RMW_IMPLEMENTATION/MRM1_CYCLONEDDS_URI (mis. unit systemd
# Jetson, domain 0) tanpa mengubah perilaku laptop yang sudah teruji -- pola yang
# sama dipakai soil_target.py/arm_plant_mission.py/camera_target.py.
os.environ['ROS_DOMAIN_ID'] = os.environ.get('MRM1_ROS_DOMAIN_ID', '7')
os.environ['RMW_IMPLEMENTATION'] = os.environ.get('MRM1_RMW_IMPLEMENTATION', 'rmw_cyclonedds_cpp')
os.environ['CYCLONEDDS_URI'] = os.environ.get(
    'MRM1_CYCLONEDDS_URI', 'file:///home/ais/mrm1_ws/config/cyclonedds_laptop.xml')

import rclpy
from geometry_msgs.msg import PointStamped
from nav_msgs.msg import Odometry
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import JointState
from std_msgs.msg import Int32, String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener
import tf2_geometry_msgs  # noqa: F401  (registrasi do_transform_point)

from mrm1_algorithms.arm_kinematics import (
    forward_kinematics,
    MRM1_REAL_PARAMS,
    PROPOSAL_PARAMS,
    pitch_compensated_target,
    proposal_to_urdf,
    solve_ik,
    urdf_to_proposal,
    workspace_limits,
)

ARM_JOINTS = ['pan_joint', 'shoulder_joint', 'elbow_joint', 'wrist_joint']
LIFT_STEPS_PER_M = 184600.0      # arm.ino: 1846 step/cm
LIFT_STEPS_MAX = 35907           # firmware software limit; must match arm.ino
LIFT_NEG_TOL_STEPS = 500         # selisih hitungan di bawah 0 (<= ~7 mm, selip counter di limit bawah) dianggap 0
LIFT_TOLERANCE = 0.003           # m; stepper ~1.5 cm/s -> overshoot < 1 mm @20 Hz
LIFT_TIMEOUT_S = 30.0            # > LIFT_MAX_RUN_MS firmware (25 s)
LIFT_RESEND_S = 0.25             # keepalive arah lift (sama dengan jog dashboard)
HOME_SETTLE_S = 1.0              # step diam selama ini = lift berhenti
SERVO_TOLERANCE = math.radians(0.5)
SERVO_SETTLE_S = 1.0             # sendi diam selama ini = servo berhenti
SERVO_STILL_RAD = 0.003
MAX_CORRECTION = 0.15            # rad, koreksi kumulatif maksimum per sendi
# Batas joint URDF/firmware (sama dengan arm_tcp_client di Jetson).
URDF_LIMITS = {'pan_joint': (-0.49, 0.53), 'shoulder_joint': (-1.79, -0.0524),  # lihat arm_kinematics
               'elbow_joint': (-0.08, 3.30), 'wrist_joint': (-1.87, 1.87)}
BASE_RATE_S = 0.1                # keepalive cmd_vel (watchdog teleop Jetson 0.5 s)
YAW_TOLERANCE = math.radians(2.0)
DIST_TOLERANCE = 0.01            # m
BASE_STALL_S = 3.0               # odometri tak berubah selama ini = macet -> batal
ODOM_GRACE_S = 8.0   # toleransi odometri putus sesaat saat reposisi
BASE_TIMEOUT_S = 30.0


class ArmIkNode(Node):
    def __init__(self):
        super().__init__('arm_ik_node')
        # EDGE (Jetson, co-located dengan arm.launch.py mode=real): feedback lokal
        # langsung -- joint_state_stamper SELALU jalan bersama mrm1-arm-driver.service
        # (condition=is_real, tidak bergantung with_rsp, lihat arm.launch.py), jadi
        # /joint_states_stamped sudah tersedia tanpa service tambahan. LAPTOP (robot
        # asli): tetap /remote_joint_states via TCP telemetry -- TIDAK diubah di sini,
        # arm_ik_real.launch.py sudah meng-override parameter ini secara eksplisit.
        edge_role = os.environ.get('MRM1_DEPLOYMENT_ROLE') == 'edge' or os.environ.get('ROS_DOMAIN_ID') == '0'
        self.declare_parameter('base_frame', 'mast_link')
        self.declare_parameter('params_set', 'real')        # 'real' | 'proposal'
        self.declare_parameter('execute', 'none')           # 'none' | 'sim' | 'gateway'
        self.declare_parameter('gateway_url', 'http://127.0.0.1:9091/api/arm')
        self.declare_parameter('joint_states_topic', '/joint_states_stamped' if edge_role else '/joint_states')
        self.declare_parameter('lift_steps_topic', '/lift/steps')
        self.declare_parameter('reposition', False)
        self.declare_parameter('odom_topic', '/odom' if edge_role else '/remote/odom')
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('cmd_vel_url', 'http://127.0.0.1:9091/api/cmd_vel')
        self.declare_parameter('reposition_linear', 0.15)    # m/s
        self.declare_parameter('reposition_angular', 0.6)    # rad/s
        self.declare_parameter('max_reposition', 3)
        # Jangkauan KERJA (0 = pakai p_max/p_ref proposal). Robot asli: shoulder 2xXL430
        # overload menahan p = 0.35 m ~16 s (uji 2026-10-21) -> kerja di p <= 0.30, acuan 0.25.
        self.declare_parameter('p_max_work', 0.0)
        self.declare_parameter('p_min_work', 0.0)
        self.declare_parameter('p_ref_work', 0.0)
        self.declare_parameter('correct_servos', True)
        # Sendi yang dikoreksi. Firmware terpasang = gain P (master-follower dikembalikan),
        # jadi shoulder IKUT dikoreksi. Kalau firmware master-follower dipasang lagi:
        # keluarkan shoulder (gain I master). Catatan lama: firmware 2026-10-27 shoulder
        # master-follower dengan gain I di master -> galat tunak dihapus firmware; koreksi
        # dari sini akan bertumpuk dengan integrator (overshoot). Elbow (gain P) tetap.
        self.declare_parameter('correct_joints',
                               ['pan_joint', 'shoulder_joint', 'elbow_joint', 'wrist_joint'])
        # >0: setelah target ditahan sekian detik, lengan kembali ke pose istirahat
        # (semua sendi 0: lengan atas tegak, siku terlipat) supaya shoulder tidak
        # menahan beban lama. 0 = tetap di target.
        self.declare_parameter('hold_s', 0.0)
        self.declare_parameter('auto_home_after_execution', True)
        # Pose istirahat (URDF, rad: pan, shoulder, elbow, wrist): siku terlipat, gripper
        # mendatar (wrist = shoulder + elbow - pi/2 - 0.093 kompensasi droop). Dengan siku
        # terlipat, wrist+gripper menggantung DI BAWAH sumbu shoulder (bandul): condong ke
        # belakang justru menaikkan beban (+9.5 deg: 30 %, -2.5 deg: ~12 %, ukur 2026-10-21).
        # Home +11,74 deg: dipilih user (tuning manual 2026-10-27).
        # 2026-11-17: wrist -1.4589 -> -1.5518 (-5.3 deg): pose nyata dongak ~3 deg (sebelumnya menunduk ~2,3 deg karena shoulder melorot
        # dan wrist tertahan gravitasi). Ukur ulang dengan menghitung pitch = shoulder + elbow - wrist - pi/2 dari umpan balik sendi.
        self.declare_parameter('rest_pose', [0.0, 0.2049, 0.0, -1.5518])
        self.rest_timer = None
        self.declare_parameter('max_corrections', 3)
        # Penancapan: alat didongakkan tip_pitch_up_deg (pitch nyata yang diinginkan, sensor tegak lurus terhadap gripper) dan
        # pitch_droop_comp_deg menambah perintah wrist untuk melawan menunduk akibat galat servo (terukur 9 Nov 2026: jumlah
        # sudut nyata rata-rata -3,9 deg pada langkah penancapan). Titik ujung sensor tetap dikoreksi secara geometri.
        self.declare_parameter('tip_pitch_up_deg', 3.0)
        self.declare_parameter('pitch_droop_comp_deg', 3.9)
        self.declare_parameter('sensor_length_m', 0.05)    # = soil_target.sensor_length
        # Galat tunak servo (gravitasi, firmware gain-P) yang masih diterima sebagai 'sampai' (derajat).
        self.declare_parameter('accept_error_deg', 5.0)
        self.reposition = bool(self.get_parameter('reposition').value)
        self.odom_frame = self.get_parameter('odom_frame').value
        self.base_frame = self.get_parameter('base_frame').value
        self.params = (PROPOSAL_PARAMS if self.get_parameter('params_set').value == 'proposal'
                       else MRM1_REAL_PARAMS)
        self.execute = self.get_parameter('execute').value
        self.gateway_url = self.get_parameter('gateway_url').value

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.joints = {}
        self.joint_feedback_time = 0.0
        self.lift_from_steps = None
        self.lift_goal = None            # (target_m, deadline, arm_names, arm_positions)
        self.lift_steps = None
        self.lift_homed = False
        self.lift_steps_time = 0.0
        self.homing = None               # dict status homing selama berjalan
        self.lift_sent = (None, 0.0)     # (arah terakhir, waktu kirim)
        self.odom = None                 # (x, y, yaw, waktu terima)
        self.base_goal = None            # state machine reposisi
        self.servo_goal = None           # koreksi galat servo setelah eksekusi
        self.return_home = None          # state urutan rest arm lalu lift home
        self.last_target = None          # PointStamped target di {0} yang sedang dieksekusi
        self.lift_feedback_invalid = False
        self.return_home_changed = self._now()
        self.return_home_start = self._now()

        self.pub_solution = self.create_publisher(JointState, '/arm/ik_solution', 10)
        self.pub_target = self.create_publisher(PointStamped, '/arm/ik_target_base', 10)
        self.pub_status = self.create_publisher(String, '/arm/ik_status', 10)
        self.pub_cmd = self.create_publisher(JointState, '/arm/joint_command', 10)
        self.pub_executed = self.create_publisher(PointStamped, '/arm/ik_target_executed', 10)
        # Hasil terstruktur tiap eksekusi (galat sendi, galat posisi FK) untuk perekaman hasil misi.
        self.pub_result = self.create_publisher(String, '/arm/ik_result', 10)
        self.last_ik = None
        self.create_subscription(PointStamped, '/arm/ik_target', self._on_target, 10)
        self.create_subscription(JointState, self.get_parameter('joint_states_topic').value,
                                 self._on_joint_states, 10)
        self.create_subscription(Int32, self.get_parameter('lift_steps_topic').value,
                                 self._on_lift_steps, 10)
        self.create_service(Trigger, '/arm/cancel_execution', self._on_cancel_execution)
        self.create_service(Trigger, '/arm/home_lift', self._on_home_request)
        # Urutan gerak dari node lain (mis. soil_target): kembali ke pose istirahat atas perintah.
        self.create_service(Trigger, '/arm/go_rest', self._on_go_rest)
        self.create_subscription(Odometry, self.get_parameter('odom_topic').value, self._on_odom, 20)
        self.create_timer(BASE_RATE_S, self._base_loop)
        self.create_timer(0.05, self._lift_loop)

        lim = workspace_limits(self.params)
        self.get_logger().info(
            f'IK siap ({self.get_parameter("params_set").value}, execute={self.execute}): '
            f'p in [{lim.p_min:.3f}, {lim.p_max:.3f}] m, d in [{lim.d_min:.3f}, {lim.d_max:.3f}] m, '
            f'frame {{0}}={self.base_frame}, reposisi platform={"ON" if self.reposition else "OFF"}, '
            f'jangkauan kerja {self.get_parameter("p_min_work").value or lim.p_min:.2f} <= p <= '
            f'{self.get_parameter("p_max_work").value or lim.p_max:.2f} m '
            f'(acuan {self.get_parameter("p_ref_work").value or lim.p_ref:.2f} m)')

    def _on_cancel_execution(self, req, res):
        self.base_goal = self.lift_goal = self.servo_goal = self.homing = self.return_home = None
        self._status({'ok': False, 'reason': 'eksekusi dibatalkan operator', 'phase': 'cancelled'})
        if self.rest_timer:
            self.rest_timer.cancel()
            self.rest_timer = None
        self._cmd_vel(0., 0.)
        self._lift_dir(0, force=True)
        # Hold measured joint positions while maintaining torque.
        names = [name for name in ARM_JOINTS if name in self.joints]
        if names:
            self._send(names, [self.joints[name] for name in names])
        res.success, res.message = True, 'Eksekusi IK dibatalkan; posisi sendi ditahan.'
        return res

    # ---------------- feedback ----------------
    def _on_joint_states(self, msg):
        self.joint_feedback_time = self._now()
        for name, pos in zip(msg.name, msg.position):
            self.joints[name] = pos

    def _on_lift_steps(self, msg):
        # Step dari firmware hanya tepercaya setelah homing dan harus berada di rentang firmware.
        if -LIFT_NEG_TOL_STEPS <= msg.data < 0:
            if not getattr(self, '_warned_lift_neg', False):
                self._warned_lift_neg = True
                self.get_logger().warn(f'Feedback lift {msg.data} sedikit di bawah 0 (selip counter limit bawah); dianggap 0.')
            msg = Int32(data=0)
        if msg.data < 0 or msg.data > LIFT_STEPS_MAX:
            self.lift_feedback_invalid = True
            self.lift_homed = False
            self._lift_dir(0, force=True)
            self.lift_goal = self.homing = self.return_home = self.servo_goal = None
            self._status({'ok': False, 'reason': f'feedback lift di luar batas: {msg.data}'})
            self.get_logger().error(
                f'Feedback lift di luar batas: {msg.data} (0..{LIFT_STEPS_MAX}); urutan dibatalkan.')
            return
        # Feedback sempat putus (OpenRB reset / re-flash / kabel): hitungan step firmware
        # mulai lagi dari 0 di ketinggian sembarang -> wajib homing ulang.
        if self.lift_homed and self._now() - self.lift_steps_time > 2.0:
            self.lift_homed = False
            self.get_logger().warn('Feedback lift sempat terputus: homing ulang sebelum eksekusi berikutnya.')
        self.lift_feedback_invalid = False
        self.lift_steps_time = self._now()
        if msg.data != self.lift_steps and self.homing is not None:
            self.homing['changed'] = self._now()
        if msg.data != self.lift_steps and self.return_home == 'lift':
            self.return_home_changed = self._now()
        self.lift_steps = msg.data
        self.lift_from_steps = self.params.h0 + msg.data / LIFT_STEPS_PER_M

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _current_lift(self):
        if self.lift_from_steps is not None:
            return self.lift_from_steps
        return self.joints.get('lift_joint')

    def _current_config(self):
        needed = ['lift_joint'] + ARM_JOINTS
        joints = dict(self.joints)
        lift = self._current_lift()
        if lift is not None:
            joints['lift_joint'] = lift
        if not all(n in joints for n in needed):
            return None
        return urdf_to_proposal(joints, self.params)

    # ---------------- IK ----------------
    def _on_target(self, msg):
        if (self.base_goal is not None or self.lift_goal is not None or self.servo_goal is not None
                or self.homing is not None or self.return_home is not None or self.rest_timer is not None):
            self._status({'ok': False, 'reason': 'target baru ditolak: eksekusi sebelumnya belum selesai'})
            return
        if msg.header.frame_id and msg.header.frame_id != self.base_frame:
            try:
                msg = self.tf_buffer.transform(msg, self.base_frame, timeout=Duration(seconds=0.5))
            except TransformException as exc:
                self._status({'ok': False, 'reason': f'TF {msg.header.frame_id}->{self.base_frame}: {exc}'})
                return
        self._handle_target(msg, attempt=0)

    def _handle_target(self, msg, attempt):
        """msg: PointStamped di base_frame. attempt = jumlah reposisi yang sudah dilakukan."""
        target = (msg.point.x, msg.point.y, msg.point.z)
        base_msg = PointStamped()
        base_msg.header.stamp = self.get_clock().now().to_msg()
        base_msg.header.frame_id = self.base_frame
        base_msg.point = msg.point
        self.pub_target.publish(base_msg)

        p_max_work = float(self.get_parameter('p_max_work').value) or None
        p_ref_work = float(self.get_parameter('p_ref_work').value) or None
        p_min_work = float(self.get_parameter('p_min_work').value) or None
        up = math.radians(float(self.get_parameter('tip_pitch_up_deg').value))
        droop = math.radians(float(self.get_parameter('pitch_droop_comp_deg').value))
        ik_target = pitch_compensated_target(target, self.params, up, float(self.get_parameter('sensor_length_m').value)) if up else target
        result = solve_ik(ik_target, self.params, current=self._current_config(),
                          p_max_work=p_max_work, p_ref=p_ref_work, p_min_work=p_min_work)
        deg = math.degrees
        status = {
            'ok': result.ok, 'reason': result.reason, 'target': target,
            'p': result.reach.p, 'reachable': result.reach.reachable,
            'phi_target_deg': deg(result.reach.phi_target), 'delta_p': result.reach.delta_p,
        }
        if result.d is not None:
            status.update({'z_s': result.z_s, 'r': result.r, 's': result.s, 'd': result.d})
        if result.beta1 is not None:
            status.update({'beta1_deg': deg(result.beta1), 'beta2_deg': deg(result.beta2),
                           'beta3_deg': deg(result.beta3)})
        status['candidates'] = [
            {'config': c.config, 'dL': c.d_l, 'theta_deg': [deg(c.theta1), deg(c.theta2),
             deg(c.theta3), deg(c.theta4)], 'violations': c.violations}
            for c in result.candidates]
        if not result.ok:
            self._status(status)
            if not result.reach.reachable:
                self._maybe_reposition(base_msg, result.reach, attempt)
            return

        best = result.best
        if up or droop:
            theta4 = best.theta4 + up + droop
            low, high = self.params.theta4_lim
            if low <= theta4 <= high:
                best = dataclasses.replace(best, theta4=theta4)
            else:
                self.get_logger().warn('Koreksi dongak melampaui batas wrist; dipakai tanpa koreksi.')
        joints = proposal_to_urdf(best, self.params)
        status['tip_pitch_up_deg'] = math.degrees(up)
        status['ik_target'] = ik_target
        status['config'] = best.config
        status['theta_deg'] = [deg(best.theta1), deg(best.theta2), deg(best.theta3), deg(best.theta4)]
        status['joints'] = joints
        solution = JointState()
        solution.header.stamp = base_msg.header.stamp
        solution.name = list(joints)
        solution.position = [joints[n] for n in solution.name]
        self.pub_solution.publish(solution)
        self._status(status)
        self.last_target = base_msg
        self.last_ik = {'theta_deg': status['theta_deg'], 'd_l': best.d_l, 'p': result.reach.p, 'config': best.config}
        self._execute(joints)

    def _status(self, data):
        self.pub_status.publish(String(data=json.dumps(data)))
        if data.get('ok') and 'theta_deg' in data:
            theta = data['theta_deg']
            self.get_logger().info(
                f'IK ok ({data["config"]}): p={data["p"]:.3f} d={data["d"]:.3f} '
                f'dL={data["joints"]["lift_joint"] - self.params.h0:.3f} '
                f'theta=({theta[0]:.1f}, {theta[1]:.1f}, {theta[2]:.1f}, {theta[3]:.1f}) deg')
        elif data.get('ok'):
            self.get_logger().info(data.get('reason', 'Operasi selesai.'))
        else:
            self.get_logger().warn(f'IK gagal: {data["reason"]}')

    # ---------------- eksekusi ----------------
    def _send(self, names, positions):
        if self.execute == 'sim':
            msg = JointState()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.name, msg.position = list(names), [float(v) for v in positions]
            self.pub_cmd.publish(msg)
            return True
        if self.execute == 'gateway':
            body = json.dumps({'name': list(names), 'position': [float(v) for v in positions]}).encode()
            request = urllib.request.Request(self.gateway_url, data=body,
                                             headers={'Content-Type': 'application/json'})
            try:
                with urllib.request.urlopen(request, timeout=2) as response:
                    return json.loads(response.read().decode()).get('success', False)
            except Exception as exc:  # HTTP 403 = belum ARM / di luar batas
                self.get_logger().error(f'Gateway menolak perintah arm: {exc}')
                return False
        return False

    def _execute(self, joints):
        if self.execute not in ('sim', 'gateway'):
            return
        if (self.base_goal is not None or self.lift_goal is not None or self.servo_goal is not None
                or self.homing is not None or self.return_home is not None):
            self._status({'ok': False, 'reason': 'eksekusi ditolak: gerakan sebelumnya belum selesai'})
            return
        arm_positions = [joints[n] for n in ARM_JOINTS]
        if self.lift_feedback_invalid:
            self._status({'ok': False, 'reason': 'feedback /lift/steps sebelumnya di luar batas; eksekusi ditolak'})
            return
        if self._current_lift() is None or self.lift_steps is None:
            self._status({'ok': False, 'reason': 'feedback /lift/steps tidak tersedia; eksekusi dibatalkan'})
            self.get_logger().error('Tidak ada feedback /lift/steps; eksekusi dibatalkan.')
            return
        if self._now() - self.lift_steps_time > 1.0 or self.lift_feedback_invalid:
            self._status({'ok': False, 'reason': 'feedback /lift/steps tidak valid atau kedaluwarsa'})
            self.get_logger().error('Feedback /lift/steps tidak valid/kedaluwarsa; eksekusi dibatalkan.')
            return
        # Lift dulu (loop tertutup), baru sendi servo setelah tinggi bahu tercapai.
        # Batas waktu (deadline None) baru dihitung saat lift mulai menuju target,
        # SETELAH homing -- homing sendiri bisa makan ~20 s.
        max_lift = self.params.h0 + LIFT_STEPS_MAX / LIFT_STEPS_PER_M
        if joints['lift_joint'] > max_lift:
            self._status({'ok': False, 'reason': f'target lift melampaui batas {LIFT_STEPS_MAX} step',
                          'lift_target_m': joints['lift_joint'], 'lift_max_m': max_lift})
            return
        self.lift_goal = (joints['lift_joint'], None, ARM_JOINTS, arm_positions)
        if not self.lift_homed and self.homing is None:
            self.get_logger().info('Lift belum di-home: turun ke limit bawah dulu.')
            self._start_homing()

    # ---------------- reposisi platform (3.3.5) ----------------
    def _on_odom(self, msg):
        q = msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.odom = (msg.pose.pose.position.x, msg.pose.pose.position.y, yaw, self._now())

    def _maybe_reposition(self, base_msg, reach, attempt):
        if not self.reposition or self.execute != 'gateway':
            return
        if attempt >= int(self.get_parameter('max_reposition').value):
            self.get_logger().error(f'Target tetap di luar jangkauan setelah {attempt} reposisi.')
            return
        if (self.base_goal is not None or self.lift_goal is not None or self.homing is not None
                or self.servo_goal is not None or self.return_home is not None):
            self.get_logger().warn('Masih ada gerakan berjalan; reposisi diabaikan.')
            return
        if self.odom is None or self._now() - self.odom[3] > 1.0:
            self.get_logger().error('Tidak ada odometri platform; reposisi dibatalkan.')
            return
        try:
            # Simpan target di odom: setelah platform bergerak, koordinatnya di {0}
            # diperbarui lewat pohon TF (odometri), bukan transformasi kamera ulang.
            latest = PointStamped()
            latest.header.frame_id, latest.point = self.base_frame, base_msg.point   # stamp 0 = TF terbaru
            target_odom = self.tf_buffer.transform(latest, self.odom_frame,
                                                   timeout=Duration(seconds=0.5))
            target_odom.header.stamp = Time().to_msg()
        except TransformException as exc:
            self.get_logger().error(f'TF {self.base_frame}->{self.odom_frame}: {exc}')
            return
        x0, y0, yaw0, _ = self.odom
        self.base_goal = {
            'phase': 'rotate', 'yaw': yaw0 + reach.phi_target, 'dist': reach.delta_p,
            'start_xy': None, 'target': target_odom, 'attempt': attempt + 1,
            'start': self._now(), 'progress': self._now(), 'last_pose': (x0, y0, yaw0),
        }
        arah = 'maju' if reach.delta_p > 0 else 'mundur'
        self.get_logger().info(
            f'Reposisi #{attempt + 1} (3.9-3.11): putar {math.degrees(reach.phi_target):+.1f} deg, '
            f'lalu {arah} {abs(reach.delta_p):.3f} m (p={reach.p:.3f}).')

    def _cmd_vel(self, linear, angular):
        body = json.dumps({'linear': float(linear), 'angular': float(angular)}).encode()
        request = urllib.request.Request(self.get_parameter('cmd_vel_url').value, data=body,
                                         headers={'Content-Type': 'application/json'})
        try:
            with urllib.request.urlopen(request, timeout=0.5) as response:
                return json.loads(response.read().decode()).get('success', False)
        except Exception as exc:  # 403 = teleop base belum diaktifkan di dashboard
            self.get_logger().error(f'Gateway menolak cmd_vel: {exc}', throttle_duration_sec=2.0)
            return False

    def _abort_base(self, reason, retry=False):
        """Hentikan basis. retry=True: gangguan sesaat (odometri/diam/timeout) -> hitung ulang
        target dari pose terbaru dan reposisi lagi (dibatasi max_reposition), bukan menyerah."""
        goal = self.base_goal
        self._cmd_vel(0.0, 0.0)
        self.base_goal = None
        self.get_logger().error(f'Reposisi dibatalkan: {reason}')
        if not retry or goal is None:
            return
        try:
            msg = self.tf_buffer.transform(goal['target'], self.base_frame,
                                           timeout=Duration(seconds=0.5))
        except TransformException as exc:
            self.get_logger().error(f'TF {self.odom_frame}->{self.base_frame}: {exc}')
            return
        self.get_logger().warn('Mengulang reposisi dari pose terbaru.')
        self._handle_target(msg, goal['attempt'])

    def _base_loop(self):
        goal = self.base_goal
        if goal is None:
            return
        now = self._now()
        if self.odom is None or now - self.odom[3] > 1.0:
            # Odometri putus sesaat (jaringan): berhenti dan tunggu, jangan langsung batal.
            self._cmd_vel(0.0, 0.0)
            lost = goal.setdefault('odom_lost', now)
            if now - lost > ODOM_GRACE_S:
                return self._abort_base('odometri berhenti', retry=True)
            return
        if 'odom_lost' in goal:
            del goal['odom_lost']
            goal['progress'] = now
            self.get_logger().info('Odometri pulih; reposisi dilanjutkan.')
        x, y, yaw, _ = self.odom
        if max(abs(x - goal['last_pose'][0]), abs(y - goal['last_pose'][1]),
               abs(yaw - goal['last_pose'][2])) > 1e-3:
            goal['progress'], goal['last_pose'] = now, (x, y, yaw)
        if now - goal['progress'] > BASE_STALL_S:
            return self._abort_base('platform tidak bergerak (odometri diam)', retry=True)
        if now - goal['start'] > BASE_TIMEOUT_S:
            return self._abort_base('timeout', retry=True)
        if goal['phase'] == 'rotate':
            error = math.atan2(math.sin(goal['yaw'] - yaw), math.cos(goal['yaw'] - yaw))
            if abs(error) > YAW_TOLERANCE:
                speed = float(self.get_parameter('reposition_angular').value)
                if not self._cmd_vel(0.0, math.copysign(speed, error)):
                    return self._abort_base('cmd_vel ditolak (aktifkan teleop base di dashboard)')
                return
            goal['phase'], goal['start_xy'] = 'translate', (x, y)
        if goal['phase'] == 'translate':
            travelled = math.hypot(x - goal['start_xy'][0], y - goal['start_xy'][1])
            remaining = abs(goal['dist']) - travelled
            if remaining > DIST_TOLERANCE:
                speed = float(self.get_parameter('reposition_linear').value)
                if not self._cmd_vel(math.copysign(speed, goal['dist']), 0.0):
                    return self._abort_base('cmd_vel ditolak (aktifkan teleop base di dashboard)')
                return
            self._cmd_vel(0.0, 0.0)
            self.base_goal = None
            self.get_logger().info(f'Reposisi selesai (tempuh {travelled:.3f} m); IK dihitung ulang.')
            try:
                msg = self.tf_buffer.transform(goal['target'], self.base_frame,
                                               timeout=Duration(seconds=0.5))
            except TransformException as exc:
                self.get_logger().error(f'TF {self.odom_frame}->{self.base_frame}: {exc}')
                return
            self._handle_target(msg, goal['attempt'])

    # ---------------- homing lift ----------------
    def _start_homing(self):
        now = self._now()
        self.homing = {'start': now, 'changed': now}

    def _on_home_request(self, _request, response):
        if (self.base_goal is not None or self.lift_goal is not None or self.servo_goal is not None
                or self.homing is not None or self.return_home is not None):
            response.success, response.message = False, 'Masih ada gerakan berjalan.'
        elif self.execute not in ('sim', 'gateway'):
            response.success, response.message = False, 'execute=none: lift tidak digerakkan.'
        elif self.lift_steps is None:
            response.success, response.message = False, 'Tidak ada feedback /lift/steps.'
        else:
            self.lift_homed = False
            self._start_homing()
            response.success, response.message = True, 'Homing lift dimulai.'
        return response

    def _homing_step(self):
        """Turun sampai step diam: 0 = limit bawah tercapai, selain 0 = gagal."""
        now = self._now()
        homing = self.homing
        if (self.lift_steps is None or self.lift_feedback_invalid
                or now - self.lift_steps_time > 1.0):
            self._lift_dir(0, force=True)
            returning = homing.get('return_home', False)
            self.homing = self.lift_goal = None
            if returning:
                self.return_home = None
                self._status({'ok': False, 'reason': 'feedback lift hilang/kedaluwarsa saat homing',
                              'phase': 'return_home'})
            self.get_logger().error('Homing lift dihentikan: feedback hilang/kedaluwarsa.')
            return
        settled = now - homing['changed'] >= HOME_SETTLE_S
        if settled and now - homing['start'] >= HOME_SETTLE_S:
            self._lift_dir(0, force=True)
            self.homing = None
            if self.lift_steps == 0:
                self.lift_homed = True
                self.get_logger().info('Homing lift selesai (limit bawah, step = 0).')
                if self.return_home == 'lift':
                    self.return_home_changed = self._now()
            else:
                returning = homing.get('return_home', False)
                self.lift_goal = None
                if returning:
                    self.return_home = None
                    self._status({'ok': False, 'reason': f'lift home gagal di step {self.lift_steps}',
                                  'phase': 'return_home'})
                self.get_logger().error(f'Homing gagal: lift berhenti di step {self.lift_steps}, '
                                        'bukan di limit bawah.')
            return
        if now - homing['start'] > LIFT_TIMEOUT_S:
            self._lift_dir(0, force=True)
            returning = homing.get('return_home', False)
            self.homing, self.lift_goal = None, None
            if returning:
                self.return_home = None
                self._status({'ok': False, 'reason': 'timeout homing lift ke home', 'phase': 'return_home'})
            self.get_logger().error('Homing lift timeout.')
            return
        self._lift_dir(-1)

    def _lift_dir(self, direction, force=False):
        """Kirim arah lift hanya bila berubah atau keepalive LIFT_RESEND_S."""
        last, stamp = self.lift_sent
        now = self._now()
        if force or direction != last or now - stamp >= LIFT_RESEND_S:
            ok = self._send(['lift_joint'], [float(direction)])
            self.lift_sent = (direction, now)
            if not ok and direction != 0 and (self.homing is not None or self.lift_goal is not None
                                              or self.return_home == 'lift'):
                # Perintah ditolak gateway; hentikan seluruh urutan dan jangan mengklaim home.
                self.homing, self.lift_goal, self.servo_goal, self.return_home = None, None, None, None
                self._status({'ok': False, 'reason': 'perintah lift ditolak gateway'})
                self.get_logger().error('Perintah lift ditolak gateway; urutan dibatalkan.')

    def _servo_step(self):
        """Tunggu servo diam, lalu koreksi galat steady-state (melorot akibat gravitasi)."""
        goal, now = self.servo_goal, self._now()
        if goal.get('pending'):
            if now < goal['sent']:
                return
            goal['pending'] = False
            if not self._send(list(goal['cmd']), list(goal['cmd'].values())):
                self._finish_servo('perintah sendi ditolak gateway', success=False)
                return
            self.get_logger().info(f'Lift {goal["lift"]:.3f} m tercapai; sendi lengan dikirim.')
        if (self.joint_feedback_time == 0.0 or now - self.joint_feedback_time > 1.0
                or not all(n in self.joints for n in goal['target'])):
            self._finish_servo('feedback sendi hilang/kedaluwarsa, koreksi dibatalkan', success=False)
            return
        actual = {n: self.joints[n] for n in goal['target']}
        if goal['last'] is None or max(abs(actual[n] - goal['last'][n]) for n in actual) > SERVO_STILL_RAD:
            goal['still'] = now
        goal['last'] = actual
        if not goal['arrived']:
            # Firmware kadang tertahan 1-4 s sebelum perintah dijalankan: tunggu sampai
            # sendi benar-benar sudah menempuh >= 70 % jarak ke target sebelum menilai.
            moved = all(goal['start'][n] is None or
                        abs(goal['target'][n] - actual[n]) <= max(SERVO_TOLERANCE * 4,
                            math.radians(float(self.get_parameter('accept_error_deg').value)),
                            0.3 * abs(goal['target'][n] - goal['start'][n]))
                        for n in actual)
            if moved:
                goal['arrived'], goal['still'] = True, now
            elif goal['resend'] < 2 and now - goal['sent'] > 3.0 * (goal['resend'] + 1):
                # Belum bergerak: pesan kemungkinan hilang di firmware -> kirim ulang (idempoten).
                goal['resend'] += 1
                self._send(list(goal['cmd']), list(goal['cmd'].values()))
                self.get_logger().warn(f'Lengan belum bergerak; perintah sendi dikirim ulang (#{goal["resend"]}).')
            elif now - goal['sent'] > 12.0:
                self._finish_servo('lengan tidak mencapai target dalam 12 s (firmware tertahan?)', success=False)
            return
        if now - goal['still'] < SERVO_SETTLE_S or now - goal['sent'] < SERVO_SETTLE_S + 0.5:
            if now - goal['sent'] > 20.0:
                self._finish_servo('servo tidak diam dalam 20 s', success=False)
            return
        errors = {n: goal['target'][n] - actual[n] for n in actual}
        corrected = set(self.get_parameter('correct_joints').value)
        worst = max([abs(e) for n, e in errors.items() if n in corrected] or [0.0])
        detail = ', '.join(f'{n.split("_")[0]} {math.degrees(e):+.1f}' for n, e in errors.items())
        if worst < SERVO_TOLERANCE or not self.get_parameter('correct_servos').value \
                or goal['iter'] >= int(self.get_parameter('max_corrections').value):
            self._finish_servo(f'galat sendi (deg): {detail}', success=True, errors=errors)
            return
        if goal.get('worst') is not None and worst > 0.7 * goal['worst']:
            # Perintah dinaikkan tapi sendi tidak ikut bergerak: servo tertahan (mis.
            # pasangan saling melawan / beban berlebih). Jangan terus menambah dorongan.
            accepted = worst <= math.radians(float(self.get_parameter('accept_error_deg').value))
            if accepted:
                self._finish_servo(f'sampai dengan galat tunak servo (diterima <= '
                                   f'{float(self.get_parameter("accept_error_deg").value):.1f} deg); galat (deg): {detail}',
                                   success=True, errors=errors)
            else:
                self._finish_servo(f'koreksi tidak efektif, servo tertahan; galat (deg): {detail}', errors=errors)
            return
        goal['worst'] = worst
        for name, error in errors.items():
            if name not in corrected:
                continue
            low, high = URDF_LIMITS[name]
            target = goal['target'][name]
            command = goal['cmd'][name] + error
            command = min(max(command, target - MAX_CORRECTION), target + MAX_CORRECTION)
            goal['cmd'][name] = min(max(command, low), high)
        goal['iter'] += 1
        goal['sent'] = now
        goal['start'] = dict(actual)
        goal['arrived'] = True       # koreksi kecil: cukup tunggu diam lagi
        self.get_logger().info(f'Koreksi servo #{goal["iter"]}: galat (deg) {detail}')
        self._send(list(goal['cmd']), list(goal['cmd'].values()))

    def _publish_result(self, message, success, errors):
        """Terbitkan hasil eksekusi: sudut IK, galat sendi (deg) dan galat posisi ujung (mm, lewat FK)."""
        try:
            out = {'t': time.time(), 'ok': bool(success), 'message': message, 'error_deg': None, 'e_pos_mm': None,
                   'theta_deg': (self.last_ik or {}).get('theta_deg'), 'p_m': (self.last_ik or {}).get('p')}
            if self.last_target is not None:
                pt = self.last_target.point
                out['target_base'] = [round(pt.x, 4), round(pt.y, 4), round(pt.z, 4)]
            if errors:
                short = {n.split('_')[0]: math.degrees(e) for n, e in errors.items()}
                out['error_deg'] = {k: round(v, 2) for k, v in short.items()}
                ik = self.last_ik
                if ik and ik.get('theta_deg'):
                    th = [math.radians(v) for v in ik['theta_deg']]
                    act = [th[0] - errors.get('pan_joint', 0.0), th[1] - errors.get('shoulder_joint', 0.0),
                           th[2] - errors.get('elbow_joint', 0.0), th[3] + errors.get('wrist_joint', 0.0)]
                    a = forward_kinematics(ik['d_l'], *th, self.params).position
                    b = forward_kinematics(ik['d_l'], *act, self.params).position
                    out['e_pos_mm'] = round(math.dist(a, b) * 1000.0, 1)
            self.pub_result.publish(String(data=json.dumps(out)))
        except Exception as exc:  # noqa: BLE001  perekaman tidak boleh mengganggu gerak
            self.get_logger().warn(f'Gagal menerbitkan /arm/ik_result: {exc}')

    def _finish_servo(self, message, success=None, errors=None):
        self.servo_goal = None
        if success is None:
            success = not any(term in message for term in (
                'ditolak', 'tanpa feedback', 'tidak mencapai target', 'tidak diam', 'tertahan'))
        self._publish_result(message, success, errors)
        self.get_logger().info(f'Eksekusi selesai; {message}.')
        if not success:
            self._status({'ok': False, 'reason': message, 'phase': 'target_execution'})
            return
        if self.last_target is not None:
            done = PointStamped()
            done.header.stamp = self.get_clock().now().to_msg()
            done.header.frame_id = self.base_frame
            done.point = self.last_target.point
            self.pub_executed.publish(done)
        hold = max(0.0, float(self.get_parameter('hold_s').value))
        # hold_s = 0 berarti TETAP di target (dipakai soil_target selama penancapan bertahap);
        # pulang otomatis hanya bila hold_s > 0 (perilaku asli 29 Okt).
        if self.execute in ('sim', 'gateway') and self.get_parameter('auto_home_after_execution').value and hold > 0:
            if self.rest_timer is not None:
                self.rest_timer.cancel()
            self.rest_timer = self.create_timer(max(0.01, hold), self._start_return_home)
            self.get_logger().info(f'Eksekusi target selesai; kembali ke rest lalu lift home setelah {hold:.1f} s.')

    def _start_return_home(self):
        if self.rest_timer is not None:
            self.rest_timer.cancel()
            self.rest_timer = None
        if (self.servo_goal is not None or self.lift_goal is not None or self.homing is not None
                or self.return_home is not None or self.base_goal is not None):
            return
        if self.joint_feedback_time == 0.0 or self._now() - self.joint_feedback_time > 1.0:
            self._status({'ok': False, 'reason': 'feedback joint_states tidak tersedia/kedaluwarsa',
                          'phase': 'return_home'})
            return
        self.return_home = 'arm'
        self.return_home_start = self._now()
        if not self._send(ARM_JOINTS, [float(v) for v in self.get_parameter('rest_pose').value]):
            self.return_home = None
            self._status({'ok': False, 'reason': 'perintah rest pose ditolak gateway', 'phase': 'return_home'})
            self.get_logger().error('Auto-home gagal: perintah rest pose ditolak.')
            return
        self.get_logger().info('Auto-home: menunggu arm mencapai rest_pose.')

    def _return_home_step(self):
        now = self._now()
        if now - self.return_home_start > 40.0:
            self._lift_dir(0, force=True)
            self.homing = self.lift_goal = None
            self.return_home = None
            self._status({'ok': False, 'reason': 'timeout menunggu rest_pose/home lift',
                          'phase': 'return_home'})
            self.get_logger().error('Auto-home gagal: timeout; posisi perlu diperiksa operator.')
            return
        if self.return_home == 'lift' and (
                self.lift_steps is None or self.lift_feedback_invalid
                or now - self.lift_steps_time > 1.0):
            self._lift_dir(0, force=True)
            self.homing = self.lift_goal = self.return_home = None
            self._status({'ok': False, 'reason': 'feedback lift hilang/kedaluwarsa saat auto-home',
                          'phase': 'return_home'})
            self.get_logger().error('Auto-home gagal: feedback lift hilang/kedaluwarsa.')
            return
        if self.return_home == 'arm':
            if (self.joint_feedback_time == 0.0 or now - self.joint_feedback_time > 1.0):
                self._status({'ok': False, 'reason': 'feedback joint_states hilang/kedaluwarsa saat auto-home',
                              'phase': 'return_home'})
                self.return_home = None
                self._lift_dir(0, force=True)
                self.get_logger().error('Auto-home arm dibatalkan: feedback joint hilang/kedaluwarsa.')
                return
            rest = dict(zip(ARM_JOINTS, [float(v) for v in self.get_parameter('rest_pose').value]))
            if (self.joint_feedback_time == 0.0 or now - self.joint_feedback_time > 1.0
                    or not all(name in self.joints for name in rest)):
                return
            if any(abs(self.joints[name] - target) > math.radians(2.0)
                   for name, target in rest.items()):
                return
            if self.lift_steps is None:
                self.return_home = None
                self._status({'ok': False, 'reason': 'feedback /lift/steps tidak tersedia untuk auto-home',
                              'phase': 'return_home'})
                self.get_logger().error('Auto-home lift gagal: feedback /lift/steps tidak tersedia.')
                return
            self.lift_homed = False
            self.homing = {'start': now, 'changed': now, 'return_home': True}
            self.return_home = 'lift'
            self.return_home_start = now
            self.return_home_changed = now
            self.get_logger().info('Arm di rest_pose; homing lift ke limit bawah dimulai.')
            return
        if self.return_home == 'lift':
            if self.homing is not None:
                self._homing_step()
                return
            if self.lift_steps == 0 and now - self.return_home_changed >= HOME_SETTLE_S:
                self._lift_dir(0, force=True)
                self.homing = None
                self.return_home = None
                self.lift_homed = True
                self._status({'ok': True, 'reason': 'target selesai; arm rest_pose dan lift home (step=0)',
                              'phase': 'complete'})
                self.get_logger().info('Auto-home selesai: arm rest_pose, lift limit bawah (step=0).')

    def _on_go_rest(self, _request, response):
        if (self.servo_goal is not None or self.lift_goal is not None or self.homing is not None
                or self.return_home is not None or self.base_goal is not None):
            response.success, response.message = False, 'Masih ada gerakan berjalan.'
            return response
        ok = self._send(ARM_JOINTS, [float(v) for v in self.get_parameter('rest_pose').value])
        response.success = bool(ok)
        response.message = 'Lengan ke pose istirahat.' if ok else 'Perintah ditolak gateway.'
        return response

    def _go_rest(self):
        self.rest_timer.cancel()
        self.rest_timer = None
        if (self.servo_goal is not None or self.lift_goal is not None or self.homing is not None
                or self.return_home is not None):
            return                                     # target baru sedang dieksekusi
        if self._send(ARM_JOINTS, [float(v) for v in self.get_parameter('rest_pose').value]):
            self.get_logger().info('Lengan kembali ke pose istirahat (shoulder bebas beban).')

    def _lift_loop(self):
        if self.return_home is not None:
            self._return_home_step()
            return
        if self.servo_goal is not None:
            self._servo_step()
            return
        if self.homing is not None:
            self._homing_step()
            return
        if self.lift_goal is None:
            return
        if (self.lift_steps is None or self.lift_feedback_invalid
                or self._now() - self.lift_steps_time > 1.0):
            self._lift_dir(0, force=True)
            self.lift_goal = None
            self._status({'ok': False, 'reason': 'feedback lift hilang/kedaluwarsa; gerakan dihentikan'})
            self.get_logger().error('Gerakan lift dihentikan: feedback hilang/kedaluwarsa.')
            return
        target, deadline, names, positions = self.lift_goal
        if deadline is None:
            deadline = self.get_clock().now() + Duration(seconds=LIFT_TIMEOUT_S)
            self.lift_goal = (target, deadline, names, positions)
        lift = self._current_lift()
        error = target - lift
        if abs(error) <= LIFT_TOLERANCE:
            self._lift_dir(0, force=True)
            self.lift_goal = None
            # Firmware micro-ROS (colcon_verylowmem, history 1) bisa membuang/menunda pesan
            # yang datang beruntun: kirim sendi 0,3 s SETELAH stop lift, bukan langsung.
            goal = dict(zip(names, positions))
            start = {n: self.joints.get(n) for n in goal}
            self.servo_goal = {'target': goal, 'cmd': dict(goal), 'iter': 0, 'sent': self._now() + 0.3,
                               'last': None, 'still': self._now(), 'start': start, 'arrived': False,
                               'pending': True, 'resend': 0, 'lift': lift}
            return
        if self.get_clock().now() > deadline:
            self._lift_dir(0, force=True)
            self.lift_goal = None
            self._status({'ok': False, 'reason': f'lift timeout (posisi {lift:.3f} m, target {target:.3f} m)'})
            self.get_logger().error(f'Lift timeout (posisi {lift:.3f} m, target {target:.3f} m).')
            return
        if error > 0 and self.lift_steps >= LIFT_STEPS_MAX:
            self._lift_dir(0, force=True)
            self.lift_goal = None
            self._status({'ok': False, 'reason': f'batas lift {LIFT_STEPS_MAX} step tercapai'})
            self.get_logger().error(f'Batas lift {LIFT_STEPS_MAX} step tercapai; gerakan dihentikan.')
            return
        self._lift_dir(1 if error > 0 else -1)

    def destroy_node(self):
        if self.lift_goal is not None or self.homing is not None:
            self._send(['lift_joint'], [0.0])
        if self.base_goal is not None:
            self._cmd_vel(0.0, 0.0)
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = ArmIkNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
