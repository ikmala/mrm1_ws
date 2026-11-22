#!/usr/bin/env python3
"""
Kontrol lengan + lift + kamera MRM1 langsung dari joystick (Bluetooth) --
pelengkap teleop_twist_joy (yang urus base). Dua node ini jalan bareng, baca
/joy yang sama, tidak saling ganggu karena mode digerbang tombol beda: base
butuh R1 ditahan, lengan butuh L1 ditahan.

Mapping controller (penamaan gaya PS -- L1/R1, Segitiga/Bulat/X/Kotak, dst.
Index axis/tombol di bawah hasil kalibrasi dari controller BT yang terbaca
"Gamepad" generik lewat `ros2 topic echo /joy`. Kalau ganti controller lain,
kalibrasi ulang & override lewat argumen launch, JANGAN edit angka di sini
langsung):

  Tahan L1 baru stick aktif ke lengan:
    axis_shoulder (stick KANAN atas/bawah) -> shoulder_joint (atas=turun,
                                               bawah=naik -- INVERTED,
                                               lihat catatan tanda di _step)
    axis_pan (stick KANAN kiri/kanan)      -> pan_joint (base lengan,
                                               kiri/kanan, normal)
    axis_elbow (stick KIRI atas/bawah)     -> elbow_joint (atas=naik,
                                               bawah=turun, normal)
    axis_wrist (stick KIRI kiri/kanan)     -> wrist_joint (kiri=naik,
                                               kanan=turun -- INVERTED)

  Selalu aktif (tidak perlu tahan L1) -- D-pad didedikasikan penuh ke kamera,
  gripper & lift di tombol muka (tidak bentrok sama apapun di base/lengan):
    axis_camera_tilt (D-pad atas/bawah)  -> camera_tilt_joint (posisi,
                                             diakumulasi, LIHAT CATATAN)
    axis_camera_pan (D-pad kiri/kanan)   -> camera_pan_joint  (kecepatan
                                             mentah, LIHAT CATATAN)
    btn_grip_close (Kotak)               -> gripper_joint menutup selama ditahan
    btn_grip_open (X/silang)             -> gripper_joint membuka selama ditahan
    btn_lift_up (Segitiga)               -> lift_joint naik (arah mentah)
    btn_lift_down (Bulat)                -> lift_joint turun (arah mentah)

CATATAN TANDA (INVERTED) -- shoulder & wrist sengaja dibalik sesuai permintaan
operator (arah axis mentah TIDAK harus sama dengan arah gerak sendi). Kalau
pas dites arahnya kebalik dari yang dimaksud, tinggal balik tanda -1/+1 di
baris perkalian axis-nya masing-masing di _step() -- bukan redesain ulang.

PENTING -- lift_joint & camera_pan_joint dikirim MENTAH (bukan posisi terakumulasi):
  firmware asli (mrm1_firmware/arm/arm.ino) membaca field position dua sendi ini
  bukan sebagai posisi, tapi:
    lift_joint        : arah  (>0.01 = naik terus, <-0.01 = turun terus, sekitar 0 = stop)
    camera_pan_joint   : kecepatan putar -1..1 (servo continuous-rotation, bukan servo posisi)
  Kalau node ini kirim posisi terakumulasi utk 2 sendi itu (seperti sendi lain),
  di robot asli nilainya nyaris selalu != 0 -> lift/kamera-pan akan jalan TERUS
  walau tombol sudah dilepas. Makanya utk 2 sendi ini nilai mentah langsung
  dikirim tiap tick, TANPA integrasi -- integrasi visual (biar animasinya jalan
  di RViz, bukan lompat) dipindah ke arm_sim_bridge.py (satu-satunya yang tahu
  ini simulasi, bukan hardware).
  camera_tilt_joint & gripper_joint SEBALIKNYA sendi posisi asli (Dynamixel) --
  walau digerakkan dari tombol/axis held (bukan trigger analog proporsional lagi),
  tetap DIAKUMULASI seperti pan/shoulder/elbow/wrist, BUKAN dikirim mentah.

Publishes:
  /arm/joint_command  sensor_msgs/JointState  -> dibaca arm_sim_bridge (viz)
                                                  atau firmware arm.ino (robot asli)
"""
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Joy, JointState

DEADZONE = 0.15


def clip(v, lo, hi):
    return max(lo, min(hi, v))


class ArmJoyTeleop(Node):
    def __init__(self):
        super().__init__('arm_joy_teleop')

        self.declare_parameter('mode_button', 6)      # L1
        self.declare_parameter('axis_shoulder', 3)     # stick kanan vertikal
        self.declare_parameter('axis_pan', 2)          # stick kanan horizontal
        self.declare_parameter('axis_elbow', 1)        # stick kiri vertikal
        self.declare_parameter('axis_wrist', 0)        # stick kiri horizontal
        self.declare_parameter('axis_camera_tilt', 7)  # D-pad vertikal (posisi, diakumulasi)
        self.declare_parameter('axis_camera_pan', 6)   # D-pad horizontal (mentah)
        self.declare_parameter('btn_grip_close', 3)    # kotak -- gripper nutup
        self.declare_parameter('btn_grip_open', 0)     # X/silang -- gripper buka
        self.declare_parameter('btn_lift_up', 4)        # segitiga -- lift naik
        self.declare_parameter('btn_lift_down', 1)      # bulat -- lift turun

        self.declare_parameter('joint_speed', 0.8)     # rad/s, utk shoulder/pan/elbow/wrist
        self.declare_parameter('camera_tilt_speed', 0.8)  # rad/s
        self.declare_parameter('gripper_speed', 1.0)      # rad/s, gripper tutup/buka
        self.declare_parameter('rate_hz', 30.0)

        p = self.get_parameter
        self.mode_button = p('mode_button').value
        self.ax_shoulder = p('axis_shoulder').value
        self.ax_pan = p('axis_pan').value
        self.ax_elbow = p('axis_elbow').value
        self.ax_wrist = p('axis_wrist').value
        self.ax_cam_tilt = p('axis_camera_tilt').value
        self.ax_cam_pan = p('axis_camera_pan').value
        self.btn_grip_close = p('btn_grip_close').value
        self.btn_grip_open = p('btn_grip_open').value
        self.btn_lift_up = p('btn_lift_up').value
        self.btn_lift_down = p('btn_lift_down').value
        self.joint_speed = p('joint_speed').value
        self.cam_tilt_speed = p('camera_tilt_speed').value
        self.gripper_speed = p('gripper_speed').value
        rate_hz = p('rate_hz').value

        # Limit tiap sendi (samakan dengan mrm1_description/urdf/arm/arm_links.urdf.xacro
        # & arm_teleop.py). lift_joint & camera_pan_joint TIDAK di sini -- dikirim mentah,
        # tidak diintegrasi/clip di node ini (lihat catatan di atas).
        self.limits = {
            'pan_joint': (-1.745, 1.745),
            'shoulder_joint': (-1.833, 0.175),
            'elbow_joint': (-0.175, 2.967),
            'wrist_joint': (-1.833, 1.920),
            'gripper_joint': (0.0, 1.396),         # lo=nutup, hi=buka
            'camera_tilt_joint': (0.0, 1.3963),    # batas aman, samakan arm_teleop.py
        }
        self.pos = {
            'pan_joint': 0.0, 'shoulder_joint': 0.0, 'elbow_joint': 0.0,
            'wrist_joint': 0.0, 'gripper_joint': 0.0, 'camera_tilt_joint': 0.8727,
        }

        self.joy = None
        self.pub = self.create_publisher(JointState, '/arm/joint_command', 10)
        self.create_subscription(Joy, '/joy', self._joy_cb, 10)
        self.dt = 1.0 / rate_hz
        self.create_timer(self.dt, self._step)
        self.get_logger().info(
            'arm_joy_teleop jalan -- tahan L1 (button %d) untuk gerak lengan pakai stick' % self.mode_button)

    def _joy_cb(self, msg: Joy):
        self.joy = msg

    def _axis(self, index):
        if self.joy is None or index is None or index >= len(self.joy.axes):
            return 0.0
        v = self.joy.axes[index]
        return 0.0 if abs(v) < DEADZONE else v

    def _button(self, index):
        if self.joy is None or index is None or index >= len(self.joy.buttons):
            return False
        return bool(self.joy.buttons[index])

    def _step(self):
        if self.joy is None:
            return

        arm_mode = self._button(self.mode_button)
        if arm_mode:
            # Shoulder: INVERTED sesuai permintaan operator -- stick atas -> shoulder turun,
            # stick bawah -> shoulder naik. Kalau kebalik pas dites, ganti -1.0 jadi +1.0.
            self.pos['shoulder_joint'] += -1.0 * self._axis(self.ax_shoulder) * self.joint_speed * self.dt
            # Pan (base lengan): normal, stick kanan/kiri langsung.
            self.pos['pan_joint'] += self._axis(self.ax_pan) * self.joint_speed * self.dt
            # Elbow: normal, stick atas -> naik, stick bawah -> turun.
            self.pos['elbow_joint'] += self._axis(self.ax_elbow) * self.joint_speed * self.dt
            # Wrist: INVERTED sesuai permintaan operator -- stick kiri -> wrist naik,
            # stick kanan -> wrist turun. Kalau kebalik pas dites, ganti -1.0 jadi +1.0.
            self.pos['wrist_joint'] += -1.0 * self._axis(self.ax_wrist) * self.joint_speed * self.dt

        # Gripper: tombol Kotak (nutup) / X (buka), diakumulasi selama ditahan -- selalu
        # aktif, TIDAK perlu tahan L1 (Kotak/X tidak dipakai base/mode lain, aman).
        grip_dir = 0.0
        if self._button(self.btn_grip_close):
            grip_dir -= 1.0
        if self._button(self.btn_grip_open):
            grip_dir += 1.0
        self.pos['gripper_joint'] += grip_dir * self.gripper_speed * self.dt

        # Kamera tilt: sendi posisi asli (Dynamixel), digerakkan dari axis D-pad, tetap
        # DIAKUMULASI seperti sendi lain, BUKAN dikirim mentah.
        self.pos['camera_tilt_joint'] += self._axis(self.ax_cam_tilt) * self.cam_tilt_speed * self.dt

        for name, (lo, hi) in self.limits.items():
            self.pos[name] = clip(self.pos[name], lo, hi)

        # 6 sendi posisi (pan/shoulder/elbow/wrist/gripper/camera_tilt) -- dikirim bareng
        # dalam SATU pesan.
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = list(self.pos.keys())
        msg.position = list(self.pos.values())
        self.pub.publish(msg)

        # lift_joint & camera_pan_joint: kirim arah/kecepatan MENTAH, TIDAK diintegrasi
        # di sini -- lihat catatan di docstring atas soal kenapa (kontrak firmware asli).
        # DIPISAH jadi pesan sendiri-sendiri (bukan digabung ke pesan di atas) -- saat
        # digabung jadi 1 pesan 8-item, lift_joint (slot ke-7) terbukti tidak jalan sama
        # sekali di robot asli walau nilainya benar dikirim, padahal arm_teleop.py (GUI)
        # yang kirim lift_joint SENDIRIAN (1 item) selalu jalan. Pola ini (1 sendi per
        # pesan) samain ke situ, hindari kemungkinan bug batas kapasitas buffer command
        # di firmware (mrm1_firmware/arm/arm.ino, CMD_CAPACITY=8).
        lift_dir = 0.0
        if self._button(self.btn_lift_up):
            lift_dir += 1.0
        if self._button(self.btn_lift_down):
            lift_dir -= 1.0
        lift_msg = JointState()
        lift_msg.header.stamp = self.get_clock().now().to_msg()
        lift_msg.name = ['lift_joint']
        lift_msg.position = [lift_dir]
        self.pub.publish(lift_msg)

        pan_msg = JointState()
        pan_msg.header.stamp = self.get_clock().now().to_msg()
        pan_msg.name = ['camera_pan_joint']
        pan_msg.position = [self._axis(self.ax_cam_pan)]
        self.pub.publish(pan_msg)


def main():
    rclpy.init()
    node = ArmJoyTeleop()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
