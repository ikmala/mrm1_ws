#!/usr/bin/env python3
"""
Slider GUI for interactive MRM1 arm control.
Publishes sensor_msgs/JointState to /arm/joint_command.

Usage (bareng arm_sim_bridge atau firmware asli):
  ros2 run mrm1_arm arm_teleop
"""
import threading
import tkinter as tk
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState


JOINTS = [
    # (name,            min_rad,  max_rad,  home_rad)
    ('pan_joint',        -1.745,   1.745,    0.0),
    ('shoulder_joint',   -1.833,   0.175,    0.0),
    ('elbow_joint',      -0.175,   2.967,    0.0),
    ('wrist_joint',      -1.833,   1.920,    0.0),
    ('gripper_joint',     0.0,     1.396,    0.0),
]

READY_POSE = [0.0, 0.0, 1.0, 0.0, 0.0]   # shoulder=up, elbow maju-bawah, gripper buka

# Servo tilt kamera (DS3218MG, D8, servo posisi -- lihat arm.ino TILT_MIN/TILT_MAX)
CAM_JOINTS = [
    # (name,               min_rad,  max_rad,  home_rad)
    ('camera_tilt_joint',   0.0,      1.3963,   0.8727),   # 0°(level)..80°(bawah, batas aman), default 50°
]

# Servo pan kamera (DS04-NFC, D10) -- CONTINUOUS ROTATION, bukan servo posisi.
# Tidak bisa "diam di sudut tertentu", cuma kecepatan putar (-1..1). Lihat arm.ino
# PAN_CENTER_DEG/PAN_SPEED_RANGE_DEG -- auto-stop kalau tidak ada command >500ms.


class ArmTeleopNode(Node):
    def __init__(self):
        super().__init__('arm_teleop')
        self.pub = self.create_publisher(JointState, '/arm/joint_command', 10)

    def send(self, positions: list):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = [j[0] for j in JOINTS]
        msg.position = list(positions)
        self.pub.publish(msg)

    def send_lift(self, direction: float):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = ['lift_joint']
        msg.position = [direction]
        self.pub.publish(msg)

    def send_camera(self, positions: list):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = [j[0] for j in CAM_JOINTS]
        msg.position = list(positions)
        self.pub.publish(msg)

    def send_pan(self, speed: float):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = ['camera_pan_joint']
        msg.position = [speed]
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = ArmTeleopNode()
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()

    root = tk.Tk()
    root.title('MRM1 Arm Teleop')
    root.configure(bg='#2b2b2b')
    root.resizable(False, False)

    style = {'bg': '#2b2b2b', 'fg': '#e0e0e0', 'font': ('Helvetica', 10)}
    slider_style = {
        'bg': '#2b2b2b', 'fg': '#e0e0e0',
        'troughcolor': '#555', 'activebackground': '#4a9eff',
        'highlightthickness': 0, 'bd': 0,
        'orient': 'horizontal', 'length': 380, 'resolution': 0.001,
    }

    tk.Label(root, text='MRM1 Arm Teleop', font=('Helvetica', 13, 'bold'),
             **{k: v for k, v in style.items() if k != 'font'}).grid(
        row=0, column=0, columnspan=3, pady=(12, 4))

    sliders: list[tk.DoubleVar] = []

    def on_change(*_):
        node.send([v.get() for v in sliders])

    for row, (name, lo, hi, home) in enumerate(JOINTS, start=1):
        tk.Label(root, text=name, width=18, anchor='w', **style).grid(
            row=row, column=0, padx=(12, 4), pady=3)
        var = tk.DoubleVar(value=home)
        sliders.append(var)
        tk.Scale(root, variable=var, from_=lo, to=hi,
                 command=on_change, **slider_style).grid(
            row=row, column=1, pady=3)
        lbl = tk.Label(root, textvariable=var, width=7, anchor='e', **style)
        lbl.grid(row=row, column=2, padx=(4, 12))

    btn_frame = tk.Frame(root, bg='#2b2b2b')
    btn_frame.grid(row=len(JOINTS) + 1, column=0, columnspan=3, pady=10)

    def go_home():
        for v, (_, _, _, h) in zip(sliders, JOINTS):
            v.set(h)
        on_change()

    def go_ready():
        for v, pos in zip(sliders, READY_POSE):
            v.set(pos)
        on_change()

    btn_cfg = {'bg': '#3c3f41', 'fg': '#e0e0e0', 'relief': 'flat',
               'padx': 14, 'pady': 5, 'font': ('Helvetica', 10)}
    tk.Button(btn_frame, text='Home (0°)', command=go_home, **btn_cfg).pack(
        side='left', padx=6)
    tk.Button(btn_frame, text='Ready pose', command=go_ready, **btn_cfg).pack(
        side='left', padx=6)

    # ── Lift control ────────────────────────────────────────────
    tk.Frame(root, bg='#444', height=1).grid(
        row=len(JOINTS) + 2, column=0, columnspan=3, sticky='ew', padx=12, pady=(4, 0))
    tk.Label(root, text='Lift', font=('Helvetica', 11, 'bold'),
             bg='#2b2b2b', fg='#e0e0e0').grid(
        row=len(JOINTS) + 3, column=0, columnspan=3, pady=(6, 2))

    lift_frame = tk.Frame(root, bg='#2b2b2b')
    lift_frame.grid(row=len(JOINTS) + 4, column=0, columnspan=3, pady=(0, 12))

    tk.Button(lift_frame, text='▲  Naik',
              command=lambda: node.send_lift(1.0),
              bg='#2d6a2d', fg='white', relief='flat',
              padx=18, pady=8, font=('Helvetica', 11, 'bold')).pack(side='left', padx=6)
    tk.Button(lift_frame, text='■  Stop',
              command=lambda: node.send_lift(0.0),
              bg='#7a3c3c', fg='white', relief='flat',
              padx=18, pady=8, font=('Helvetica', 11, 'bold')).pack(side='left', padx=6)
    tk.Button(lift_frame, text='▼  Turun',
              command=lambda: node.send_lift(-1.0),
              bg='#2d4a7a', fg='white', relief='flat',
              padx=18, pady=8, font=('Helvetica', 11, 'bold')).pack(side='left', padx=6)

    # ── Kamera pan (continuous rotation, tombol) + tilt (posisi, slider) ────
    cam_row0 = len(JOINTS) + 5
    tk.Frame(root, bg='#444', height=1).grid(
        row=cam_row0, column=0, columnspan=3, sticky='ew', padx=12, pady=(4, 0))
    tk.Label(root, text='Kamera', font=('Helvetica', 11, 'bold'),
             bg='#2b2b2b', fg='#e0e0e0').grid(
        row=cam_row0 + 1, column=0, columnspan=3, pady=(6, 2))

    pan_frame = tk.Frame(root, bg='#2b2b2b')
    pan_frame.grid(row=cam_row0 + 2, column=0, columnspan=3, pady=(0, 8))

    tk.Button(pan_frame, text='◀  Kiri',
              command=lambda: node.send_pan(-1.0),
              bg='#2d4a7a', fg='white', relief='flat',
              padx=18, pady=8, font=('Helvetica', 11, 'bold')).pack(side='left', padx=6)
    tk.Button(pan_frame, text='■  Stop',
              command=lambda: node.send_pan(0.0),
              bg='#7a3c3c', fg='white', relief='flat',
              padx=18, pady=8, font=('Helvetica', 11, 'bold')).pack(side='left', padx=6)
    tk.Button(pan_frame, text='Kanan  ▶',
              command=lambda: node.send_pan(1.0),
              bg='#2d6a2d', fg='white', relief='flat',
              padx=18, pady=8, font=('Helvetica', 11, 'bold')).pack(side='left', padx=6)

    cam_row0 += 1  # geser baris slider tilt ke bawah tombol pan
    cam_sliders: list[tk.DoubleVar] = []

    def on_cam_change(*_):
        node.send_camera([v.get() for v in cam_sliders])

    for i, (name, lo, hi, home) in enumerate(CAM_JOINTS):
        row = cam_row0 + 2 + i
        tk.Label(root, text=name, width=18, anchor='w', **style).grid(
            row=row, column=0, padx=(12, 4), pady=3)
        var = tk.DoubleVar(value=home)
        cam_sliders.append(var)
        tk.Scale(root, variable=var, from_=lo, to=hi,
                 command=on_cam_change, **slider_style).grid(
            row=row, column=1, pady=3)
        lbl = tk.Label(root, textvariable=var, width=7, anchor='e', **style)
        lbl.grid(row=row, column=2, padx=(4, 12))

    def go_cam_home():
        for v, (_, _, _, h) in zip(cam_sliders, CAM_JOINTS):
            v.set(h)
        on_cam_change()
        node.send_pan(0.0)

    tk.Button(root, text='Kamera Home', command=go_cam_home, **btn_cfg).grid(
        row=cam_row0 + 2 + len(CAM_JOINTS), column=0, columnspan=3, pady=(6, 12))

    root.mainloop()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
