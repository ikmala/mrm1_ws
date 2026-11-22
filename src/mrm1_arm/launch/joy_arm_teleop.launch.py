#!/usr/bin/env python3
"""
Launch: joystick (Bluetooth) untuk teleop LENGAN SAJA -- pelengkap bringup
mobile (yang urus base). Cuma joy_node + arm_joy_teleop. TIDAK sentuh
cmd_vel/odom_bridge/nav2 -- aman dijalankan di terminal terpisah SETELAH
bringup mobile sudah jalan.

Kontrol (penamaan gaya PS, lihat docstring arm_joy_teleop.py utk detail):
  Tahan L1 + stick kanan  -> shoulder (atas=turun, bawah=naik) / pan (kiri/kanan)
  Tahan L1 + stick kiri   -> elbow (atas=naik, bawah=turun) / wrist (kiri=naik, kanan=turun)
  Kotak / X (silang)      -> gripper nutup / buka (selalu aktif)
  Segitiga / Bulat        -> lift naik / turun (selalu aktif)
  D-pad atas-bawah/kiri-kanan -> kamera tilt / pan (selalu aktif)

Base (node teleop terpisah) pakai gate R1 -- beda tombol dari L1 di sini,
jadi base & lengan nggak akan pernah aktif bareng.

Index tombol/axis di bawah hasil kalibrasi controller "Gamepad" generik.
Kalau ganti controller lain, kalibrasi ulang dengan `ros2 topic echo /joy`,
lalu override lewat argumen launch di bawah (jangan edit source utk tes cepat).
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    joy_node = Node(
        package='joy',
        executable='joy_node',
        name='joy_node',
        output='screen',
    )

    arm_joy_teleop = Node(
        package='mrm1_arm',
        executable='arm_joy_teleop',
        name='arm_joy_teleop',
        output='screen',
        parameters=[{
            'mode_button': LaunchConfiguration('mode_button'),
            'axis_shoulder': LaunchConfiguration('axis_shoulder'),
            'axis_pan': LaunchConfiguration('axis_pan'),
            'axis_elbow': LaunchConfiguration('axis_elbow'),
            'axis_wrist': LaunchConfiguration('axis_wrist'),
            'axis_camera_tilt': LaunchConfiguration('axis_camera_tilt'),
            'axis_camera_pan': LaunchConfiguration('axis_camera_pan'),
            'btn_grip_close': LaunchConfiguration('btn_grip_close'),
            'btn_grip_open': LaunchConfiguration('btn_grip_open'),
            'btn_lift_up': LaunchConfiguration('btn_lift_up'),
            'btn_lift_down': LaunchConfiguration('btn_lift_down'),
        }],
    )

    return LaunchDescription([
        DeclareLaunchArgument('mode_button', default_value='6',
                              description='L1 -- tombol tahan supaya stick aktif ke lengan'),
        DeclareLaunchArgument('axis_shoulder', default_value='3',
                              description='Stick KANAN vertikal (atas=turun, bawah=naik)'),
        DeclareLaunchArgument('axis_pan', default_value='2',
                              description='Stick KANAN horizontal'),
        DeclareLaunchArgument('axis_elbow', default_value='1',
                              description='Stick KIRI vertikal (atas=naik, bawah=turun)'),
        DeclareLaunchArgument('axis_wrist', default_value='0',
                              description='Stick KIRI horizontal (kiri=naik, kanan=turun)'),
        DeclareLaunchArgument('axis_camera_tilt', default_value='7',
                              description='D-pad vertikal -- kamera tilt (posisi, diakumulasi)'),
        DeclareLaunchArgument('axis_camera_pan', default_value='6',
                              description='D-pad horizontal -- kamera pan (mentah)'),
        DeclareLaunchArgument('btn_grip_close', default_value='3',
                              description='Kotak -- gripper nutup (selalu aktif)'),
        DeclareLaunchArgument('btn_grip_open', default_value='0',
                              description='X/silang -- gripper buka (selalu aktif)'),
        DeclareLaunchArgument('btn_lift_up', default_value='4',
                              description='Segitiga -- lift naik (selalu aktif)'),
        DeclareLaunchArgument('btn_lift_down', default_value='1',
                              description='Bulat -- lift turun (selalu aktif)'),
        joy_node,
        arm_joy_teleop,
    ])
