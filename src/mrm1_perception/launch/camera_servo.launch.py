"""Servo pan-tilt kamera MRM1 (ESP32, serial terpisah dari OpenRB arm).

  ros2 launch mrm1_perception camera_servo.launch.py mode:=simulasi
  ros2 launch mrm1_perception camera_servo.launch.py mode:=real serial_port:=/dev/ttyUSB0
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    mode = LaunchConfiguration('mode')
    is_simulasi = IfCondition(PythonExpression(["'", mode, "' == 'simulasi'"]))
    is_real = IfCondition(PythonExpression(["'", mode, "' == 'real'"]))

    fake_servo = Node(
        package='mrm1_perception', executable='fake_camera_servo',
        name='fake_camera_servo', output='screen',
        condition=is_simulasi,
    )

    real_servo = Node(
        package='mrm1_perception', executable='esp32_servo_bridge',
        name='esp32_servo_bridge', output='screen',
        parameters=[{'serial_port': LaunchConfiguration('serial_port')}],
        condition=is_real,
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'mode', default_value='simulasi',
            description="'simulasi' (tanpa ESP32) atau 'real' (hardware asli)"),
        DeclareLaunchArgument(
            'serial_port', default_value='/dev/ttyUSB0',
            description='[mode=real] serial port ESP32 (cek: ls /dev/ttyUSB* atau /dev/serial/by-id/)'),
        fake_servo,
        real_servo,
    ])
