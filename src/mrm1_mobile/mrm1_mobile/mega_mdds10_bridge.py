#!/usr/bin/env python3
"""ROS 2 bridge untuk Arduino Mega + Cytron MDDS10 pada mobile base MRM1.

Arduino menerima perintah ``M <pwm_left> <pwm_right>`` dan mengirim encoder
``E <ticks_left> <ticks_right>`` melalui USB. Node ini menerjemahkan /cmd_vel,
menjalankan watchdog kedua di sisi Jetson, dan menerbitkan /odom + TF.
"""

import math
import threading
import time

import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_srvs.srv import Empty
from tf2_ros import TransformBroadcaster
import serial


def clamp(value, lower, upper):
    return max(lower, min(upper, value))


def quaternion_from_yaw(yaw):
    return 0.0, 0.0, math.sin(yaw * 0.5), math.cos(yaw * 0.5)


class MegaMDDS10Bridge(Node):
    def __init__(self):
        super().__init__('mega_mdds10_bridge')

        self.declare_parameter(
            'port',
            '/dev/serial/by-id/usb-Arduino__www.arduino.cc__0042_950373235353516131A2-if00')
        self.declare_parameter('baudrate', 115200)
        self.declare_parameter('wheel_radius', 0.026059091)
        self.declare_parameter('wheel_base', 0.318)
        # PG36 50:1 encoder 7 PPR dengan quadrature 4x biasanya 1400 tick/output-rev.
        # Wajib dikalibrasi setelah uji jarak lurus -- lihat README/log node.
        self.declare_parameter('encoder_ticks_per_rev', 1400)
        # Firmware MDDS10 accepts PWM in [-255, 255].  Keep a small margin
        # below the electrical maximum while allowing the operator's 1.0 m/s
        # command range to reach the calibrated full-speed command.
        self.declare_parameter('max_pwm', 240)
        self.declare_parameter('linear_scale', 240.0)
        self.declare_parameter('angular_scale', 86.0)
        self.declare_parameter('left_motor_sign', 1)
        self.declare_parameter('right_motor_sign', 1)
        self.declare_parameter('left_encoder_sign', 1)
        self.declare_parameter('right_encoder_sign', 1)
        self.declare_parameter('cmd_vel_timeout', 0.5)
        self.declare_parameter('frame_id', 'odom')
        self.declare_parameter('child_frame_id', 'base_footprint')
        self.declare_parameter('publish_tf', True)

        p = self.get_parameter
        self.port = p('port').value
        self.baudrate = int(p('baudrate').value)
        self.wheel_radius = float(p('wheel_radius').value)
        self.wheel_base = float(p('wheel_base').value)
        self.ticks_per_rev = int(p('encoder_ticks_per_rev').value)
        self.max_pwm = int(p('max_pwm').value)
        self.linear_scale = float(p('linear_scale').value)
        self.angular_scale = float(p('angular_scale').value)
        self.left_motor_sign = int(p('left_motor_sign').value)
        self.right_motor_sign = int(p('right_motor_sign').value)
        self.left_encoder_sign = int(p('left_encoder_sign').value)
        self.right_encoder_sign = int(p('right_encoder_sign').value)
        self.cmd_vel_timeout = float(p('cmd_vel_timeout').value)
        self.frame_id = p('frame_id').value
        self.child_frame_id = p('child_frame_id').value
        self.publish_tf = bool(p('publish_tf').value)

        if self.ticks_per_rev <= 0 or self.wheel_radius <= 0.0 or self.wheel_base <= 0.0:
            raise ValueError('wheel_radius, wheel_base, dan encoder_ticks_per_rev harus > 0')
        self.meters_per_tick = 2.0 * math.pi * self.wheel_radius / self.ticks_per_rev

        self.ser = None
        self.serial_lock = threading.Lock()
        self.running = True
        self.last_command_time = time.monotonic()
        self.last_sent = (None, None)
        self.armed = False

        self.pose_lock = threading.Lock()
        self.x = self.y = self.yaw = 0.0
        self.linear_velocity = self.angular_velocity = 0.0
        self.last_ticks = None
        self.last_encoder_time = None

        self.odom_pub = self.create_publisher(Odometry, '/odom', 20)
        self.tf_broadcaster = TransformBroadcaster(self)
        self.create_subscription(Twist, '/cmd_vel', self.cmd_vel_callback, 20)
        self.create_service(Empty, '~/reset_odometry', self.reset_odometry_callback)
        self.create_timer(0.1, self.watchdog)

        self.connect_serial()
        self.reader_thread = threading.Thread(target=self.serial_reader, daemon=True)
        self.reader_thread.start()
        self.get_logger().info(
            f'Mega bridge ready: {self.port}, ticks/rev={self.ticks_per_rev}, '
            f'meters/tick={self.meters_per_tick:.8f}')
        self.get_logger().warning(
            'encoder_ticks_per_rev=1400 adalah asumsi PG36 50:1 encoder 7PPR. '
            'Kalibrasikan sebelum memakai Nav2.')

    def connect_serial(self):
        while rclpy.ok() and self.running:
            try:
                self.ser = serial.Serial(self.port, self.baudrate, timeout=0.15, write_timeout=0.2)
                # Mega reset saat port dibuka. Firmware dimulai DISARMED; jangan
                # pernah mengaktifkan motor hanya karena node/servis baru hidup.
                time.sleep(1.8)
                self.write_line('D')
                self.write_line('P')
                self.get_logger().info(f'Connected Arduino Mega: {self.port}')
                return
            except Exception as exc:
                self.get_logger().warning(f'Mega belum siap di {self.port}: {exc}')
                time.sleep(2.0)

    def write_line(self, line):
        with self.serial_lock:
            if self.ser is None:
                return False
            try:
                self.ser.write((line + '\n').encode('ascii'))
                return True
            except (serial.SerialException, OSError) as exc:
                self.get_logger().error(f'Serial write gagal: {exc}')
                return False

    def send_motor_pwm(self, left, right, force=False):
        left = int(clamp(left, -self.max_pwm, self.max_pwm))
        right = int(clamp(right, -self.max_pwm, self.max_pwm))
        if force or (left, right) != self.last_sent:
            if self.write_line(f'M {left} {right}'):
                self.last_sent = (left, right)

    def cmd_vel_callback(self, msg):
        # Sama dengan karakter teleop lama: linear/anguler dikonversi langsung
        # menjadi PWM, lalu diclamp. Parameter bisa dituning tanpa upload ulang.
        left = msg.linear.x * self.linear_scale - msg.angular.z * self.angular_scale
        right = msg.linear.x * self.linear_scale + msg.angular.z * self.angular_scale
        left *= self.left_motor_sign
        right *= self.right_motor_sign
        # Arm hanya saat operator benar-benar memberi perintah bergerak.
        # Perintah nol pada awal service tetap membuat motor diam.
        if abs(left) > 0.5 or abs(right) > 0.5:
            if not self.armed:
                if self.write_line('A'):
                    self.armed = True
        self.send_motor_pwm(round(left), round(right), force=True)
        self.last_command_time = time.monotonic()

    def watchdog(self):
        if time.monotonic() - self.last_command_time > self.cmd_vel_timeout:
            self.send_motor_pwm(0, 0)

    def serial_reader(self):
        while self.running and rclpy.ok():
            try:
                raw = self.ser.readline() if self.ser is not None else b''
                if not raw:
                    continue
                line = raw.decode('ascii', errors='ignore').strip()
                if line.startswith('E '):
                    fields = line.split()
                    if len(fields) == 3:
                        self.update_odometry(int(fields[1]), int(fields[2]))
                elif line.startswith('#'):
                    self.get_logger().info(f'Mega: {line[1:].strip()}')
            except (serial.SerialException, OSError) as exc:
                self.get_logger().error(f'Serial read gagal: {exc}')
                self.last_sent = (None, None)
                self.armed = False
                try:
                    if self.ser is not None:
                        self.ser.close()
                except Exception:
                    pass
                self.ser = None
                self.connect_serial()
            except (ValueError, IndexError):
                pass

    def update_odometry(self, left_raw, right_raw):
        now = time.monotonic()
        left = left_raw * self.left_encoder_sign
        right = right_raw * self.right_encoder_sign
        with self.pose_lock:
            if self.last_ticks is None:
                self.last_ticks = (left, right)
                self.last_encoder_time = now
                return
            prev_left, prev_right = self.last_ticks
            dt = max(now - self.last_encoder_time, 1e-4)
            d_left = (left - prev_left) * self.meters_per_tick
            d_right = (right - prev_right) * self.meters_per_tick
            self.last_ticks = (left, right)
            self.last_encoder_time = now

            distance = 0.5 * (d_left + d_right)
            # DIKALIBRASI 2026-10-09: tanda dibalik dari rumus differential-drive
            # standar -- terbukti lewat tes teleop fisik langsung (robot belok
            # kanan) dibanding odometri (sempat baca belok kiri utk gerakan yang
            # sama). Distance TETAP (d_left+d_right), itu sudah benar, jangan
            # diubah -- ini cuma soal arah yaw.
            d_yaw = (d_left - d_right) / self.wheel_base
            middle = self.yaw + 0.5 * d_yaw
            self.x += distance * math.cos(middle)
            self.y += distance * math.sin(middle)
            self.yaw = math.atan2(math.sin(self.yaw + d_yaw), math.cos(self.yaw + d_yaw))
            self.linear_velocity = distance / dt
            self.angular_velocity = d_yaw / dt
            self.publish_odometry_locked()

    def publish_odometry_locked(self):
        stamp = self.get_clock().now().to_msg()
        qx, qy, qz, qw = quaternion_from_yaw(self.yaw)
        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = self.frame_id
        odom.child_frame_id = self.child_frame_id
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation.x = qx
        odom.pose.pose.orientation.y = qy
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw
        odom.twist.twist.linear.x = self.linear_velocity
        odom.twist.twist.angular.z = self.angular_velocity
        odom.pose.covariance[0] = 0.02
        odom.pose.covariance[7] = 0.02
        odom.pose.covariance[35] = 0.10
        odom.twist.covariance[0] = 0.05
        odom.twist.covariance[35] = 0.15
        self.odom_pub.publish(odom)

        if self.publish_tf:
            # DIKALIBRASI 2026-10-12: throttle TF ke 15Hz (sebelumnya di sini)
            # dihapus -- firmware sendiri sudah membatasi rate ke 20Hz
            # (TELEMETRY_PERIOD_MS=50ms), jadi throttle Python itu redundan
            # DAN lebih lambat dari rate /scan lidar real (~28-30Hz). Akibatnya
            # tf2_ros message_filter di slam_toolbox terus menunggu TF yang
            # belum update, antrian penuh, scan di-drop terus-menerus --
            # /map berhenti update meski robot & /scan tetap jalan normal.
            transform = TransformStamped()
            transform.header.stamp = stamp
            transform.header.frame_id = self.frame_id
            transform.child_frame_id = self.child_frame_id
            transform.transform.translation.x = self.x
            transform.transform.translation.y = self.y
            transform.transform.rotation.x = qx
            transform.transform.rotation.y = qy
            transform.transform.rotation.z = qz
            transform.transform.rotation.w = qw
            self.tf_broadcaster.sendTransform(transform)

    def reset_odometry_callback(self, _request, response):
        with self.pose_lock:
            self.x = self.y = self.yaw = 0.0
            self.linear_velocity = self.angular_velocity = 0.0
            self.last_ticks = None
            self.last_encoder_time = None
        self.write_line('Z')
        return response

    def destroy_node(self):
        self.running = False
        self.write_line('D')
        self.armed = False
        try:
            if self.ser is not None:
                self.ser.close()
        except Exception:
            pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = MegaMDDS10Bridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
