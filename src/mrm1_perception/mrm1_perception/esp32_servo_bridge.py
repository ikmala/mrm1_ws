#!/usr/bin/env python3
"""Jembatan ROS2 <-> ESP32 servo pan/tilt kamera.

ESP32 TIDAK pakai micro-ROS -- firmware-nya protokol teks polos lewat USB-serial
(lihat mrm1_firmware untuk kode ESP32): kirim "ds04 <-100..100>\\n" atau
"ds3218 <0..180>\\n", ESP32 balas satu baris teks "OK ..." / "ERR ...". Node
ini cuma nerjemahkan topic ROS jadi baris serial itu, tidak lebih.

Servo mana yang pegang axis PAN (kiri-kanan) vs TILT (atas-bawah) ditentukan
di label dashboard (main.jsx), BUKAN di sini -- protokol/topic dinamai sesuai
nama servo asli (ds04/ds3218).

Topics:
  /camera/ds04/speed   std_msgs/Int32  -> kecepatan DS04 (-100..100, continuous
                                           rotation; 0 = berhenti, TIDAK menahan
                                           posisi seperti servo biasa)
  /camera/ds3218/angle std_msgs/Int32  -> target sudut DS3218MG (0..180 derajat)
  /camera/servo_status std_msgs/String <- balasan command "status" tiap 2 detik
"""
import threading

import rclpy
import serial
from rclpy.node import Node
from std_msgs.msg import Int32, String

DEFAULT_SERIAL_PORT = (
    '/dev/serial/by-id/usb-FTDI_FT232R_USB_UART_A5069RR4-if00-port0'
)
DEFAULT_BAUD = 115200
# Tilt (DS3218MG) "home" = tengah-tengah rentang 0-180 derajat. Pan (DS04-NFC)
# continuous rotation TIDAK punya posisi absolut -- "home" buat dia cuma
# berarti dipastikan berhenti (speed 0), bukan reset ke sudut tertentu.
HOME_TILT_ANGLE = 90


class Esp32ServoBridge(Node):
    def __init__(self):
        super().__init__('esp32_servo_bridge')
        self.declare_parameter('serial_port', DEFAULT_SERIAL_PORT)
        self.declare_parameter('baud', DEFAULT_BAUD)
        port = self.get_parameter('serial_port').get_parameter_value().string_value
        baud = self.get_parameter('baud').get_parameter_value().integer_value

        self._lock = threading.Lock()
        self.ser = serial.Serial(port, baud, timeout=1)
        # ESP32 reset sendiri saat port USB-serial dibuka (DTR toggle) -- kasih
        # waktu bootloader ROM + sketch setup() selesai sebelum kirim command
        # pertama, supaya tidak ketimpa noise boot (beda baudrate ROM vs sketch).
        self.create_timer(3.5, self._ready_once)
        self._ready = False

        self.create_subscription(Int32, '/camera/ds04/speed', self._on_ds04, 10)
        self.create_subscription(Int32, '/camera/ds3218/angle', self._on_ds3218, 10)
        self.status_pub = self.create_publisher(String, '/camera/servo_status', 10)
        self.get_logger().info(f'[servo] Terhubung ke ESP32 di {port} @ {baud}bps')

    def _ready_once(self):
        if self._ready:
            return
        self._ready = True
        with self._lock:
            self.ser.reset_input_buffer()
        self.create_timer(2.0, self._poll_status)
        self.get_logger().info('[servo] ESP32 siap menerima command')
        self._go_home()

    def _go_home(self):
        # Setiap servis servo dinyalakan, Tilt direposisi ke tengah (home) dan
        # Pan dipastikan berhenti -- supaya posisi selalu dimulai dari kondisi
        # yang sama/diketahui, bukan posisi terakhir sebelum servis dimatikan.
        tilt_response = self._send(f'ds3218 {HOME_TILT_ANGLE}')
        self.get_logger().info(f'[servo] Home tilt -> ds3218 {HOME_TILT_ANGLE} -> {tilt_response or "(tidak ada balasan)"}')
        pan_response = self._send('ds04 0')
        self.get_logger().info(f'[servo] Home pan (berhenti) -> ds04 0 -> {pan_response or "(tidak ada balasan)"}')

    def _send(self, line):
        with self._lock:
            self.ser.reset_input_buffer()
            self.ser.write((line + '\n').encode())
            self.ser.flush()
            response = self.ser.readline().decode(errors='replace').strip()
        return response

    def _on_ds04(self, msg):
        if not self._ready:
            return
        speed = max(-100, min(100, int(msg.data)))
        response = self._send(f'ds04 {speed}')
        self.get_logger().info(f'[servo] ds04 {speed} -> {response or "(tidak ada balasan)"}')

    def _on_ds3218(self, msg):
        if not self._ready:
            return
        angle = max(0, min(180, int(msg.data)))
        response = self._send(f'ds3218 {angle}')
        self.get_logger().info(f'[servo] ds3218 {angle} -> {response or "(tidak ada balasan)"}')

    def _poll_status(self):
        try:
            response = self._send('status')
            message = String()
            message.data = response
            self.status_pub.publish(message)
        except Exception as error:
            self.get_logger().warning(f'[servo] Gagal baca status: {error}')

    def destroy_node(self):
        try:
            # DS04 continuous rotation TIDAK menahan posisi -- paksa berhenti
            # saat node mati supaya servo tidak terus berputar tanpa kendali.
            self._send('ds04 0')
            self.ser.close()
        except Exception:
            pass
        super().destroy_node()


def main():
    rclpy.init()
    node = Esp32ServoBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
