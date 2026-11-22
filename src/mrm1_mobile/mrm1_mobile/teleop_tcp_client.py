#!/usr/bin/env python3
"""Jetson-side watchdog for the reverse TCP teleop channel.

This is intentionally a *client* which connects outbound to the operator
laptop.  It publishes only to the local ``/cmd_vel`` topic after a matching
token and explicit ARM message; it never exposes ROS/DDS over the network.
"""
from __future__ import annotations

import json
import os
import socket
import threading
import time
from math import isfinite

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import Bool


MAX_LINE = 1024


class TeleopTcpClient(Node):
    def __init__(self):
        super().__init__('teleop_tcp_client')
        self.declare_parameter('teleop_hosts', ['100.65.166.116'])
        self.declare_parameter('teleop_port', 51003)
        self.declare_parameter('teleop_token', '')
        self.declare_parameter('command_timeout', 0.5)
        self.declare_parameter('max_linear', 1.00)
        self.declare_parameter('max_angular', 2.80)
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        # Saluran Nav2 terjaga (docs/saluran_perintah_terjaga.md): perintah dari /auto/guarded_cmd diteruskan HANYA bila operator manual tidak ARMED
        # dan perintahnya segar. Perintah manual selalu menang. Matikan dengan auto_enabled:=false.
        self.declare_parameter('auto_enabled', True)
        self.declare_parameter('auto_cmd_topic', '/auto/guarded_cmd')
        self.declare_parameter('auto_timeout', 0.3)

        token_param = str(self.get_parameter('teleop_token').value or '')
        self.token = token_param or os.getenv('MRM1_TELEOP_TOKEN', '')
        self.hosts = tuple(dict.fromkeys(str(item) for item in self.get_parameter('teleop_hosts').value if str(item)))
        self.port = int(self.get_parameter('teleop_port').value)
        self.timeout = max(0.10, float(self.get_parameter('command_timeout').value))
        self.max_linear = abs(float(self.get_parameter('max_linear').value))
        self.max_angular = abs(float(self.get_parameter('max_angular').value))
        self.pub = self.create_publisher(Twist, self.get_parameter('cmd_vel_topic').value, 10)
        self.auto_enabled = bool(self.get_parameter('auto_enabled').value)
        self.auto_timeout = max(0.1, float(self.get_parameter('auto_timeout').value))
        self._auto = None                      # (linear, angular, monotonic) perintah terjaga terakhir
        self._last_manual_flag = 0.0
        self.pub_manual = self.create_publisher(Bool, '/auto/manual_active', 10)
        if self.auto_enabled:
            self.create_subscription(Twist, self.get_parameter('auto_cmd_topic').value, self._on_auto, 10)
        self._stop = threading.Event()
        self._lock = threading.Lock()
        self._send_lock = threading.Lock()
        self._armed = False
        # None means an armed but stationary operator session.  The watchdog
        # is for an interrupted *motion* stream, not for a person taking a
        # moment to choose an arrow button after pressing ARM.
        self._last_command = None
        self._last_status = 0.0
        self._connection: socket.socket | None = None
        self._last_zero = 0.0

        if not self.hosts:
            raise ValueError('teleop_hosts wajib berisi alamat laptop.')
        if len(self.token) < 24 or self.token == 'CHANGE_ME':
            self.get_logger().error('MRM1_TELEOP_TOKEN belum aman; client teleop dikunci dan hanya menerbitkan nol.')
        self._zero(force=True)
        self.create_timer(0.05, self._watchdog)
        self._thread = threading.Thread(target=self._run, name='teleop-tcp-client', daemon=True)
        self._thread.start()
        self.get_logger().info('Teleop TCP edge aktif: default DISARMED, timeout dan batas kecepatan diberlakukan lokal.')

    @staticmethod
    def _encode(payload: dict) -> bytes:
        return (json.dumps(payload, separators=(',', ':')) + '\n').encode('utf-8')

    @staticmethod
    def _read_line(connection: socket.socket) -> bytes | None:
        output = bytearray()
        while len(output) < MAX_LINE:
            block = connection.recv(1)
            if not block:
                return None
            if block == b'\n':
                return bytes(output)
            output.extend(block)
        raise ValueError('baris TCP terlalu panjang')

    def _publish(self, linear: float, angular: float) -> None:
        message = Twist()
        message.linear.x = linear
        message.angular.z = angular
        self.pub.publish(message)

    def _zero(self, force: bool = False) -> None:
        now = time.monotonic()
        if force or now - self._last_zero > 0.08:
            self._publish(0.0, 0.0)
            self._last_zero = now

    def _set_armed(self, armed: bool, reason: str = '') -> None:
        with self._lock:
            changed = self._armed != armed
            self._armed = armed
            self._last_command = None
        if not armed:
            self._zero(force=True)
        if changed and not armed and reason == 'timeout perintah':
            # Beri tahu laptop agar UI tidak tetap "ARMED" padahal di sini
            # semua perintah ditolak; operator cukup menekan Aktifkan lagi.
            self._send({'type': 'disarmed', 'reason': reason})
        if changed:
            self.get_logger().info(f'Teleop TCP {"ARMED" if armed else "DISARMED"}{": " + reason if reason else ""}')

    def _on_auto(self, msg: Twist) -> None:
        linear, angular = float(msg.linear.x), float(msg.angular.z)
        if not (isfinite(linear) and isfinite(angular)):
            return
        linear = max(-self.max_linear, min(self.max_linear, linear))
        angular = max(-self.max_angular, min(self.max_angular, angular))
        with self._lock:
            self._auto = (linear, angular, time.monotonic())

    def _watchdog(self) -> None:
        now = time.monotonic()
        with self._lock:
            moving = self._armed and self._last_command is not None
            expired = moving and now - self._last_command > self.timeout
            manual_armed = self._armed
            auto = self._auto
        if now - self._last_manual_flag > 0.2:          # penjaga harus tahu operator manual aktif (lalu ia DISARM sendiri)
            self.pub_manual.publish(Bool(data=manual_armed))
            self._last_manual_flag = now
        if expired:
            # Fail closed: a late/recovered packet does not make a still-held
            # browser button start the robot again. Operator must re-arm.
            self._set_armed(False, 'timeout perintah')
        elif not manual_armed and auto is not None and now - auto[2] <= self.auto_timeout:
            self._publish(auto[0], auto[1])             # perintah terjaga segar dan tidak ada operator manual
        elif not moving:
            # Hanya isi nol saat diam/DISARMED. Dulu nol dikirim juga saat
            # bergerak, sehingga /cmd_vel berselang-seling gerak/nol dan
            # motor tidak pernah jalan.
            self._zero()

    def _connect(self) -> socket.socket | None:
        if len(self.token) < 24 or self.token == 'CHANGE_ME':
            time.sleep(2.0)
            return None
        for host in self.hosts:
            try:
                connection = socket.create_connection((host, self.port), timeout=3.0)
                connection.setsockopt(socket.SOL_SOCKET, socket.SO_KEEPALIVE, 1)
                # Deteksi lawan putus/stale (mis. gateway laptop di-restart): probe tiap 2 s setelah 5 s diam, 3 kali gagal = putus.
                for _opt, _val in (('TCP_KEEPIDLE', 5), ('TCP_KEEPINTVL', 2), ('TCP_KEEPCNT', 3)):
                    if hasattr(socket, _opt):
                        connection.setsockopt(socket.IPPROTO_TCP, getattr(socket, _opt), _val)
                # Do not tear down a healthy, idle operator channel. The
                # independent command watchdog still stops the base whenever
                # an armed hold command goes stale.
                connection.settimeout(None)
                connection.sendall(self._encode({'type': 'hello', 'token': self.token, 'role': 'jetson'}))
                self.get_logger().info(f'Tersambung ke server teleop laptop {host}:{self.port}.')
                return connection
            except OSError as exc:
                self.get_logger().warn(f'Teleop TCP belum tersambung ke {host}:{self.port}: {exc}')
        return None

    def _send(self, payload: dict) -> None:
        with self._lock:
            connection = self._connection
        if connection is None:
            return
        try:
            with self._send_lock:
                connection.sendall(self._encode(payload))
        except OSError:
            pass

    def _status(self, connection: socket.socket) -> None:
        now = time.monotonic()
        if now - self._last_status < 1.0:
            return
        with self._lock:
            armed = self._armed
        with self._send_lock:
            connection.sendall(self._encode({'type': 'status', 'armed': armed}))
        self._last_status = now

    def _handle(self, payload: dict) -> None:
        kind = payload.get('type') if isinstance(payload, dict) else ''
        if kind == 'arm':
            self._set_armed(True)
            return
        if kind == 'disarm':
            self._set_armed(False, str(payload.get('reason', 'operator')))
            return
        if kind != 'cmd':
            return
        try:
            linear, angular = float(payload.get('linear', 0.0)), float(payload.get('angular', 0.0))
        except (TypeError, ValueError):
            return
        if not isfinite(linear) or not isfinite(angular):
            return
        with self._lock:
            armed = self._armed
        if not armed:
            self._zero(force=True)
            return
        linear = max(-self.max_linear, min(self.max_linear, linear))
        angular = max(-self.max_angular, min(self.max_angular, angular))
        self._publish(linear, angular)
        with self._lock:
            # A released button sends an explicit zero.  Keep the operator
            # session armed but no longer treat it as ongoing motion.
            self._last_command = (time.monotonic()
                                  if abs(linear) > 1e-6 or abs(angular) > 1e-6
                                  else None)

    def _run(self) -> None:
        while rclpy.ok() and not self._stop.is_set():
            connection = self._connect()
            if connection is None:
                self._set_armed(False, 'server laptop belum tersedia')
                continue
            with self._lock:
                self._connection = connection
            self._set_armed(False, 'koneksi baru')
            try:
                while rclpy.ok() and not self._stop.is_set():
                    self._status(connection)
                    raw = self._read_line(connection)
                    if raw is None:
                        break
                    self._handle(json.loads(raw.decode('utf-8')))
            except (OSError, ValueError, UnicodeDecodeError, json.JSONDecodeError) as exc:
                if not self._stop.is_set():
                    self.get_logger().warn(f'Koneksi teleop TCP putus: {exc}')
            finally:
                self._set_armed(False, 'koneksi terputus')
                with self._lock:
                    self._connection = None
                try:
                    connection.close()
                except OSError:
                    pass
                if not self._stop.is_set():
                    time.sleep(0.5)

    def destroy_node(self):
        self._set_armed(False, 'node dihentikan')
        self._stop.set()
        with self._lock:
            connection = self._connection
        if connection is not None:
            try:
                connection.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            try:
                connection.close()
            except OSError:
                pass
        self._thread.join(timeout=2.0)
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = TeleopTcpClient()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
