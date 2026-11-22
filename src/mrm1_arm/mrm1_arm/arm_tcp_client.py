#!/usr/bin/env python3
"""Jetson endpoint of the guarded laptop-to-arm reverse TCP channel."""
from __future__ import annotations
import json, os, socket, threading, time
from math import isfinite
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

LIMITS = {'pan_joint': (-0.49, 0.53), 'shoulder_joint': (-1.79, 0.35),
          'elbow_joint': (-0.08, 3.30), 'wrist_joint': (-1.87, 1.87),
          'gripper_joint': (0.0, 1.396), 'lift_joint': (-1.0, 1.0),
          'arm_reboot': (0.0, 1.0)}  # tombol Restart Arm: reboot servo error di firmware

class ArmTcpClient(Node):
    def __init__(self):
        super().__init__('arm_tcp_client')
        self.declare_parameter('arm_hosts', ['100.65.166.116']); self.declare_parameter('arm_port', 51004)
        self.declare_parameter('arm_token', ''); self.declare_parameter('command_topic', '/arm/joint_command')
        self.hosts = tuple(str(x) for x in self.get_parameter('arm_hosts').value if str(x))
        self.port = int(self.get_parameter('arm_port').value)
        self.token = str(self.get_parameter('arm_token').value or os.getenv('MRM1_ARM_TOKEN', ''))
        self.pub = self.create_publisher(JointState, self.get_parameter('command_topic').value, 10)
        self.lock, self.stop, self.armed = threading.Lock(), threading.Event(), False
        self.thread = threading.Thread(target=self._run, daemon=True, name='mrm1-arm-tcp'); self.thread.start()
        self.get_logger().info('Arm TCP client aktif: default DISARMED; batas joint diperiksa di Jetson.')

    @staticmethod
    def _packet(data): return (json.dumps(data, separators=(',', ':')) + '\n').encode()
    @staticmethod
    def _line(connection):
        data = bytearray()
        while len(data) < 2048:
            value = connection.recv(1)
            if not value: return None
            if value == b'\n': return bytes(data)
            data.extend(value)
        raise ValueError('frame terlalu besar')
    def _set_armed(self, value):
        with self.lock: self.armed = value
    def _valid(self, names, values):
        if not isinstance(names, list) or not isinstance(values, list) or len(names) != len(values) or not names: return None
        output = []
        for name, value in zip(names, values):
            try: value = float(value)
            except (ValueError, TypeError): return None
            if name not in LIMITS or not isfinite(value) or not LIMITS[name][0] <= value <= LIMITS[name][1]: return None
            output.append(value)
        return output
    def _connect(self):
        if len(self.token) < 24 or not self.hosts:
            self.get_logger().error('MRM1_ARM_TOKEN/arm_hosts belum valid; arm TCP tetap dikunci.'); time.sleep(3); return None
        for host in self.hosts:
            try:
                connection = socket.create_connection((host, self.port), timeout=3)
                connection.setsockopt(socket.SOL_SOCKET, socket.SO_KEEPALIVE, 1)
                # Deteksi lawan putus/stale (mis. gateway laptop di-restart): probe tiap 2 s setelah 5 s diam, 3 kali gagal = putus.
                for _opt, _val in (('TCP_KEEPIDLE', 5), ('TCP_KEEPINTVL', 2), ('TCP_KEEPCNT', 3)):
                    if hasattr(socket, _opt):
                        connection.setsockopt(socket.IPPROTO_TCP, getattr(socket, _opt), _val)
                # The server normally sends nothing while an operator is
                # observing the arm. Keep this session open until either
                # side explicitly closes it; do not treat idle as failure.
                connection.settimeout(None)
                connection.sendall(self._packet({'type':'hello','role':'arm','token':self.token})); return connection
            except OSError: pass
        time.sleep(1); return None
    def _run(self):
        while rclpy.ok() and not self.stop.is_set():
            connection = self._connect()
            if connection is None: continue
            self._set_armed(False)
            try:
                while rclpy.ok() and not self.stop.is_set():
                    raw = self._line(connection)
                    if raw is None: break
                    data = json.loads(raw.decode()); kind = data.get('type') if isinstance(data, dict) else ''
                    if kind == 'arm': self._set_armed(True); connection.sendall(self._packet({'type':'status','armed':True}))
                    elif kind == 'disarm': self._set_armed(False); connection.sendall(self._packet({'type':'status','armed':False}))
                    elif kind == 'joint':
                        with self.lock: armed = self.armed
                        values = self._valid(data.get('name'), data.get('position'))
                        if armed and values is not None:
                            message = JointState(); message.name = list(data['name']); message.position = values; message.header.stamp = self.get_clock().now().to_msg(); self.pub.publish(message)
            except (OSError, ValueError, UnicodeDecodeError, json.JSONDecodeError): pass
            finally:
                self._set_armed(False)
                try: connection.close()
                except OSError: pass
    def destroy_node(self):
        self.stop.set(); self._set_armed(False); self.thread.join(timeout=2); return super().destroy_node()

def main(args=None):
    rclpy.init(args=args); node = ArmTcpClient()
    try: rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally: node.destroy_node(); rclpy.shutdown()
