#!/usr/bin/env python3
"""Reliable, DDS-free, read-only transport for mobile-base telemetry.

The Jetson side is intentionally only a publisher: this module transports
``/odom``, ``/scan`` and the arm feedback (``/joint_states`` from the OpenRB,
``/lift/steps`` and the last camera tilt servo command) to a workstation over
the encrypted Tailscale path.
There is no command receiver in this module.  Remote driving is a separate,
safety-reviewed phase after telemetry has been proven stable.
"""
from __future__ import annotations

import json
import socket
import struct
import threading
import time
import zlib

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.serialization import deserialize_message, serialize_message
from sensor_msgs.msg import JointState, LaserScan
from std_msgs.msg import Int32, String
from tf2_ros import TransformBroadcaster


MAGIC = b'MRM2'
VERSION = 1
ODOM, SCAN, HEARTBEAT = 1, 2, 3
# Umpan balik lengan (2026-10-21): dibutuhkan arm_ik_node / arm_fk_verifier di laptop.
JOINTS, LIFT, TILT, SOIL = 4, 5, 6, 7
MESSAGE_TYPES = {ODOM: Odometry, SCAN: LaserScan, JOINTS: JointState, LIFT: Int32, TILT: Int32, SOIL: String}
HEADER = struct.Struct('!4sBBQII')  # magic, version, type, sequence, size, crc32
MAX_PACKET_BYTES = 4 * 1024 * 1024


def _read_exact(connection, size):
    output = bytearray()
    while len(output) < size:
        block = connection.recv(size - len(output))
        if not block:
            return None
        output.extend(block)
    return bytes(output)


class TelemetryTcpSender:
    """Dedicated transport thread with latest-sample queues per message type."""

    def __init__(self, hosts, port, logger):
        self.hosts = tuple(dict.fromkeys(str(host) for host in hosts if str(host)))
        if not self.hosts:
            raise ValueError('Minimal satu telemetry_hosts wajib diisi.')
        self.port, self.logger = int(port), logger
        self._latest, self._lock = {}, threading.Lock()
        self._wake, self._stop = threading.Event(), threading.Event()
        self._next_host, self._sequence = 0, 0
        self.sent, self.dropped, self.reconnects = 0, 0, 0
        self._thread = threading.Thread(target=self._run, name='telemetry-tcp', daemon=True)
        self._thread.start()

    def submit(self, kind, message):
        raw = serialize_message(message)
        body = zlib.compress(raw, level=1)
        with self._lock:
            self._sequence += 1
            packet = HEADER.pack(MAGIC, VERSION, kind, self._sequence, len(body),
                                 zlib.crc32(body) & 0xffffffff) + body
            if kind in self._latest:
                self.dropped += 1
            self._latest[kind] = packet
        self._wake.set()

    def heartbeat(self):
        with self._lock:
            self._sequence += 1
            packet = HEADER.pack(MAGIC, VERSION, HEARTBEAT, self._sequence, 0, 0)
            self._latest[HEARTBEAT] = packet
        self._wake.set()

    def _take_next(self):
        with self._lock:
            # Odom is small and freshest timing information; a scan follows
            # immediately after it.  Only newest samples are retained during
            # a reconnect, preventing an old scan backlog from growing.
            for kind in (ODOM, JOINTS, LIFT, TILT, SOIL, SCAN, HEARTBEAT):
                packet = self._latest.pop(kind, None)
                if packet is not None:
                    return kind, packet
        return None, None

    def _connect(self):
        last_error = None
        for offset in range(len(self.hosts)):
            index = (self._next_host + offset) % len(self.hosts)
            try:
                connection = socket.create_connection((self.hosts[index], self.port), timeout=3.0)
                connection.setsockopt(socket.SOL_SOCKET, socket.SO_KEEPALIVE, 1)
                self._next_host = index
                self.reconnects += 1
                self.logger.info(f'Telemetry TCP tersambung ke {self.hosts[index]}:{self.port}.')
                return connection
            except OSError as exc:
                last_error = exc
        if last_error:
            self.logger.warn(f'Telemetry TCP belum tersambung: {last_error}')
        self._next_host = (self._next_host + 1) % len(self.hosts)
        return None

    def _run(self):
        connection = None
        while not self._stop.is_set():
            self._wake.wait(0.25)
            self._wake.clear()
            kind, packet = self._take_next()
            if packet is None:
                continue
            if connection is None:
                connection = self._connect()
                if connection is None:
                    with self._lock:
                        self._latest[kind] = packet
                    time.sleep(0.5)
                    continue
            try:
                connection.sendall(struct.pack('!I', len(packet)) + packet)
                self.sent += 1
            except OSError:
                try:
                    connection.close()
                except OSError:
                    pass
                connection = None
                with self._lock:
                    self._latest[kind] = packet
        if connection is not None:
            connection.close()

    def close(self):
        self._stop.set()
        self._wake.set()
        self._thread.join(timeout=2.0)


class TelemetryTcpSenderNode(Node):
    def __init__(self):
        super().__init__('telemetry_tcp_sender')
        self.declare_parameter('telemetry_hosts', ['100.65.166.116'])
        self.declare_parameter('telemetry_port', 51002)
        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('joint_states_topic', '/joint_states')
        self.declare_parameter('lift_steps_topic', '/lift/steps')
        self.declare_parameter('camera_tilt_topic', '/camera/ds3218/angle')
        self.declare_parameter('soil_topic', '/sensors/soil')
        self.sender = TelemetryTcpSender(self.get_parameter('telemetry_hosts').value,
                                         self.get_parameter('telemetry_port').value,
                                         self.get_logger())
        self.create_subscription(Odometry, self.get_parameter('odom_topic').value,
                                 lambda msg: self.sender.submit(ODOM, msg), 20)
        self.create_subscription(LaserScan, self.get_parameter('scan_topic').value,
                                 lambda msg: self.sender.submit(SCAN, msg),
                                 qos_profile_sensor_data)
        self.create_subscription(JointState, self.get_parameter('joint_states_topic').value,
                                 lambda msg: self.sender.submit(JOINTS, msg), 20)
        self.create_subscription(Int32, self.get_parameter('lift_steps_topic').value,
                                 lambda msg: self.sender.submit(LIFT, msg), 20)
        self.create_subscription(String, self.get_parameter('soil_topic').value,
                                 lambda msg: self.sender.submit(SOIL, msg), 10)
        # Perintah tilt hanya terbit saat berubah: simpan dan kirim ulang tiap
        # detik supaya laptop yang baru tersambung tetap tahu sudut kamera.
        self.last_tilt = None
        self.create_subscription(Int32, self.get_parameter('camera_tilt_topic').value,
                                 self._on_tilt, 10)
        self.create_timer(1.0, self._heartbeat)
        self.get_logger().info('Telemetry read-only aktif: /odom, /scan, /joint_states, /lift/steps, '
                               'tilt kamera dikirim TCP; tanpa perintah motor.')

    def _on_tilt(self, msg):
        self.last_tilt = msg
        self.sender.submit(TILT, msg)

    def _heartbeat(self):
        if self.last_tilt is not None:
            self.sender.submit(TILT, self.last_tilt)
        self.sender.heartbeat()

    def destroy_node(self):
        self.sender.close()
        return super().destroy_node()


class TelemetryTcpReceiverNode(Node):
    def __init__(self):
        super().__init__('telemetry_tcp_receiver')
        self.declare_parameter('listen_host', '0.0.0.0')
        self.declare_parameter('telemetry_port', 51002)
        self.declare_parameter('odom_topic', '/remote/odom')
        self.declare_parameter('scan_topic', '/remote/scan')
        self.declare_parameter('status_topic', '/remote/telemetry_status')
        self.odom_pub = self.create_publisher(Odometry, self.get_parameter('odom_topic').value, 20)
        # The WAN hop is already reliable TCP.  Re-publish scan reliably on
        # the laptop so SLAM/Nav2 and RViz defaults can consume it without a
        # DDS QoS mismatch; this DDS use never leaves the laptop.
        self.scan_pub = self.create_publisher(
            LaserScan, self.get_parameter('scan_topic').value,
            QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE))
        self.status_pub = self.create_publisher(String, self.get_parameter('status_topic').value, 1)
        self.declare_parameter('joint_states_topic', '/remote/arm_joint_states')
        self.declare_parameter('lift_steps_topic', '/remote/lift/steps')
        self.declare_parameter('camera_tilt_topic', '/remote/camera/ds3218/angle')
        self.declare_parameter('soil_topic', '/remote/sensors/soil')
        self.extra_pubs = {
            SOIL: self.create_publisher(String, self.get_parameter('soil_topic').value, 10),
            JOINTS: self.create_publisher(JointState, self.get_parameter('joint_states_topic').value, 20),
            LIFT: self.create_publisher(Int32, self.get_parameter('lift_steps_topic').value, 20),
            TILT: self.create_publisher(Int32, self.get_parameter('camera_tilt_topic').value, 10),
        }
        self._latest, self._lock = {}, threading.Lock()
        self.received, self.invalid, self.last_rx = 0, 0, 0.0
        self._stop = threading.Event()
        self._server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self._server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._server.bind((self.get_parameter('listen_host').value,
                           int(self.get_parameter('telemetry_port').value)))
        self._server.listen(2)
        self._server.settimeout(0.5)
        self._thread = threading.Thread(target=self._accept_loop, name='telemetry-listener', daemon=True)
        self._thread.start()
        self.create_timer(0.01, self._publish_latest)
        self.create_timer(1.0, self._publish_status)
        self.get_logger().info(f'Menunggu telemetry TCP pada port {self.get_parameter("telemetry_port").value}.')

    def _accept_loop(self):
        while not self._stop.is_set():
            try:
                connection, address = self._server.accept()
            except socket.timeout:
                continue
            except OSError:
                return
            self.get_logger().info(f'Pengirim telemetry tersambung dari {address[0]}.')
            with connection:
                connection.settimeout(3.0)
                while not self._stop.is_set():
                    try:
                        raw_size = _read_exact(connection, 4)
                        if raw_size is None:
                            break
                        size = struct.unpack('!I', raw_size)[0]
                        if size < HEADER.size or size > MAX_PACKET_BYTES:
                            self.invalid += 1
                            break
                        packet = _read_exact(connection, size)
                        if packet is None:
                            break
                        self._decode(packet)
                    except (OSError, ValueError, zlib.error):
                        self.invalid += 1
                        break

    def _decode(self, packet):
        magic, version, kind, _sequence, body_size, crc = HEADER.unpack_from(packet)
        body = packet[HEADER.size:]
        if magic != MAGIC or version != VERSION or body_size != len(body):
            self.invalid += 1
            return
        if kind == HEARTBEAT and not body:
            self.last_rx = time.monotonic()
            return
        if kind not in MESSAGE_TYPES or zlib.crc32(body) & 0xffffffff != crc:
            self.invalid += 1
            return
        message = deserialize_message(zlib.decompress(body), MESSAGE_TYPES[kind])
        with self._lock:
            self._latest[kind] = message
        self.received += 1
        self.last_rx = time.monotonic()

    def _publish_latest(self):
        with self._lock:
            odom = self._latest.pop(ODOM, None)
            scan = self._latest.pop(SCAN, None)
            extra = [(kind, self._latest.pop(kind)) for kind in self.extra_pubs if kind in self._latest]
        for kind, message in extra:
            self.extra_pubs[kind].publish(message)
        if odom is not None:
            self.odom_pub.publish(odom)
        if scan is not None:
            self.scan_pub.publish(scan)

    def _publish_status(self):
        message = String()
        message.data = json.dumps({
            'connected': bool(self.last_rx and time.monotonic() - self.last_rx < 3.0),
            'age_s': round(time.monotonic() - self.last_rx, 3) if self.last_rx else None,
            'received': self.received,
            'invalid': self.invalid,
        })
        self.status_pub.publish(message)

    def destroy_node(self):
        self._stop.set()
        self._server.close()
        self._thread.join(timeout=2.0)
        return super().destroy_node()


class RemoteOdomTfBroadcaster(Node):
    """Re-publish the remote odometry pose as a local TF transform.

    The remote sender never forwards ``/tf`` wholesale: doing so can create
    loops with local visualization and mapping nodes.  The odometry message
    is the single authoritative dynamic transform needed at this stage.
    """

    def __init__(self):
        super().__init__('remote_odom_tf_broadcaster')
        self.declare_parameter('odom_topic', '/remote/odom')
        self.broadcaster = TransformBroadcaster(self)
        self.create_subscription(Odometry, self.get_parameter('odom_topic').value,
                                 self._on_odom, 20)
        self.get_logger().info('Menerbitkan TF odom -> base_footprint dari telemetry TCP.')

    def _on_odom(self, message):
        if not message.header.frame_id or not message.child_frame_id:
            self.get_logger().warn('Odometri tanpa frame_id/child_frame_id diabaikan.',
                                   throttle_duration_sec=5.0)
            return
        transform = TransformStamped()
        transform.header = message.header
        transform.child_frame_id = message.child_frame_id
        transform.transform.translation.x = message.pose.pose.position.x
        transform.transform.translation.y = message.pose.pose.position.y
        transform.transform.translation.z = message.pose.pose.position.z
        transform.transform.rotation = message.pose.pose.orientation
        self.broadcaster.sendTransform(transform)


def sender_main():
    rclpy.init()
    node = TelemetryTcpSenderNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def receiver_main():
    rclpy.init()
    node = TelemetryTcpReceiverNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def odom_tf_main():
    rclpy.init()
    node = RemoteOdomTfBroadcaster()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

