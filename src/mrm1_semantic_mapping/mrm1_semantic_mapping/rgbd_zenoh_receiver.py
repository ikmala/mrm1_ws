#!/usr/bin/env python3
"""Receive RGB-D from the Jetson over Zenoh and publish it only on this laptop.

Payload (protokol RGD2 atau RGD3, lihat zed2i_rgbd_publisher.RgbdZenohSender): RGB
resolusi penuh dalam JPEG + depth terdesimasi zlib uint16 mm.  RGD3 = RGD2 + satu
double di ujung header (pitch IMU kamera, derajat; NaN bila tidak ada).  Paket yang
ditolak SELALU menghasilkan peringatan beralasan (dulu dibuang diam-diam: pengirim
Jetson naik ke RGD3 sementara penerima laptop RGD2, dan tidak ada gambar tanpa jejak).

Topik lama /semantic_transport/{rgb,depth,camera_info} tetap berukuran sama
dengan depth agar node SAM/semantic tidak berubah.  RGB resolusi penuh
diterbitkan di /semantic_transport/rgb_full hanya bila ada subscriber; tanpa
subscriber JPEG didekode langsung dalam mode reduced (jauh lebih ringan).
"""
import json
import struct
import threading
import zlib

import cv2
import numpy as np
import rclpy
import zenoh
from builtin_interfaces.msg import Time
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image


MAGIC_V2, MAGIC_V3 = b'RGD2', b'RGD3'
META_V2 = struct.Struct('!4sIIHHHHddddIIBB')
META_V3 = struct.Struct('!4sIIHHHHddddIIBBd')          # RGD2 + pitch_deg
META_BY_MAGIC = {MAGIC_V2: META_V2, MAGIC_V3: META_V3}
MAGIC, META = MAGIC_V2, META_V2                         # nama lama tetap ada (kompatibilitas)
CODEC_ZLIB, CODEC_JPEG = 0, 1
REDUCED_FLAGS = {2: cv2.IMREAD_REDUCED_COLOR_2, 4: cv2.IMREAD_REDUCED_COLOR_4,
                 8: cv2.IMREAD_REDUCED_COLOR_8}


class PayloadError(ValueError):
    """Paket RGB-D ditolak; pesannya menyebut alasannya."""


def parse_header(payload):
    """Urai header paket.  Kembalikan (dict, ukuran_header).  Melempar PayloadError beralasan bila paket tidak sah."""
    if len(payload) < 4:
        raise PayloadError(f'paket terlalu pendek ({len(payload)} byte)')
    magic = bytes(payload[:4])
    meta = META_BY_MAGIC.get(magic)
    if meta is None:
        raise PayloadError(f'protokol tidak dikenal {magic!r} (didukung: RGD2, RGD3); perbarui penerima atau pengirim')
    if len(payload) < meta.size:
        raise PayloadError(f'header terpotong ({len(payload)} < {meta.size} byte)')
    fields = meta.unpack_from(payload)
    (_, sec, nanosec, rgb_w, rgb_h, depth_w, depth_h, fx, fy, cx, cy, rgb_len, depth_len, codec, depth_factor) = fields[:15]
    if meta.size + rgb_len + depth_len != len(payload):
        raise PayloadError(f'panjang paket tidak cocok: header menyatakan {meta.size + rgb_len + depth_len} byte, diterima {len(payload)}')
    if not depth_factor:
        raise PayloadError('depth_factor nol')
    return dict(magic=magic, sec=sec, nanosec=nanosec, rgb_w=rgb_w, rgb_h=rgb_h, depth_w=depth_w, depth_h=depth_h, fx=fx, fy=fy, cx=cx, cy=cy,
                rgb_len=rgb_len, depth_len=depth_len, codec=codec, depth_factor=depth_factor,
                pitch_deg=fields[15] if len(fields) > 15 else float('nan')), meta.size


def decode_payload(payload, want_full=False):
    """Paket -> (bgr, depth_m float32, full_bgr atau None, header dict).  Melempar PayloadError/ValueError beralasan."""
    h, start = parse_header(payload)
    rgb_blob = payload[start:start + h['rgb_len']]
    depth_raw = zlib.decompress(payload[start + h['rgb_len']:])
    if len(depth_raw) != h['depth_w'] * h['depth_h'] * 2:
        raise PayloadError(f"ukuran depth tidak cocok: {len(depth_raw)} byte, seharusnya {h['depth_w'] * h['depth_h'] * 2}")
    depth_mm = np.frombuffer(depth_raw, dtype=np.uint16).reshape(h['depth_h'], h['depth_w'])
    full = None
    if h['codec'] == CODEC_JPEG:
        flag = cv2.IMREAD_COLOR if want_full else REDUCED_FLAGS.get(h['depth_factor'], cv2.IMREAD_COLOR)
        bgr = cv2.imdecode(np.frombuffer(rgb_blob, dtype=np.uint8), flag)
        if bgr is None:
            raise PayloadError('JPEG RGB tidak bisa didekode')
    else:
        bgr = np.frombuffer(zlib.decompress(rgb_blob), dtype=np.uint8).reshape(h['rgb_h'], h['rgb_w'], 3)
    if want_full and bgr.shape[:2] == (h['rgb_h'], h['rgb_w']):
        full = bgr
    if bgr.shape[:2] != (h['depth_h'], h['depth_w']):
        bgr = cv2.resize(bgr, (h['depth_w'], h['depth_h']), interpolation=cv2.INTER_AREA)
    return bgr, depth_mm.astype(np.float32) / 1000.0, full, h


class RgbdZenohReceiver(Node):
    def __init__(self):
        super().__init__('rgbd_zenoh_receiver')
        self.declare_parameter('zenoh_listen', ['tcp/0.0.0.0:7447'])
        self.declare_parameter('zenoh_key', 'mrm1/camera/rgbd')
        self.declare_parameter('frame_id', 'camera_color_optical_frame')
        self.declare_parameter('rgb_topic', '/semantic_transport/rgb')
        self.declare_parameter('depth_topic', '/semantic_transport/depth')
        self.declare_parameter('camera_info_topic', '/semantic_transport/camera_info')
        self.declare_parameter('rgb_full_topic', '/semantic_transport/rgb_full')
        self.declare_parameter('camera_info_full_topic', '/semantic_transport/camera_info_full')
        self.frame_id = self.get_parameter('frame_id').value
        # Zenoh has already absorbed the unreliable WiFi hop.  Locally, reliable
        # delivery makes RViz and image_transport defaults work without a QoS
        # override, while the semantic subscriber may still request best effort.
        visual_qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE)

        def pub(msg_type, name):
            return self.create_publisher(msg_type, self.get_parameter(name).value, visual_qos)

        self.rgb_pub = pub(Image, 'rgb_topic')
        self.depth_pub = pub(Image, 'depth_topic')
        self.info_pub = pub(CameraInfo, 'camera_info_topic')
        self.rgb_full_pub = pub(Image, 'rgb_full_topic')
        self.info_full_pub = pub(CameraInfo, 'camera_info_full_topic')
        self._latest = None
        self.camera_pitch_deg = float('nan')
        self._lock = threading.Lock()

        config = zenoh.Config()
        config.insert_json5('mode', '"peer"')
        config.insert_json5('listen/endpoints', json.dumps(list(self.get_parameter('zenoh_listen').value)))
        # Multicast di WiFi robot tidak andal; Jetson connect langsung ke endpoint ini.
        config.insert_json5('scouting/multicast/enabled', 'false')
        self._session = zenoh.open(config)
        self._subscriber = self._session.declare_subscriber(
            self.get_parameter('zenoh_key').value, self._on_sample)
        self.create_timer(0.02, self._publish_latest)
        self.get_logger().info(
            f"Menunggu RGB-D Zenoh '{self.get_parameter('zenoh_key').value}' di "
            f"{list(self.get_parameter('zenoh_listen').value)}; DDS LAN tidak dipakai.")

    def _on_sample(self, sample):
        want_full = (self.rgb_full_pub.get_subscription_count() > 0
                     or self.info_full_pub.get_subscription_count() > 0)
        try:
            bgr, depth, full, h = decode_payload(bytes(sample.payload.to_bytes()), want_full)
        except (ValueError, struct.error, zlib.error, cv2.error) as exc:       # PayloadError adalah ValueError
            self.get_logger().warn(f'Paket RGB-D ditolak: {exc}', throttle_duration_sec=5.0)
            return
        self.camera_pitch_deg = h['pitch_deg']                                   # IMU kamera (RGD3); NaN pada RGD2
        with self._lock:
            self._latest = (bgr, depth, full, h['sec'], h['nanosec'], (h['fx'], h['fy'], h['cx'], h['cy']), h['depth_factor'])

    @staticmethod
    def _image(array, encoding, stamp, frame_id):
        array = np.ascontiguousarray(array)
        msg = Image()
        msg.header.stamp, msg.header.frame_id = stamp, frame_id
        msg.height, msg.width, msg.encoding, msg.is_bigendian = array.shape[0], array.shape[1], encoding, 0
        msg.step, msg.data = array.strides[0], array.tobytes()
        return msg

    def _info(self, stamp, width, height, fx, fy, cx, cy):
        info = CameraInfo()
        info.header.stamp, info.header.frame_id = stamp, self.frame_id
        info.width, info.height = width, height
        info.distortion_model = 'plumb_bob'
        info.k = [fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0]
        info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        info.p = [fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0]
        return info

    def _publish_latest(self):
        with self._lock:
            sample, self._latest = self._latest, None
        if sample is None:
            return
        bgr, depth, full, sec, nanosec, (fx, fy, cx, cy), factor = sample
        stamp = Time(sec=sec, nanosec=nanosec)
        self.rgb_pub.publish(self._image(bgr, 'bgr8', stamp, self.frame_id))
        self.depth_pub.publish(self._image(depth, '32FC1', stamp, self.frame_id))
        # Sama dengan _scaled_camera_info di Jetson: desimasi stride = skala 1/factor.
        self.info_pub.publish(self._info(stamp, bgr.shape[1], bgr.shape[0],
                                         fx / factor, fy / factor, cx / factor, cy / factor))
        if full is not None:
            self.rgb_full_pub.publish(self._image(full, 'bgr8', stamp, self.frame_id))
            self.info_full_pub.publish(self._info(stamp, full.shape[1], full.shape[0], fx, fy, cx, cy))

    def destroy_node(self):
        self._subscriber.undeclare()
        self._session.close()
        return super().destroy_node()


def main():
    rclpy.init()
    node = RgbdZenohReceiver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
