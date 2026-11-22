#!/usr/bin/env python3
"""Receive RGB-D from the Jetson over Zenoh and publish it only on this laptop.

Payload (protokol RGD2, lihat zed2i_rgbd_publisher.RgbdZenohSender): RGB
resolusi penuh dalam JPEG + depth terdesimasi zlib uint16 mm.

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


MAGIC = b'RGD2'
META = struct.Struct('!4sIIHHHHddddIIBB')
CODEC_ZLIB, CODEC_JPEG = 0, 1
REDUCED_FLAGS = {2: cv2.IMREAD_REDUCED_COLOR_2, 4: cv2.IMREAD_REDUCED_COLOR_4,
                 8: cv2.IMREAD_REDUCED_COLOR_8}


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
        try:
            self._decode(bytes(sample.payload.to_bytes()))
        except (ValueError, struct.error, zlib.error, cv2.error) as exc:
            self.get_logger().warn(f'Frame RGB-D rusak: {exc}', throttle_duration_sec=5.0)

    def _decode(self, payload):
        (magic, sec, nanosec, rgb_w, rgb_h, depth_w, depth_h, fx, fy, cx, cy,
         rgb_len, depth_len, codec, depth_factor) = META.unpack_from(payload)
        if magic != MAGIC or META.size + rgb_len + depth_len != len(payload) or not depth_factor:
            return
        start = META.size
        rgb_blob = payload[start:start + rgb_len]
        depth_raw = zlib.decompress(payload[start + rgb_len:])
        if len(depth_raw) != depth_w * depth_h * 2:
            return
        depth_mm = np.frombuffer(depth_raw, dtype=np.uint16).reshape(depth_h, depth_w)

        want_full = (self.rgb_full_pub.get_subscription_count() > 0
                     or self.info_full_pub.get_subscription_count() > 0)
        full = None
        if codec == CODEC_JPEG:
            flag = cv2.IMREAD_COLOR if want_full else REDUCED_FLAGS.get(depth_factor, cv2.IMREAD_COLOR)
            bgr = cv2.imdecode(np.frombuffer(rgb_blob, dtype=np.uint8), flag)
            if bgr is None:
                return
        else:
            bgr = np.frombuffer(zlib.decompress(rgb_blob), dtype=np.uint8).reshape(rgb_h, rgb_w, 3)
        if want_full and bgr.shape[:2] == (rgb_h, rgb_w):
            full = bgr
        if bgr.shape[:2] != (depth_h, depth_w):
            bgr = cv2.resize(bgr, (depth_w, depth_h), interpolation=cv2.INTER_AREA)
        with self._lock:
            self._latest = (bgr, depth_mm.astype(np.float32) / 1000.0, full,
                            sec, nanosec, (fx, fy, cx, cy), depth_factor)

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
