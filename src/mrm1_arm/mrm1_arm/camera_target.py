#!/usr/bin/env python3
"""
Titik target lengan dari kamera ZED2i (Subbab 3.3.4 proposal, Pers. 3.6) -- LAPTOP
atau JETSON (edge role, lihat MRM1_DEPLOYMENT_ROLE/ROS_DOMAIN_ID di bawah).

Deteksi objek (YOLO, default kelas COCO "bottle") di citra RGB -> median depth di
bagian tengah kotak -> titik 3-D G_cam di frame optik kamera -> TF ke kerangka {0}
(mast_link) = G_base -> dimundurkan `standoff` m ke arah sumbu pan (gripper berhenti
di depan permukaan objek) -> rata-rata N frame stabil.

Target TIDAK dikirim otomatis: panggil service untuk meneruskannya ke arm_ik_node.

Subscribes (role-aware, lihat soil_target.py untuk pola yang sama):
  LAPTOP: /semantic_transport/{rgb,depth,camera_info} (rgbd_zenoh_receiver, lewat Zenoh)
  EDGE (Jetson): topik native zed_v4l2_stereo_publisher langsung (co-located, tanpa
    hop Zenoh) -- /zed/zed_node/rgb/image_rect_color, /zed/zed_node/depth/depth_registered,
    /zed/zed_node/rgb/camera_info.
Publishes:
  /arm/camera_target   geometry_msgs/PointStamped  target terakhir yang stabil (mast_link)
  /arm/camera_status   std_msgs/String (JSON)      deteksi, jarak kamera, G_cam, G_base
Services:
  /arm/send_camera_target  std_srvs/Trigger        teruskan target stabil ke /arm/ik_target
Gambar anotasi terakhir: ~/mrm1_ws/hasil/camera_target_latest.jpg

  ros2 run mrm1_arm camera_target
  ros2 service call /arm/send_camera_target std_srvs/srv/Trigger
"""
import json
import math
import os
from collections import deque

# Default = domain laptop lama (7 + Cyclone loopback). Dikunci SEBELUM rclpy dimuat
# supaya node ini tidak "tuli" bila terminal lupa export; nilainya bisa diganti lewat
# MRM1_ROS_DOMAIN_ID/MRM1_RMW_IMPLEMENTATION/MRM1_CYCLONEDDS_URI (mis. unit systemd
# Jetson, domain 0) tanpa mengubah perilaku laptop yang sudah teruji -- pola yang
# sama dipakai soil_target.py/arm_plant_mission.py.
os.environ['ROS_DOMAIN_ID'] = os.environ.get('MRM1_ROS_DOMAIN_ID', '7')
os.environ['RMW_IMPLEMENTATION'] = os.environ.get('MRM1_RMW_IMPLEMENTATION', 'rmw_cyclonedds_cpp')
os.environ['CYCLONEDDS_URI'] = os.environ.get(
    'MRM1_CYCLONEDDS_URI', 'file:///home/ais/mrm1_ws/config/cyclonedds_laptop.xml')

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import PointStamped
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener
import tf2_geometry_msgs  # noqa: F401  (registrasi do_transform_point)

from mrm1_algorithms.arm_kinematics import MRM1_REAL_PARAMS

INNER = 0.4          # bagian tengah kotak (fraksi) yang dipakai untuk depth
STABLE_STD = 0.01    # m, simpangan maksimum antar frame agar target dianggap stabil
# Checkpoint laptop lama tetap jadi default; MRM1_CAMERA_MODEL_PATH memberi jalur
# Jetson tanpa mengubah perilaku laptop yang sudah teruji.
DEFAULT_MODEL = os.environ.get('MRM1_CAMERA_MODEL_PATH', os.path.expanduser('~/grasp_ws/yolo11n.pt'))


class CameraTarget(Node):
    def __init__(self):
        super().__init__('camera_target')
        edge_role = os.environ.get('MRM1_DEPLOYMENT_ROLE') == 'edge' or os.environ.get('ROS_DOMAIN_ID') == '0'
        self.declare_parameter('model', DEFAULT_MODEL)
        self.declare_parameter('target_class', 'bottle')
        self.declare_parameter('min_conf', 0.35)
        self.declare_parameter('base_frame', 'mast_link')
        self.declare_parameter('standoff', 0.03)       # m, berhenti di depan permukaan
        self.declare_parameter('average_frames', 5)
        self.declare_parameter('image_path', os.path.expanduser('~/mrm1_ws/hasil/camera_target_latest.jpg'))
        # LAPTOP: lewat rgbd_zenoh_receiver (Zenoh). EDGE: langsung ke topik native
        # zed_v4l2_stereo_publisher yang co-located, tanpa hop Zenoh/jaringan.
        self.declare_parameter('rgb_topic',
                               '/zed/zed_node/rgb/image_rect_color' if edge_role else '/semantic_transport/rgb')
        self.declare_parameter('depth_topic',
                               '/zed/zed_node/depth/depth_registered' if edge_role else '/semantic_transport/depth')
        self.declare_parameter('camera_info_topic',
                               '/zed/zed_node/rgb/camera_info' if edge_role else '/semantic_transport/camera_info')
        from ultralytics import YOLO
        self.model = YOLO(self.get_parameter('model').value)
        names = self.model.names
        wanted = self.get_parameter('target_class').value
        self.class_id = next((i for i, n in names.items() if n == wanted), None)
        if self.class_id is None:
            raise RuntimeError(f'Kelas "{wanted}" tidak ada di model')
        self.base_frame = self.get_parameter('base_frame').value
        self.bridge = CvBridge()
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.k = None
        self.depth = None
        self.history = deque(maxlen=int(self.get_parameter('average_frames').value))
        self.stable = None
        self.pub_target = self.create_publisher(PointStamped, '/arm/camera_target', 10)
        self.pub_ik = self.create_publisher(PointStamped, '/arm/ik_target', 10)
        self.pub_status = self.create_publisher(String, '/arm/camera_status', 10)
        # qos_profile_sensor_data (BEST_EFFORT) di sini supaya kompatibel dengan KEDUA
        # publisher: rgbd_zenoh_receiver (laptop, RELIABLE) dan zed_v4l2_stereo_publisher
        # (edge, BEST_EFFORT) -- subscriber BEST_EFFORT cocok dengan publisher reliability
        # apa pun, sedangkan subscriber RELIABLE (default depth=10) TIDAK cocok dengan
        # publisher BEST_EFFORT (QoS incompatible, tidak pernah connect).
        self.create_subscription(CameraInfo, self.get_parameter('camera_info_topic').value,
                                 self._on_info, qos_profile_sensor_data)
        self.create_subscription(Image, self.get_parameter('depth_topic').value, self._on_depth, qos_profile_sensor_data)
        self.create_subscription(Image, self.get_parameter('rgb_topic').value, self._on_rgb, qos_profile_sensor_data)
        self.create_service(Trigger, '/arm/send_camera_target', self._on_send)
        self.get_logger().info(f'Mencari "{wanted}" (conf >= {self.get_parameter("min_conf").value}); '
                               f'standoff {self.get_parameter("standoff").value} m. '
                               'Kirim ke lengan: ros2 service call /arm/send_camera_target std_srvs/srv/Trigger')

    def _on_info(self, msg):
        self.k = np.array(msg.k).reshape(3, 3)

    def _on_depth(self, msg):
        self.depth = self.bridge.imgmsg_to_cv2(msg, desired_encoding='32FC1')

    def _on_rgb(self, msg):
        if self.k is None or self.depth is None:
            return
        bgr = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        result = self.model.predict(bgr, classes=[self.class_id], verbose=False)[0]
        boxes = [(float(b.conf), b.xyxy[0].tolist()) for b in result.boxes
                 if float(b.conf) >= self.get_parameter('min_conf').value]
        status = {'detected': bool(boxes)}
        if not boxes:
            self.history.clear()
            self._save(bgr, None, 'tidak terdeteksi')
            self.pub_status.publish(String(data=json.dumps(status)))
            return
        conf, (x1, y1, x2, y2) = max(boxes)
        # Depth & citra satu resolusi (receiver mengirim keduanya di ukuran depth).
        sy, sx = self.depth.shape[0] / bgr.shape[0], self.depth.shape[1] / bgr.shape[1]
        cx_px, cy_px = (x1 + x2) / 2, (y1 + y2) / 2
        hw, hh = (x2 - x1) * INNER / 2, (y2 - y1) * INNER / 2
        roi = self.depth[int((cy_px - hh) * sy):int((cy_px + hh) * sy) + 1,
                         int((cx_px - hw) * sx):int((cx_px + hw) * sx) + 1]
        valid = roi[np.isfinite(roi) & (roi > 0.2) & (roi < 3.0)]
        if valid.size < 20:
            self._save(bgr, (x1, y1, x2, y2), 'depth tidak valid')
            return
        z = float(np.median(valid))
        fx, fy, cx, cy = self.k[0, 0], self.k[1, 1], self.k[0, 2], self.k[1, 2]
        u, v = cx_px * sx, cy_px * sy
        g_cam = PointStamped()
        g_cam.header.frame_id = msg.header.frame_id or 'camera_color_optical_frame'
        g_cam.point.x, g_cam.point.y, g_cam.point.z = (u - cx) * z / fx, (v - cy) * z / fy, z
        try:
            latest = PointStamped()
            latest.header.frame_id, latest.point = g_cam.header.frame_id, g_cam.point   # TF terbaru
            g_base = self.tf_buffer.transform(latest, self.base_frame, timeout=Duration(seconds=0.2))
        except TransformException as exc:
            self.get_logger().warn(f'TF kamera -> {self.base_frame}: {exc}', throttle_duration_sec=5.0)
            return
        p = np.array([g_base.point.x, g_base.point.y, g_base.point.z])
        # Mundur `standoff` ke arah sumbu pan pada bidang mendatar (Pers. 3.7 memakai sumbu ini).
        radial = np.array([p[0] - MRM1_REAL_PARAMS.pan_x, p[1]])
        dist = float(np.linalg.norm(radial))
        if dist > 1e-6:
            p[:2] -= radial / dist * float(self.get_parameter('standoff').value)
        self.history.append(p)
        arr = np.array(self.history)
        spread = float(arr.std(axis=0).max()) if len(arr) > 1 else 1.0
        mean = arr.mean(axis=0)
        stable = len(arr) == self.history.maxlen and spread < STABLE_STD
        if stable:
            self.stable = mean
            out = PointStamped()
            out.header.stamp = self.get_clock().now().to_msg()
            out.header.frame_id = self.base_frame
            out.point.x, out.point.y, out.point.z = (float(c) for c in mean)
            self.pub_target.publish(out)
        cam_dist = math.sqrt(g_cam.point.x ** 2 + g_cam.point.y ** 2 + g_cam.point.z ** 2)
        status.update({
            'conf': round(conf, 2), 'jarak_kamera_m': round(cam_dist, 3), 'depth_z_m': round(z, 3),
            'G_cam': [round(c, 3) for c in (g_cam.point.x, g_cam.point.y, g_cam.point.z)],
            'G_base_permukaan': [round(g_base.point.x, 3), round(g_base.point.y, 3), round(g_base.point.z, 3)],
            'target_lengan': [round(float(c), 3) for c in mean], 'p_m': round(dist, 3),
            'stabil': stable, 'sebaran_m': round(spread, 4)})
        self.pub_status.publish(String(data=json.dumps(status)))
        label = (f'{conf:.2f} jarak {cam_dist:.3f} m | target {{0}} '
                 f'({mean[0]:.3f}, {mean[1]:.3f}, {mean[2]:.3f}) {"STABIL" if stable else "..."}')
        self._save(bgr, (x1, y1, x2, y2), label)

    def _save(self, bgr, box, label):
        img = bgr.copy()
        if box is not None:
            x1, y1, x2, y2 = (int(c) for c in box)
            cv2.rectangle(img, (x1, y1), (x2, y2), (0, 255, 0), 2)
            cv2.drawMarker(img, ((x1 + x2) // 2, (y1 + y2) // 2), (0, 0, 255), cv2.MARKER_CROSS, 20, 2)
        cv2.putText(img, label, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
        path = self.get_parameter('image_path').value
        os.makedirs(os.path.dirname(path), exist_ok=True)
        cv2.imwrite(path, img)

    def _on_send(self, _request, response):
        if self.stable is None:
            response.success, response.message = False, 'Belum ada target stabil.'
            return response
        out = PointStamped()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = self.base_frame
        out.point.x, out.point.y, out.point.z = (float(c) for c in self.stable)
        self.pub_ik.publish(out)
        response.success = True
        response.message = f'Target dikirim ke IK: ({out.point.x:.3f}, {out.point.y:.3f}, {out.point.z:.3f}) m'
        self.get_logger().info(response.message)
        return response


def main(args=None):
    rclpy.init(args=args)
    node = CameraTarget()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
