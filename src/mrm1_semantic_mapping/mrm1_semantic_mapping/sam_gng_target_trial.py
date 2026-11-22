#!/usr/bin/env python3
"""Stationary single-object SAM -> RGB-D -> DBL-GNG validation pipeline.

This node intentionally does not transform samples into ``map``.  It is the
first, controlled validation step for plant analysis: keep the camera still,
place one target at the image centre, validate its SAM mask and depth cloud,
then derive DBL-GNG topology and repeatable metrics.  Global association with
polybag/map coordinates is added only after this measurement is reliable.
"""
from __future__ import annotations

import json
import re
import threading
from datetime import datetime
from pathlib import Path

import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import Point
from message_filters import ApproximateTimeSynchronizer, Subscriber
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, PointCloud2, PointField
from std_msgs.msg import String
from std_srvs.srv import Trigger
from visualization_msgs.msg import Marker, MarkerArray

from .dbl_gng import DBLGrowingNeuralGas
from .semantic_graph import SamAutomaticSegmenter


class SamPointSegmenter:
    """Pure SAM segmentation prompted by one image point.

    This is substantially more suitable than full-image automatic masks for a
    thin melon vine: the operator places the point over a leaf/canopy in the
    live image and SAM returns the region around that positive point.  It is
    still SAM only; no YOLO class or detector is involved.
    """

    def __init__(self, checkpoint, model_type, device):
        if not checkpoint:
            raise RuntimeError('Parameter sam_checkpoint wajib menunjuk checkpoint SAM lokal.')
        try:
            import torch
            from segment_anything import SamPredictor, sam_model_registry
        except ImportError as exc:
            raise RuntimeError('Install dependency laptop: segment-anything dan torch.') from exc
        if device == 'auto':
            device = 'cuda' if torch.cuda.is_available() else 'cpu'
        self.device = device
        model = sam_model_registry[model_type](checkpoint=checkpoint)
        model.to(device=device)
        self.predictor = SamPredictor(model)

    def masks(self, image_rgb, u, v):
        self.predictor.set_image(image_rgb)
        masks, scores, _ = self.predictor.predict(
            point_coords=np.asarray([[u, v]], dtype=np.float32),
            point_labels=np.asarray([1], dtype=np.int32),
            multimask_output=True)
        return [('sam_point', float(score), mask) for mask, score in zip(masks, scores)]


def _latched_qos():
    return QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=1,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
    )


class SamGngTargetTrial(Node):
    """Measure one central SAM object while camera and robot are stationary."""

    def __init__(self):
        super().__init__('sam_gng_target_trial')
        self.declare_parameter('rgb_topic', '/semantic_transport/rgb')
        self.declare_parameter('depth_topic', '/semantic_transport/depth')
        self.declare_parameter('camera_info_topic', '/semantic_transport/camera_info')
        self.declare_parameter('sam_checkpoint', '')
        self.declare_parameter('sam_model_type', 'vit_b')
        self.declare_parameter('device', 'cuda')
        self.declare_parameter('sam_mode', 'point')
        self.declare_parameter('pure_sam_overlay', False)
        self.declare_parameter('sam_points_per_side', 16)
        self.declare_parameter('sam_max_masks', 32)
        self.declare_parameter('target_u_ratio', 0.5)
        self.declare_parameter('target_v_ratio', 0.5)
        self.declare_parameter('min_mask_area_px', 120)
        self.declare_parameter('max_mask_area_fraction', 0.65)
        self.declare_parameter('min_depth_m', 0.25)
        self.declare_parameter('max_depth_m', 3.5)
        self.declare_parameter('voxel_size_m', 0.015)
        self.declare_parameter('max_points_per_frame', 6000)
        self.declare_parameter('max_gng_points', 2200)
        self.declare_parameter('gng_max_nodes', 64)
        self.declare_parameter('gng_epochs', 32)
        self.declare_parameter('process_hz', 0.2)
        self.declare_parameter('trial_id', 'target_trial')
        self.declare_parameter('output_dir', str(Path.home() / 'mrm1_ws' / 'trials'))

        self.bridge = CvBridge()
        self._latest = None
        self._lock = threading.Lock()
        self._segmenter = None
        self._last_result = None
        self._gng = DBLGrowingNeuralGas(
            max_nodes=int(self.get_parameter('gng_max_nodes').value),
            epochs=int(self.get_parameter('gng_epochs').value))

        self.cloud_pub = self.create_publisher(PointCloud2, '/plant_trial/pointcloud', _latched_qos())
        self.graph_pub = self.create_publisher(MarkerArray, '/plant_trial/dbl_gng', _latched_qos())
        self.metrics_pub = self.create_publisher(String, '/plant_trial/metrics', _latched_qos())
        self.overlay_pub = self.create_publisher(Image, '/plant_trial/overlay', _latched_qos())
        self.all_masks_overlay_pub = self.create_publisher(
            Image, '/plant_trial/sam_all_overlay', _latched_qos())
        self.create_service(Trigger, '~/save_trial', self._save_trial)

        self.rgb_sub = Subscriber(self, Image, self.get_parameter('rgb_topic').value,
                                  qos_profile=qos_profile_sensor_data)
        self.depth_sub = Subscriber(self, Image, self.get_parameter('depth_topic').value,
                                    qos_profile=qos_profile_sensor_data)
        self.info_sub = Subscriber(self, CameraInfo, self.get_parameter('camera_info_topic').value,
                                   qos_profile=qos_profile_sensor_data)
        self.sync = ApproximateTimeSynchronizer([self.rgb_sub, self.depth_sub, self.info_sub], 8, 0.08)
        self.sync.registerCallback(self._synced)
        self.create_timer(1.0 / max(0.05, float(self.get_parameter('process_hz').value)), self._process)
        self.get_logger().info(
            'Uji SAM→DBL-GNG siap. Diamkan robot, lalu arahkan objek target ke tengah gambar.')

    def _synced(self, rgb, depth, info):
        with self._lock:
            self._latest = (rgb, depth, info)

    def _get_segmenter(self):
        if self._segmenter is None:
            if self.get_parameter('sam_mode').value == 'automatic':
                self._segmenter = SamAutomaticSegmenter(
                    self.get_parameter('sam_checkpoint').value,
                    self.get_parameter('sam_model_type').value,
                    self.get_parameter('device').value,
                    int(self.get_parameter('sam_points_per_side').value),
                    int(self.get_parameter('sam_max_masks').value))
                mode = 'automatic'
            else:
                self._segmenter = SamPointSegmenter(
                    self.get_parameter('sam_checkpoint').value,
                    self.get_parameter('sam_model_type').value,
                    self.get_parameter('device').value)
                mode = 'point-prompted'
            self.get_logger().info(f'SAM {mode} aktif pada {self._segmenter.device}.')
        return self._segmenter

    def _process(self):
        with self._lock:
            sample = self._latest
            self._latest = None
        if sample is None:
            return
        rgb_msg, depth_msg, info = sample
        try:
            bgr = self.bridge.imgmsg_to_cv2(rgb_msg, desired_encoding='bgr8')
            depth = self.bridge.imgmsg_to_cv2(depth_msg, desired_encoding='passthrough').astype(np.float32)
            if depth_msg.encoding == '16UC1':
                depth /= 1000.0
            rgb = bgr[:, :, ::-1]
            automatic_masks = None
            if self.get_parameter('sam_mode').value == 'automatic':
                automatic_masks = self._get_segmenter().masks(rgb)
                self.all_masks_overlay_pub.publish(
                    self._all_masks_overlay(bgr, automatic_masks, rgb_msg))
                if self.get_parameter('pure_sam_overlay').value:
                    self.get_logger().info(
                        f'SAM murni: {len(automatic_masks)} region ditampilkan pada overlay.',
                        throttle_duration_sec=5.0)
                    return
            mask, mask_area = self._select_target_mask(rgb, automatic_masks)
            if mask is None:
                self.get_logger().warn(
                    'Tidak ada mask SAM yang cocok di titik target; arahkan objek ke tengah gambar.',
                    throttle_duration_sec=5.0)
                return
            points, colours = self._masked_points(mask, depth, bgr, info)
            if len(points) < 2:
                self.get_logger().warn('Mask target tidak memiliki depth valid yang cukup.', throttle_duration_sec=5.0)
                return
            points, colours = self._voxel_downsample(points, colours)
            graph_input = self._sample_for_gng(points)
            graph = self._gng.fit(graph_input)
            frame_id = depth_msg.header.frame_id or rgb_msg.header.frame_id or 'camera_color_optical_frame'
            stamp = depth_msg.header.stamp
            metrics = self._metrics(points, colours, graph, mask_area, mask.size, frame_id)
            self.cloud_pub.publish(self._pointcloud(points, colours, frame_id, stamp))
            self.graph_pub.publish(self._markers(graph, frame_id, stamp))
            self.metrics_pub.publish(String(data=json.dumps(metrics, separators=(',', ':'))))
            self.overlay_pub.publish(self._overlay(bgr, mask, rgb_msg))
            with self._lock:
                self._last_result = (points.copy(), colours.copy(), metrics)
            self.get_logger().info(
                f"Target: {metrics['voxel_point_count']} voxel, {metrics['gng_node_count']} node, "
                f"density={metrics['point_density_per_m3']:.1f} titik/m³.",
                throttle_duration_sec=5.0)
        except Exception as exc:
            self.get_logger().error(f'Uji SAM→DBL-GNG gagal: {exc}', throttle_duration_sec=5.0)

    def _select_target_mask(self, rgb, automatic_masks=None):
        height, width = rgb.shape[:2]
        u = min(width - 1, max(0, round(float(self.get_parameter('target_u_ratio').value) * (width - 1))))
        v = min(height - 1, max(0, round(float(self.get_parameter('target_v_ratio').value) * (height - 1))))
        if self.get_parameter('sam_mode').value == 'automatic':
            masks = automatic_masks if automatic_masks is not None else self._get_segmenter().masks(rgb)
        else:
            masks = self._get_segmenter().masks(rgb, u, v)
        minimum = int(self.get_parameter('min_mask_area_px').value)
        maximum = float(self.get_parameter('max_mask_area_fraction').value) * width * height
        candidates = []
        for _label, score, mask in masks:
            area = int(mask.sum())
            if area < minimum or area > maximum or not mask[v, u]:
                continue
            candidates.append((area, float(score), mask))
        if not candidates:
            return None, 0
        # Automatic masks favor the largest stable region, whereas a prompted
        # click favors SAM's confidence for the selected leaf/canopy region.
        if self.get_parameter('sam_mode').value == 'automatic':
            area, _score, mask = max(candidates, key=lambda item: (item[0], item[1]))
        else:
            area, _score, mask = max(candidates, key=lambda item: (item[1], item[0]))
        return mask.astype(bool), area

    def _masked_points(self, mask, depth, bgr, info):
        valid = mask & np.isfinite(depth)
        valid &= depth >= float(self.get_parameter('min_depth_m').value)
        valid &= depth <= float(self.get_parameter('max_depth_m').value)
        v, u = np.nonzero(valid)
        max_points = int(self.get_parameter('max_points_per_frame').value)
        if len(u) > max_points:
            chosen = np.linspace(0, len(u) - 1, max_points, dtype=int)
            u, v = u[chosen], v[chosen]
        z = depth[v, u]
        fx, fy, cx, cy = info.k[0], info.k[4], info.k[2], info.k[5]
        if fx <= 0.0 or fy <= 0.0:
            raise ValueError('CameraInfo tidak memiliki fx/fy valid.')
        points = np.column_stack(((u - cx) * z / fx, (v - cy) * z / fy, z)).astype(np.float32)
        return points, np.ascontiguousarray(bgr[v, u, ::-1], dtype=np.uint8)

    def _voxel_downsample(self, points, colours):
        size = max(0.001, float(self.get_parameter('voxel_size_m').value))
        keys = np.floor(points / size).astype(np.int32)
        _, first = np.unique(keys, axis=0, return_index=True)
        first.sort()
        return points[first], colours[first]

    def _sample_for_gng(self, points):
        maximum = int(self.get_parameter('max_gng_points').value)
        if len(points) <= maximum:
            return points
        return points[np.linspace(0, len(points) - 1, maximum, dtype=int)]

    def _metrics(self, points, colours, graph, mask_area, image_area, frame_id):
        mins, maxs = points.min(axis=0), points.max(axis=0)
        extent = maxs - mins
        thickness = max(float(self.get_parameter('voxel_size_m').value), 0.01)
        volume = float(np.prod(np.maximum(extent, thickness)))
        mean_rgb = colours.mean(axis=0)
        green_fraction = float(np.mean(
            (colours[:, 1] > colours[:, 0] * 1.05) & (colours[:, 1] > colours[:, 2] * 1.05)))
        return {
            'format': 'mrm1_plant_trial/v1',
            'trial_id': self.get_parameter('trial_id').value,
            'frame_id': frame_id,
            'mask_area_px': int(mask_area),
            'mask_fraction': round(float(mask_area / image_area), 6),
            'voxel_size_m': float(self.get_parameter('voxel_size_m').value),
            'voxel_point_count': int(len(points)),
            'bbox_extent_m': [round(float(value), 5) for value in extent],
            'bbox_volume_m3': round(volume, 7),
            'point_density_per_m3': round(float(len(points) / volume), 3),
            'gng_node_count': len(graph.positions),
            'gng_edge_count': len(graph.edges),
            'gng_node_density_per_m3': round(float(len(graph.positions) / volume), 3),
            'mean_rgb': [round(float(value), 2) for value in mean_rgb],
            'excess_green_mean': round(float(np.mean(2 * colours[:, 1].astype(float) - colours[:, 0] - colours[:, 2])), 3),
            'green_pixel_fraction': round(green_fraction, 5),
            'measurement_note': 'Valid only for repeatable camera pose, depth range, voxel size, and SAM target selection.',
        }

    @staticmethod
    def _pointcloud(points, colours, frame_id, stamp):
        packed = np.empty(len(points), dtype=[('x', '<f4'), ('y', '<f4'), ('z', '<f4'), ('rgba', '<u4')])
        packed['x'], packed['y'], packed['z'] = points[:, 0], points[:, 1], points[:, 2]
        packed['rgba'] = ((255 << 24) | (colours[:, 0].astype(np.uint32) << 16) |
                          (colours[:, 1].astype(np.uint32) << 8) | colours[:, 2].astype(np.uint32))
        message = PointCloud2()
        message.header.frame_id, message.header.stamp = frame_id, stamp
        message.height, message.width, message.is_dense = 1, len(points), True
        message.fields = [
            PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
            PointField(name='rgba', offset=12, datatype=PointField.UINT32, count=1),
        ]
        message.point_step, message.row_step, message.data = 16, len(points) * 16, packed.tobytes()
        return message

    @staticmethod
    def _markers(graph, frame_id, stamp):
        markers = MarkerArray()
        nodes = Marker()
        nodes.header.frame_id, nodes.header.stamp = frame_id, stamp
        nodes.ns, nodes.id, nodes.type, nodes.action = 'plant_trial_gng', 0, Marker.SPHERE_LIST, Marker.ADD
        nodes.scale.x = nodes.scale.y = nodes.scale.z = 0.035
        nodes.color.r, nodes.color.g, nodes.color.b, nodes.color.a = 1.0, 0.75, 0.05, 1.0
        nodes.points = [Point(x=float(p[0]), y=float(p[1]), z=float(p[2])) for p in graph.positions.values()]
        edges = Marker()
        edges.header.frame_id, edges.header.stamp = frame_id, stamp
        edges.ns, edges.id, edges.type, edges.action = 'plant_trial_gng', 1, Marker.LINE_LIST, Marker.ADD
        edges.scale.x = 0.012
        edges.color.r, edges.color.g, edges.color.b, edges.color.a = 0.95, 0.25, 0.05, 0.95
        for edge in graph.edges:
            first, second = tuple(edge)
            for point in (graph.positions[first], graph.positions[second]):
                edges.points.append(Point(x=float(point[0]), y=float(point[1]), z=float(point[2])))
        markers.markers = [nodes, edges]
        return markers

    def _overlay(self, bgr, mask, source_msg):
        output = bgr.copy()
        output[mask] = (0.35 * output[mask] + 0.65 * np.array([40, 220, 40])).astype(np.uint8)
        height, width = mask.shape
        u = min(width - 1, max(0, round(float(self.get_parameter('target_u_ratio').value) * (width - 1))))
        v = min(height - 1, max(0, round(float(self.get_parameter('target_v_ratio').value) * (height - 1))))
        output[max(0, v - 3):min(height, v + 4), u] = (0, 0, 255)
        output[v, max(0, u - 3):min(width, u + 4)] = (0, 0, 255)
        message = self.bridge.cv2_to_imgmsg(output, encoding='bgr8')
        message.header = source_msg.header
        return message

    def _all_masks_overlay(self, bgr, masks, source_msg):
        """Render every class-agnostic SAM region with a stable distinct colour."""
        output = bgr.copy()
        palette = np.array([
            [50, 220, 50], [230, 120, 40], [180, 70, 230], [40, 210, 230],
            [220, 70, 120], [200, 210, 40], [170, 130, 45], [220, 50, 200],
        ], dtype=np.uint8)
        # Larger regions first; smaller leaves/fruits remain visible on top.
        for index, (_label, _score, mask) in enumerate(reversed(masks)):
            colour = palette[index % len(palette)]
            output[mask] = (0.42 * output[mask] + 0.58 * colour).astype(np.uint8)
        message = self.bridge.cv2_to_imgmsg(output, encoding='bgr8')
        message.header = source_msg.header
        return message

    def _save_trial(self, _request, response):
        with self._lock:
            result = self._last_result
        if result is None:
            response.success = False
            response.message = 'Belum ada hasil target; pastikan RGB-D dan mask SAM tersedia.'
            return response
        points, colours, metrics = result
        output_dir = Path(self.get_parameter('output_dir').value).expanduser()
        output_dir.mkdir(parents=True, exist_ok=True)
        trial_id = re.sub(r'[^A-Za-z0-9_-]+', '_', self.get_parameter('trial_id').value).strip('_') or 'target_trial'
        stamp = datetime.now().strftime('%Y%m%d_%H%M%S')
        stem = output_dir / f'{trial_id}_{stamp}'
        ply_path = stem.with_suffix('.ply')
        with ply_path.open('w', encoding='ascii') as stream:
            stream.write('ply\nformat ascii 1.0\n')
            stream.write(f'element vertex {len(points)}\n')
            stream.write('property float x\nproperty float y\nproperty float z\n')
            stream.write('property uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n')
            for point, colour in zip(points, colours):
                stream.write(f'{point[0]} {point[1]} {point[2]} {int(colour[0])} {int(colour[1])} {int(colour[2])}\n')
        metrics['saved_at'] = datetime.now().isoformat(timespec='seconds')
        metrics['pointcloud'] = ply_path.name
        json_path = stem.with_suffix('.json')
        json_path.write_text(json.dumps(metrics, indent=2), encoding='utf-8')
        response.success = True
        response.message = f'Hasil uji disimpan: {ply_path.name} dan {json_path.name}'
        return response


def main(args=None):
    rclpy.init(args=args)
    node = SamGngTargetTrial()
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
