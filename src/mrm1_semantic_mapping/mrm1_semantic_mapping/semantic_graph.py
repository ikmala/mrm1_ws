#!/usr/bin/env python3
"""Turn ZED RGB-D frames into a coloured semantic 3D map on the laptop.

Only RGB, registered depth and camera intrinsics cross the network.  The
workstation can create either the experimental SAM/DBL-GNG graph or a
classless global RGB-D voxel map.  The latter never needs object labels.
"""
from __future__ import annotations

import json
import struct
import threading
import time
import zlib
from collections import defaultdict
from pathlib import Path

import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import Point
from message_filters import ApproximateTimeSynchronizer, Subscriber
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, PointCloud2, PointField
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener, TransformException
from visualization_msgs.msg import Marker, MarkerArray

from .dbl_gng import DBLGrowingNeuralGas


CLASS_COLOURS = {
    'melon fruit': (242, 191, 45),
    'melon stem': (132, 82, 42),
    'leaf': (39, 151, 74),
    'road': (110, 110, 110),
}


class SamYoloWorldSegmenter:
    """YOLO-World supplies text-conditioned boxes; SAM refines them to masks.

    SAM itself is class-agnostic.  YOLO-World is kept only on the laptop and
    avoids the 689 MB Hugging Face Grounding-DINO checkpoint whose CDN is
    unreliable on this network.
    """

    def __init__(self, labels, detector_model_path, sam_checkpoint, sam_model_type,
                 device, box_threshold):
        if not sam_checkpoint:
            raise RuntimeError('Parameter sam_checkpoint wajib menunjuk checkpoint SAM lokal.')
        try:
            import torch
            from segment_anything import SamPredictor, sam_model_registry
            from ultralytics import YOLO
        except ImportError as exc:
            raise RuntimeError(
                'Install dependency laptop: ultralytics, clip, segment-anything, torch, torchvision.') from exc

        if device == 'auto':
            device = 'cuda' if torch.cuda.is_available() else 'cpu'
        self.device = device
        self.labels = list(labels)
        self.box_threshold = box_threshold
        self.detector = YOLO(detector_model_path)
        self.detector.set_classes(self.labels)
        sam = sam_model_registry[sam_model_type](checkpoint=sam_checkpoint)
        sam.to(device=device)
        self.predictor = SamPredictor(sam)

    def masks(self, image_rgb):
        result = self.detector.predict(
            source=image_rgb, conf=self.box_threshold, device=self.device, verbose=False)[0]
        self.predictor.set_image(image_rgb)
        masks = []
        if result.boxes is None:
            return masks
        names = result.names
        for box, class_id, score in zip(result.boxes.xyxy, result.boxes.cls, result.boxes.conf):
            label = str(names[int(class_id)])
            if label not in self.labels:
                continue
            mask, _, _ = self.predictor.predict(
                box=box.detach().cpu().numpy(), multimask_output=False)
            masks.append((label, float(score.item()), mask[0]))
        return masks


class SamAutomaticSegmenter:
    """Class-agnostic, full-image SAM masks for the validation phase.

    Unlike the text-prompted pipeline, this deliberately does *not* attach an
    object name to a region.  ``sam_region_XX`` is a temporary visual identity
    only; semantic class assignment can be switched back on after the masks
    and RGB-D registration have been validated.
    """

    def __init__(self, sam_checkpoint, sam_model_type, device,
                 points_per_side, max_masks):
        if not sam_checkpoint:
            raise RuntimeError('Parameter sam_checkpoint wajib menunjuk checkpoint SAM lokal.')
        try:
            import torch
            from segment_anything import SamAutomaticMaskGenerator, sam_model_registry
        except ImportError as exc:
            raise RuntimeError(
                'Install dependency laptop: segment-anything, torch, torchvision.') from exc

        if device == 'auto':
            device = 'cuda' if torch.cuda.is_available() else 'cpu'
        self.device = device
        self.max_masks = int(max_masks)
        sam = sam_model_registry[sam_model_type](checkpoint=sam_checkpoint)
        sam.to(device=device)
        # 16 is intentionally conservative for a 4 GB GTX 1050.  The input
        # is 320x180, so it remains useful while avoiding a large burst of
        # point prompts and masks each frame.
        self.generator = SamAutomaticMaskGenerator(
            model=sam,
            points_per_side=int(points_per_side),
            pred_iou_thresh=0.86,
            stability_score_thresh=0.92,
            crop_n_layers=0,
            min_mask_region_area=32,
        )

    def masks(self, image_rgb):
        annotations = self.generator.generate(image_rgb)
        annotations.sort(key=lambda item: item['area'], reverse=True)
        return [
            (f'sam_region_{index:02d}', float(annotation['predicted_iou']),
             annotation['segmentation'])
            for index, annotation in enumerate(annotations[:self.max_masks])
        ]


class SemanticGraph(Node):
    def __init__(self):
        super().__init__('semantic_graph')
        self.declare_parameter('rgb_topic', '/zed/zed_node/rgb/image_rect_color')
        self.declare_parameter('depth_topic', '/zed/zed_node/depth/depth_registered')
        self.declare_parameter('camera_info_topic', '/zed/zed_node/rgb/camera_info')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('semantic_labels', list(CLASS_COLOURS))
        self.declare_parameter('segmentation_mode', 'yolo_sam')
        self.declare_parameter('detector_model_path', '/home/ais/mrm1_ws/yolov8s-worldv2.pt')
        self.declare_parameter('sam_checkpoint', '')
        self.declare_parameter('sam_model_type', 'vit_b')
        self.declare_parameter('device', 'auto')
        self.declare_parameter('box_threshold', 0.30)
        self.declare_parameter('sam_points_per_side', 16)
        self.declare_parameter('sam_max_masks', 32)
        self.declare_parameter('publish_sam_overlay', True)
        self.declare_parameter('run_dbl_gng', True)
        self.declare_parameter('mapping_mode', 'segmented')
        self.declare_parameter('process_hz', 0.5)
        self.declare_parameter('max_points_per_class', 1800)
        self.declare_parameter('max_points_per_frame', 5000)
        self.declare_parameter('publish_depth_preview', True)
        self.declare_parameter('voxel_size_m', 0.05)
        self.declare_parameter('max_voxels_per_class', 12000)
        self.declare_parameter('max_global_voxels', 150000)
        self.declare_parameter('max_graph_points', 2000)
        self.declare_parameter('gng_max_nodes', 48)
        self.declare_parameter('gng_epochs', 40)

        self.labels = list(self.get_parameter('semantic_labels').value)
        self.segmentation_mode = self.get_parameter('segmentation_mode').value
        self.mapping_mode = self.get_parameter('mapping_mode').value
        self.map_frame = self.get_parameter('map_frame').value
        self.max_points = int(self.get_parameter('max_points_per_class').value)
        self.max_points_per_frame = int(self.get_parameter('max_points_per_frame').value)
        self.voxel_size = float(self.get_parameter('voxel_size_m').value)
        self.max_voxels = int(self.get_parameter('max_voxels_per_class').value)
        self.max_global_voxels = int(self.get_parameter('max_global_voxels').value)
        self.max_graph_points = int(self.get_parameter('max_graph_points').value)
        self.gng = DBLGrowingNeuralGas(
            max_nodes=int(self.get_parameter('gng_max_nodes').value),
            epochs=int(self.get_parameter('gng_epochs').value))

        # Nama file disamakan dengan peta 2D yang sedang dipakai (diisi oleh
        # gateway via set_parameters sebelum memanggil save_semantic_map)
        # -- supaya hasil 3D "menyatu" dengan 2D-nya cukup lewat nama file
        # yang sama, tanpa perlu transformasi tambahan (titik 3D memang
        # sudah di frame `map` yang sama persis dengan peta 2D).
        self.declare_parameter('save_stem', '')
        self.declare_parameter('maps_dir', str(Path.home() / 'mrm1_ws' / 'maps'))
        self.create_service(Trigger, '~/save_semantic_map', self._on_save_semantic_map)

        self.bridge = CvBridge()
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.pointcloud_pub = self.create_publisher(PointCloud2, '/semantic_map/pointcloud', 1)
        self.graph_pub = self.create_publisher(MarkerArray, '/semantic_map/dbl_gng/graph', 1)
        # The algorithm consumes sensor data best-effort, but its local RViz
        # overlay should also work with RViz's default reliable subscription.
        self.overlay_pub = self.create_publisher(
            Image, '/semantic_map/sam_overlay',
            QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE))
        self._latest = None
        self._lock = threading.Lock()
        self._output_frame = None
        self.background_points = np.empty((0, 3), dtype=np.float32)
        self.voxels = defaultdict(dict)
        # key -> (3D point, RGB colour).  This is intentionally independent
        # from SAM mask indices: automatic SAM regions are not stable IDs
        # between frames, while voxel cells are stable in the map frame.
        self.global_voxels = {}
        self._segmenter = None
        self._segmenter_error = None

        # Keep Subscriber objects alive for the whole node lifetime.  If held
        # only in local variables, Python garbage-collects them after __init__
        # and ApproximateTimeSynchronizer silently receives no frames.
        self.rgb_sub = Subscriber(self, Image, self.get_parameter('rgb_topic').value,
                                  qos_profile=qos_profile_sensor_data)
        self.depth_sub = Subscriber(self, Image, self.get_parameter('depth_topic').value,
                                    qos_profile=qos_profile_sensor_data)
        self.info_sub = Subscriber(self, CameraInfo, self.get_parameter('camera_info_topic').value,
                                   qos_profile=qos_profile_sensor_data)
        self.sync = ApproximateTimeSynchronizer(
            [self.rgb_sub, self.depth_sub, self.info_sub], 8, 0.08)
        self.sync.registerCallback(self._synced)
        self.create_timer(1.0 / float(self.get_parameter('process_hz').value), self._process)
        self.get_logger().info(
            f'Semantic mapping mode={self.mapping_mode} menunggu RGB-D sinkron dari Jetson.')

    def _synced(self, rgb, depth, info):
        with self._lock:
            self._latest = (rgb, depth, info)

    def _get_segmenter(self):
        if self._segmenter is not None:
            return self._segmenter
        if self._segmenter_error is not None:
            raise self._segmenter_error
        try:
            if self.segmentation_mode == 'automatic':
                self._segmenter = SamAutomaticSegmenter(
                    self.get_parameter('sam_checkpoint').value,
                    self.get_parameter('sam_model_type').value,
                    self.get_parameter('device').value,
                    int(self.get_parameter('sam_points_per_side').value),
                    int(self.get_parameter('sam_max_masks').value))
                self.get_logger().info(
                    f'SAM automatic (tanpa YOLO) aktif pada {self._segmenter.device}.')
            else:
                self._segmenter = SamYoloWorldSegmenter(
                    self.labels, self.get_parameter('detector_model_path').value,
                    self.get_parameter('sam_checkpoint').value,
                    self.get_parameter('sam_model_type').value,
                    self.get_parameter('device').value,
                    float(self.get_parameter('box_threshold').value))
                self.get_logger().info(f'SAM + YOLO-World aktif pada {self._segmenter.device}.')
            return self._segmenter
        except RuntimeError as exc:
            self._segmenter_error = exc
            raise

    def _process(self):
        with self._lock:
            sample = self._latest
            self._latest = None
        if sample is None:
            return
        rgb_msg, depth_msg, info = sample
        bgr = self.bridge.imgmsg_to_cv2(rgb_msg, desired_encoding='bgr8')
        rgb = bgr[:, :, ::-1].copy()
        depth = self.bridge.imgmsg_to_cv2(depth_msg, desired_encoding='passthrough')
        if depth_msg.encoding == '16UC1':
            depth = depth.astype(np.float32) / 1000.0
        else:
            depth = depth.astype(np.float32)
        try:
            detections = self._get_segmenter().masks(rgb)
        except Exception as exc:  # Model/network/runtime errors must not crash ROS graph.
            self.get_logger().error(f'Inferensi semantic gagal: {exc}', throttle_duration_sec=5.0)
            return

        if self.get_parameter('publish_sam_overlay').value:
            self._publish_overlay(bgr, detections, rgb_msg)

        # A global 3D map must not use SAM's temporary automatic-mask index
        # as an identity.  Fuse every valid RGB-D sample into map-frame voxel
        # cells instead; SAM remains available above solely as a visual layer.
        if self.mapping_mode == 'classless_global':
            points, colours = self._rgbd_to_coloured_points(depth, bgr, info)
            if not len(points):
                return
            source_frame = depth_msg.header.frame_id or rgb_msg.header.frame_id
            transformed, frame_id = self._to_mapping_frame(
                {'classless': [points]}, source_frame, depth_msg.header.stamp)
            collections = transformed.get('classless', [])
            # Never save/fuse a camera-local cloud into a global 2D map.
            if frame_id != self.map_frame or not collections:
                return
            mapped_points = np.concatenate(collections, axis=0)
            if frame_id != self._output_frame:
                # Never combine camera-local and map-global coordinates.
                self.global_voxels.clear()
                self._output_frame = frame_id
            self._update_global_voxels(mapped_points, colours)
            self._publish_global_map(frame_id, depth_msg.header.stamp)
            return

        grouped = defaultdict(list)
        for label, _score, mask in detections:
            points = self._mask_to_points(mask, depth, info)
            if len(points):
                grouped[label].append(points)
        if self.get_parameter('publish_depth_preview').value:
            preview = self._mask_to_points(np.ones(depth.shape, dtype=bool), depth, info)
            if len(preview):
                grouped['background'].append(preview)
        if not grouped:
            return

        source_frame = depth_msg.header.frame_id or rgb_msg.header.frame_id
        transformed, frame_id = self._to_mapping_frame(grouped, source_frame, depth_msg.header.stamp)
        if not transformed:
            return
        if frame_id != self._output_frame:
            self.voxels.clear()  # Never mix camera-frame and map-frame coordinates.
            self._output_frame = frame_id
        if self.segmentation_mode == 'automatic':
            # A region index is only meaningful in its own frame; retaining
            # it would mix unrelated automatic masks over time.
            self.voxels.clear()
        background = transformed.pop('background', [])
        self.background_points = (
            np.concatenate(background, axis=0) if background else np.empty((0, 3), dtype=np.float32))
        for label, collections in transformed.items():
            self._update_voxels(label, np.concatenate(collections, axis=0))
        self._publish(frame_id, depth_msg.header.stamp)

    def _mask_to_points(self, mask, depth, info):
        valid = mask & np.isfinite(depth) & (depth > 0.15) & (depth < 8.0)
        v, u = np.nonzero(valid)
        if not len(u):
            return np.empty((0, 3), dtype=np.float32)
        if len(u) > self.max_points:
            selected = np.linspace(0, len(u) - 1, self.max_points, dtype=int)
            u, v = u[selected], v[selected]
        z = depth[v, u]
        fx, fy, cx, cy = info.k[0], info.k[4], info.k[2], info.k[5]
        return np.column_stack(((u - cx) * z / fx, (v - cy) * z / fy, z)).astype(np.float32)

    def _rgbd_to_coloured_points(self, depth, bgr, info):
        """Project valid RGB-D pixels, retaining their observed RGB colour."""
        valid = np.isfinite(depth) & (depth > 0.15) & (depth < 8.0)
        v, u = np.nonzero(valid)
        if not len(u):
            return np.empty((0, 3), dtype=np.float32), np.empty((0, 3), dtype=np.uint8)
        if len(u) > self.max_points_per_frame:
            selected = np.linspace(0, len(u) - 1, self.max_points_per_frame, dtype=int)
            u, v = u[selected], v[selected]
        z = depth[v, u]
        fx, fy, cx, cy = info.k[0], info.k[4], info.k[2], info.k[5]
        points = np.column_stack(((u - cx) * z / fx, (v - cy) * z / fy, z)).astype(np.float32)
        # ROS input is bgr8, while PointCloud2's rgba field is RGB.
        colours = np.ascontiguousarray(bgr[v, u, ::-1], dtype=np.uint8)
        return points, colours

    @staticmethod
    def _rotate(points, q):
        x, y, z, w = q
        rotation = np.array([
            [1 - 2 * (y*y + z*z), 2 * (x*y - z*w), 2 * (x*z + y*w)],
            [2 * (x*y + z*w), 1 - 2 * (x*x + z*z), 2 * (y*z - x*w)],
            [2 * (x*z - y*w), 2 * (y*z + x*w), 1 - 2 * (x*x + y*y)],
        ])
        return points @ rotation.T

    def _to_mapping_frame(self, grouped, source_frame, stamp):
        try:
            transform = self.tf_buffer.lookup_transform(
                self.map_frame, source_frame, stamp, timeout=Duration(seconds=0.15))
        except TransformException as exc:
            # RGB-D arrives after TCP compression, so its original Jetson
            # timestamp can be a few hundred ms outside the laptop TF cache.
            # For a global map the latest *valid* transform is far safer than
            # mixing a camera-local cloud into frame map. Clock synchrony is
            # still preferred; this is a bounded-latency transport fallback.
            try:
                transform = self.tf_buffer.lookup_transform(
                    self.map_frame, source_frame, Time(), timeout=Duration(seconds=0.15))
                self.get_logger().warn(
                    f'TF pada stamp RGB-D tidak tersedia ({exc}); memakai TF map terbaru.',
                    throttle_duration_sec=10.0)
            except TransformException as latest_exc:
                self.get_logger().warn(
                    f'TF {self.map_frame} <- {source_frame} belum tersedia; frame dilewati: {latest_exc}',
                    throttle_duration_sec=10.0)
                return {}, ''

        translation = transform.transform.translation
        rotation = transform.transform.rotation
        out = {
            label: [self._rotate(points, (rotation.x, rotation.y, rotation.z, rotation.w)) +
                     np.array((translation.x, translation.y, translation.z))
                     for points in collections]
            for label, collections in grouped.items()
        }
        return out, self.map_frame

    def _update_voxels(self, label, points):
        cells = self.voxels[label]
        for point in points:
            key = tuple(np.floor(point / self.voxel_size).astype(np.int32))
            cells[key] = point
        if len(cells) > self.max_voxels:
            for key in list(cells)[:len(cells) - self.max_voxels]:
                del cells[key]

    def _update_global_voxels(self, points, colours):
        for point, colour in zip(points, colours):
            key = tuple(np.floor(point / self.voxel_size).astype(np.int32))
            self.global_voxels[key] = (point.copy(), colour.copy())
        if len(self.global_voxels) > self.max_global_voxels:
            for key in list(self.global_voxels)[:len(self.global_voxels) - self.max_global_voxels]:
                del self.global_voxels[key]

    def _publish_global_map(self, frame_id, stamp):
        if not self.global_voxels:
            return
        values = list(self.global_voxels.values())
        points = np.asarray([value[0] for value in values], dtype=np.float32)
        colours = np.asarray([value[1] for value in values], dtype=np.uint8)
        self.pointcloud_pub.publish(self._pointcloud(points, colours, frame_id, stamp))

    @staticmethod
    def _colour_for_label(label):
        if label in CLASS_COLOURS:
            return CLASS_COLOURS[label]
        palette = (
            (235, 87, 87), (66, 165, 245), (102, 187, 106), (255, 202, 40),
            (171, 71, 188), (38, 198, 218), (255, 112, 67), (156, 204, 101),
        )
        return palette[zlib.crc32(label.encode()) % len(palette)]

    def _publish_overlay(self, bgr, detections, source_msg):
        overlay = bgr.copy()
        # Small masks are painted last, making boundaries easier to inspect.
        for label, _score, mask in sorted(detections, key=lambda item: int(item[2].sum()), reverse=True):
            rgb = np.asarray(self._colour_for_label(label), dtype=np.float32)
            bgr_colour = rgb[::-1]
            overlay[mask] = (0.42 * overlay[mask] + 0.58 * bgr_colour).astype(np.uint8)
        output = self.bridge.cv2_to_imgmsg(overlay, encoding='bgr8')
        output.header = source_msg.header
        self.overlay_pub.publish(output)

    def _publish(self, frame_id, stamp):
        all_points, all_colours = [], []
        markers = MarkerArray()
        marker_id = 0
        if len(self.background_points):
            all_points.append(self.background_points)
            all_colours.append(np.repeat(
                np.array([(95, 95, 105)], dtype=np.uint8), len(self.background_points), axis=0))
        for label in sorted(self.voxels):
            points = np.asarray(list(self.voxels[label].values()), dtype=np.float32)
            if not len(points):
                continue
            colour = self._colour_for_label(label)
            all_points.append(points)
            all_colours.append(np.repeat(np.array([colour], dtype=np.uint8), len(points), axis=0))
            if self.get_parameter('run_dbl_gng').value:
                graph_points = points[::max(1, len(points) // self.max_graph_points)]
                graph = self.gng.fit(graph_points)
                markers.markers.extend(self._graph_markers(
                    graph, label, colour, frame_id, stamp, marker_id))
                marker_id += 2
        if all_points:
            self.pointcloud_pub.publish(self._pointcloud(
                np.concatenate(all_points), np.concatenate(all_colours), frame_id, stamp))
            self.graph_pub.publish(markers)

    @staticmethod
    def _pointcloud(points, colours, frame_id, stamp):
        msg = PointCloud2()
        msg.header.frame_id, msg.header.stamp = frame_id, stamp
        msg.height, msg.width, msg.is_dense = 1, len(points), True
        msg.fields = [
            PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
            PointField(name='rgba', offset=12, datatype=PointField.UINT32, count=1),
        ]
        rgba = ((255 << 24) | (colours[:, 0].astype(np.uint32) << 16) |
                (colours[:, 1].astype(np.uint32) << 8) | colours[:, 2].astype(np.uint32))
        packed = np.empty(len(points), dtype=[('x', '<f4'), ('y', '<f4'), ('z', '<f4'), ('rgba', '<u4')])
        packed['x'], packed['y'], packed['z'], packed['rgba'] = points[:, 0], points[:, 1], points[:, 2], rgba
        msg.point_step, msg.row_step, msg.data = 16, 16 * len(points), packed.tobytes()
        return msg

    @staticmethod
    def _graph_markers(graph, label, colour, frame_id, stamp, marker_id):
        red, green, blue = (value / 255.0 for value in colour)
        nodes = Marker()
        nodes.header.frame_id, nodes.header.stamp = frame_id, stamp
        nodes.ns, nodes.id, nodes.type, nodes.action = f'dbl_gng/{label}', marker_id, Marker.SPHERE_LIST, Marker.ADD
        nodes.scale.x = nodes.scale.y = nodes.scale.z = 0.06
        nodes.color.r, nodes.color.g, nodes.color.b, nodes.color.a = red, green, blue, 0.95
        nodes.points = [Point(x=float(p[0]), y=float(p[1]), z=float(p[2])) for p in graph.positions.values()]
        edges = Marker()
        edges.header.frame_id, edges.header.stamp = frame_id, stamp
        edges.ns, edges.id, edges.type, edges.action = f'dbl_gng/{label}', marker_id + 1, Marker.LINE_LIST, Marker.ADD
        edges.scale.x = 0.02
        edges.color.r, edges.color.g, edges.color.b, edges.color.a = red, green, blue, 0.8
        for edge in graph.edges:
            first, second = tuple(edge)
            for point in (graph.positions[first], graph.positions[second]):
                edges.points.append(Point(x=float(point[0]), y=float(point[1]), z=float(point[2])))
        return [nodes, edges]

    def _on_save_semantic_map(self, _request, response):
        with self._lock:
            voxels = {label: dict(cells) for label, cells in self.voxels.items()}
            global_voxels = dict(self.global_voxels)
        stem = (self.get_parameter('save_stem').value or '').strip()
        if not stem:
            stem = time.strftime('semantic3d_%Y%m%d_%H%M%S')
        maps_dir = Path(self.get_parameter('maps_dir').value)
        try:
            maps_dir.mkdir(parents=True, exist_ok=True)
            n_points = self._write_semantic_map(maps_dir, stem, voxels, global_voxels)
        except Exception as exc:
            response.success = False
            response.message = f'Gagal menyimpan peta 3D: {exc}'
            self.get_logger().error(response.message)
            return response
        response.success = True
        response.message = f'Peta 3D disimpan: {stem}_semantic3d.ply ({n_points} titik).'
        self.get_logger().info(response.message)
        return response

    def _write_semantic_map(self, maps_dir, stem, voxels, global_voxels):
        """Tulis point cloud 3D di frame ``map`` dan manifest pasangannya.

        Peta 2D tidak diraster ulang: ``<stem>.yaml/.pgm`` tetap menjadi
        occupancy map asli. Berkas PLY dan JSON di bawah memakai stem serta
        frame yang sama, sehingga ketiganya adalah satu paket peta 2D+3D.
        DBL-GNG hanya dimasukkan ke manifest bila mode berlabel dipakai.
        """
        all_points, all_colours = [], []
        graph_entry = {}
        if voxels:
            for label in sorted(voxels):
                points = np.asarray(list(voxels[label].values()), dtype=np.float32)
                if not len(points):
                    continue
                colour = self._colour_for_label(label)
                all_points.append(points)
                all_colours.append(np.repeat(np.array([colour], dtype=np.uint8), len(points), axis=0))
                graph_points = points[::max(1, len(points) // self.max_graph_points)]
                graph = self.gng.fit(graph_points)
                node_ids = list(graph.positions)
                index_of = {node_id: i for i, node_id in enumerate(node_ids)}
                graph_entry[label] = {
                    'color': list(int(c) for c in colour),
                    'nodes': [[float(v) for v in graph.positions[n]] for n in node_ids],
                    'edges': [[index_of[a], index_of[b]] for a, b in graph.edges
                              if a in index_of and b in index_of],
                }
        elif global_voxels:
            values = list(global_voxels.values())
            all_points.append(np.asarray([v[0] for v in values], dtype=np.float32))
            all_colours.append(np.asarray([v[1] for v in values], dtype=np.uint8))

        points = np.concatenate(all_points, axis=0) if all_points else np.empty((0, 3), dtype=np.float32)
        colours = np.concatenate(all_colours, axis=0) if all_colours else np.empty((0, 3), dtype=np.uint8)

        ply_path = maps_dir / f'{stem}_semantic3d.ply'
        with open(ply_path, 'w', encoding='ascii') as stream:
            stream.write('ply\nformat ascii 1.0\n')
            stream.write(f'element vertex {len(points)}\n')
            stream.write('property float x\nproperty float y\nproperty float z\n')
            stream.write('property uchar red\nproperty uchar green\nproperty uchar blue\n')
            stream.write('end_header\n')
            for (x, y, z), (r, g, b) in zip(points, colours):
                stream.write(f'{x} {y} {z} {int(r)} {int(g)} {int(b)}\n')

        # Nama historis dipertahankan agar dashboard/skrip lama tetap dapat
        # membacanya, tetapi isinya kini juga manifest paket 2D+3D. Pada mode
        # classless_global, ``classes`` kosong dengan sengaja: tahap ini murni
        # RGB-D + SAM overlay, bukan DBL-GNG atau klasifikasi objek.
        graph_path = maps_dir / f'{stem}_semantic3d_graph.json'
        with open(graph_path, 'w', encoding='utf-8') as stream:
            json.dump({
                'format': 'mrm1_semantic_map_bundle/v1',
                'map_frame': self.map_frame,
                'mapping_mode': self.mapping_mode,
                'map_2d': {
                    'yaml': f'{stem}.yaml',
                    'occupancy_image': f'{stem}.pgm',
                },
                'map_3d': {
                    'pointcloud': ply_path.name,
                    'point_count': int(len(points)),
                    'colour': 'rgb',
                },
                'classes': graph_entry,
            }, stream, indent=2)

        return len(points)


def main():
    rclpy.init()
    node = SemanticGraph()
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
