#!/usr/bin/env python3
"""Simpan snapshot RGB-D + pointcloud dari ZED (zed_local:=true, default di Jetson) atau dari
topik /semantic_transport laptop (zed_local:=false) untuk uji offline.

  ros2 run mrm1_semantic_mapping rgbd_snapshot --ros-args -p count:=5 -p interval_s:=2.0

Scan per tanaman (misi semantic map, robot diangkat/ditaruh manual ke tiap tanaman):

  ros2 run mrm1_semantic_mapping plant_scan --ros-args -p mission:=gh_20261021 \
      -p registry:=$HOME/mrm1_ws/maps/greenhouse_plants.json
  lalu ketik ID tanaman (mis. GHB-R1-03) + Enter tiap kali robot sudah di depan tanaman.
  Mode pemandu (default): YOLO mencari polybag paling tengah, mengukur jaraknya dari
  depth dan memberi arahan MAJU/MUNDUR/GESER sampai jarak = target_distance_m
  (0.8 m, kamera -> permukaan depan polybag); frame diambil otomatis bila pas.

Tiap snapshot -> <output_dir>/<YYYYmmdd_HHMMSS_mmm>/, atau dengan plant_id ->
<output_dir>/<mission>/<plant_id>/<YYYYmmdd_HHMMSS_mmm>/ (+ scan.json):
  rgb_full.png      RGB resolusi penuh (topik rgb_full)
  rgb.png           RGB selaras piksel dengan depth
  depth_mm.png      depth uint16 milimeter (0 = tidak valid)
  depth_m.npy       depth float32 meter (NaN = tidak valid)
  camera_info.json  intrinsik depth/rgb dan rgb_full, stamp, frame_id
  cloud.ply         pointcloud berwarna (meter, frame kamera optical)
  scan.json         (hanya scan tanaman) mission, plant_id, urutan frame
"""
import json
import threading
import time
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from message_filters import ApproximateTimeSynchronizer, Subscriber
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Int32

from .plant_density_offline import fit_ground_plane


def _info_dict(info):
    return {'width': info.width, 'height': info.height, 'k': list(info.k),
            'distortion_model': info.distortion_model, 'd': list(info.d)}


def write_ply(path, points, colours_bgr):
    vertex = np.empty(len(points), dtype=[('x', '<f4'), ('y', '<f4'), ('z', '<f4'),
                                          ('red', 'u1'), ('green', 'u1'), ('blue', 'u1')])
    vertex['x'], vertex['y'], vertex['z'] = points[:, 0], points[:, 1], points[:, 2]
    vertex['red'], vertex['green'], vertex['blue'] = colours_bgr[:, 2], colours_bgr[:, 1], colours_bgr[:, 0]
    header = ('ply\nformat binary_little_endian 1.0\n'
              f'element vertex {len(points)}\n'
              'property float x\nproperty float y\nproperty float z\n'
              'property uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n')
    with open(path, 'wb') as handle:
        handle.write(header.encode('ascii'))
        handle.write(vertex.tobytes())


class RgbdSnapshot(Node):
    def __init__(self):
        super().__init__('rgbd_snapshot')
        self.declare_parameter('count', 1)
        self.declare_parameter('interval_s', 2.0)
        self.declare_parameter('output_dir', str(Path.home() / 'mrm1_ws' / 'captures'))
        self.declare_parameter('min_depth_m', 0.2)
        self.declare_parameter('max_depth_m', 10.0)
        self.declare_parameter('mission', '')
        self.declare_parameter('plant_id', '')
        self.mission = str(self.get_parameter('mission').value)
        self.plant_id = str(self.get_parameter('plant_id').value)
        self.frame_index = 0
        self.aiming, self.ok_streak, self.aim_info, self.yolo = False, 0, None, None
        self.yolo_imgsz = 640
        # Opsional (dashboard): status.json + preview.jpg pemandu ditulis ke folder ini.
        self.declare_parameter('status_dir', '')
        self.status_dir = Path(str(self.get_parameter('status_dir').value)).expanduser() \
            if self.get_parameter('status_dir').value else None
        self.frames_saved = 0
        # Sapuan tilt (scan 3 sudut): setelah pemandu PAS di aim_tilt, servo DS3218 digerakkan ke tiap
        # sudut tilt_sweep ("45,85,115"), tiap sudut `count` frame, lalu kembali ke aim_tilt.
        self.declare_parameter('tilt_sweep', '')
        self.declare_parameter('aim_tilt', 55)
        self.declare_parameter('servo_settle_s', 2.5)
        # edge_url kosong (default di Jetson) = servo lewat topik ROS servo_topic; isi untuk jalur HTTP lama.
        self.declare_parameter('edge_url', '')
        self.declare_parameter('servo_topic', '/camera/ds3218/angle')
        # zed_local: baca topik ZED langsung (RGB dan depth satu resolusi); false = /semantic_transport/*.
        self.declare_parameter('zed_local', False)  # laptop: baca /semantic_transport (Zenoh); True hanya di Jetson
        self.declare_parameter('zed_rgb_topic', '/zed/zed_node/rgb/image_rect_color')
        self.declare_parameter('zed_depth_topic', '/zed/zed_node/depth/depth_registered')
        self.declare_parameter('zed_info_topic', '/zed/zed_node/rgb/camera_info')
        self.sweep = sorted(int(v) for v in str(self.get_parameter('tilt_sweep').value).replace(' ', '').split(',') if v)
        self.aim_tilt = int(self.get_parameter('aim_tilt').value)
        self.settle_ns = int(float(self.get_parameter('servo_settle_s').value) * 1e9)
        self.edge_url = str(self.get_parameter('edge_url').value).rstrip('/')
        self.servo_topic = str(self.get_parameter('servo_topic').value)
        self.servo_pub = self.create_publisher(Int32, self.servo_topic, 10)
        self.sweep_queue, self.current_tilt, self.sweep_id, self.settle_until = [], None, '', 0
        self.count_per_view = int(self.get_parameter('count').value)
        self.remaining = int(self.get_parameter('count').value)
        self.interval_ns = int(float(self.get_parameter('interval_s').value) * 1e9)
        self.output_dir = Path(self.get_parameter('output_dir').value)
        self.bridge = CvBridge()
        self._last_ns = 0
        self.done = False
        if self.get_parameter('zed_local').value:
            qos = qos_profile_sensor_data  # publisher ZED best-effort
            rgb_sub = Subscriber(self, Image, str(self.get_parameter('zed_rgb_topic').value), qos_profile=qos)
            depth_sub = Subscriber(self, Image, str(self.get_parameter('zed_depth_topic').value), qos_profile=qos)
            info_sub = Subscriber(self, CameraInfo, str(self.get_parameter('zed_info_topic').value), qos_profile=qos)
            # ZED: RGB dan depth satu resolusi, jadi rgb == rgb_full dan info == info_full.
            subs = [rgb_sub, depth_sub, info_sub, rgb_sub, info_sub]
        else:
            subs = [Subscriber(self, Image, '/semantic_transport/rgb'),
                    Subscriber(self, Image, '/semantic_transport/depth'),
                    Subscriber(self, CameraInfo, '/semantic_transport/camera_info'),
                    Subscriber(self, Image, '/semantic_transport/rgb_full'),
                    Subscriber(self, CameraInfo, '/semantic_transport/camera_info_full')]
        # Semua topik berasal dari satu frame dengan stamp identik.
        self.sync = ApproximateTimeSynchronizer(subs, 10, 0.01)
        self.sync.registerCallback(self._synced)
        self.get_logger().info(f'Menunggu frame RGB-D; {self.remaining} snapshot ke {self.output_dir}')

    def _synced(self, rgb_msg, depth_msg, info, full_msg, full_info):
        now = self.get_clock().now().nanoseconds
        if self.done or now - self._last_ns < self.interval_ns:
            return
        self._last_ns = now
        rgb = self.bridge.imgmsg_to_cv2(rgb_msg, 'bgr8')
        full = self.bridge.imgmsg_to_cv2(full_msg, 'bgr8')
        depth = self.bridge.imgmsg_to_cv2(depth_msg, 'passthrough').astype(np.float32)
        lo, hi = float(self.get_parameter('min_depth_m').value), float(self.get_parameter('max_depth_m').value)
        valid = np.isfinite(depth) & (depth > lo) & (depth < hi)
        if now < self.settle_until:
            return  # servo masih bergerak / frame lama masih dalam perjalanan Zenoh
        if self.aiming:
            self._aim(full, depth, valid, info)
            return

        out = self.output_dir
        if self.plant_id:
            out = out / (self.mission or datetime.now().strftime('misi_%Y%m%d')) / self.plant_id
        out = out / datetime.now().strftime('%Y%m%d_%H%M%S_%f')[:-3]
        out.mkdir(parents=True, exist_ok=True)
        cv2.imwrite(str(out / 'rgb_full.png'), full)
        cv2.imwrite(str(out / 'rgb.png'), rgb)
        depth_mm = np.where(valid, np.clip(depth * 1000.0, 0, 65535), 0).astype(np.uint16)
        cv2.imwrite(str(out / 'depth_mm.png'), depth_mm)
        np.save(out / 'depth_m.npy', np.where(valid, depth, np.nan).astype(np.float32))

        fx, fy, cx, cy = info.k[0], info.k[4], info.k[2], info.k[5]
        v, u = np.nonzero(valid)
        z = depth[v, u]
        points = np.stack([(u - cx) * z / fx, (v - cy) * z / fy, z], axis=1)
        write_ply(out / 'cloud.ply', points, rgb[v, u])
        (out / 'camera_info.json').write_text(json.dumps({
            'stamp': {'sec': depth_msg.header.stamp.sec, 'nanosec': depth_msg.header.stamp.nanosec},
            'frame_id': depth_msg.header.frame_id,
            'depth_and_rgb': _info_dict(info),
            'rgb_full': _info_dict(full_info),
            'depth_valid_range_m': [lo, hi],
            'points': int(len(points)),
        }, indent=2))
        if self.plant_id:
            scan = {'mission': self.mission, 'plant_id': self.plant_id, 'frame_index': self.frame_index,
                    'aim': self.aim_info}
            if self.current_tilt is not None:
                scan.update(sweep_id=self.sweep_id, tilt_deg=self.current_tilt, aim_tilt_deg=self.aim_tilt,
                            view=self.view_name(self.current_tilt), reference=self.current_tilt == self.sweep[0])
            (out / 'scan.json').write_text(json.dumps(scan, indent=2))
            self.frame_index += 1
        self.remaining -= 1
        finished = self.remaining <= 0 and not self.sweep_queue
        if self.plant_id:
            self.frames_saved += 1
            self.write_status('done' if finished else 'capturing', f'{self.frames_saved} frame tersimpan'
                              + (f' (sudut {self.view_name(self.current_tilt)} {self.current_tilt}°)'
                                 if self.current_tilt is not None else ''),
                              frames_saved=self.frames_saved, frames_total=self.frames_total(),
                              tilt_deg=self.current_tilt)
        self.get_logger().info(
            f'Snapshot {self.plant_id + "/" if self.plant_id else ""}{out.name}: rgb_full {full.shape[1]}x{full.shape[0]}, '
            f'depth {depth.shape[1]}x{depth.shape[0]}, {len(points)} titik; sisa {self.remaining}')
        if self.remaining <= 0:
            if self.sweep_queue:
                self._next_tilt()
            else:
                if self.current_tilt is not None:
                    self._set_servo(self.aim_tilt)
                    self.current_tilt = None
                self.done = True


    def _aim(self, full, depth, valid, info):
        """Satu langkah pemandu posisi: ukur polybag paling tengah, beri arahan, tandai bila pas."""
        target = float(self.get_parameter('target_distance_m').value)
        tol = float(self.get_parameter('distance_tolerance_m').value)
        res = self.yolo.predict(full, imgsz=self.yolo_imgsz, conf=0.4, classes=[2], device=0, verbose=False)[0]
        h, w = full.shape[:2]
        if len(res.boxes) == 0:
            self.ok_streak = 0
            self._guide(full, 'polybag tidak terlihat -- arahkan kamera ke polybag target',
                        problems=['polybag tidak terlihat'])
            return
        boxes = res.boxes.xyxy.cpu().numpy()
        f = depth.shape[1] / w
        bags = []
        for bx in boxes:
            # Bagian tengah box saja (60%) agar tepi/latar tidak ikut.
            px0, px1 = int((bx[0] + 0.2 * (bx[2] - bx[0])) * f), int((bx[2] - 0.2 * (bx[2] - bx[0])) * f)
            py0, py1 = int((bx[1] + 0.2 * (bx[3] - bx[1])) * f), int((bx[3] - 0.2 * (bx[3] - bx[1])) * f)
            patch = depth[py0:py1, px0:px1][valid[py0:py1, px0:px1]]
            if patch.size >= 20:
                bags.append((float(np.median(patch)), bx))
        if not bags:
            self.ok_streak = 0
            self._guide(full, 'depth polybag tidak valid -- terlalu dekat/silau?',
                        problems=['depth polybag tidak valid'], boxes=boxes)
            return
        # Target = barisan terdepan (<= 0.3 m di belakang polybag terdekat), lalu yang paling tengah;
        # polybag baris belakang yang kebetulan di tengah gambar tidak boleh menang.
        nearest = min(z for z, _ in bags)
        front = [(z, bx) for z, bx in bags if z <= nearest + 0.3]
        centre = lambda bx: (bx[0] + bx[2]) / 2
        z, (x0, y0, x1, y1) = min(front, key=lambda item: abs(centre(item[1]) - w / 2))
        left = [it for it in front if centre(it[1]) < w / 2]
        right = [it for it in front if centre(it[1]) > w / 2]
        virtual = abs((x0 + x1) / 2 - w / 2) > 0.2 * w and left and right
        if virtual:
            # Polybag target tertutup daun/lengan: pakai titik tengah dua tetangga sebaris
            # (sama dengan polybag virtual di plant_density_offline).
            zl, bl = max(left, key=lambda it: centre(it[1]))
            zr, br = min(right, key=lambda it: centre(it[1]))
            z, mid = (zl + zr) / 2, (centre(bl) + centre(br)) / 2
            x0, x1 = mid - 1, mid + 1
        lateral = ((x0 + x1) / 2 * f - info.k[2]) * z / info.k[0]
        edge = 0.01 * w
        whole = virtual or (x0 > edge and x1 < w - edge)
        # Lantai = bidang yang sama yang dipakai plant_density_offline (RANSAC pada depth),
        # bukan tebakan dari tepi bawah box: polybag boleh terpotong bawah asal lantai di sampingnya terlihat.
        floor = fit_ground_plane(np.where(valid, depth, np.nan), info.k, 60.0, max_points=8000) is not None
        problems = []
        dz = z - target
        if abs(dz) > tol:
            problems.append(f'{"MAJU" if dz > 0 else "MUNDUR"} {abs(dz) * 100:.0f} cm')
        if abs(lateral) > 0.10:
            problems.append(f'GESER {abs(lateral) * 100:.0f} cm ke {"KANAN" if lateral > 0 else "KIRI"}')
        if not whole:
            problems.append('polybag terpotong di tepi gambar')
        if not floor:
            problems.append('lantai tidak terdeteksi di depth (pastikan lantai di sekitar polybag terlihat)')
        measured = {'distance_m': round(z, 3), 'lateral_m': round(lateral, 3), 'virtual': bool(virtual),
                    'floor': bool(floor), 'target_distance_m': target, 'tolerance_m': tol}
        target_box = (x0, y0, x1, y1)
        if problems:
            self.ok_streak = 0
            self._guide(full, f'jarak {z:.2f} m{" (VIRTUAL: tengah 2 tetangga)" if virtual else ""} '
                        f'(target {target:.2f}+-{tol:.2f}): ' + '; '.join(problems),
                        problems=problems, boxes=boxes, target_box=target_box, **measured)
            return
        self.ok_streak += 1
        self._guide(full, f'jarak {z:.2f} m{" (VIRTUAL: tengah 2 tetangga)" if virtual else ""}, '
                    f'geser {lateral * 100:+.0f} cm -- PAS ({self.ok_streak}/2), robot jangan digerakkan',
                    boxes=boxes, target_box=target_box, **measured)
        if self.ok_streak >= 2:
            self.aim_info = {'polybag_distance_m': round(z, 3), 'lateral_m': round(lateral, 3),
                             'target_distance_m': target, 'virtual_polybag': bool(virtual)}
            self.aiming, self._last_ns = False, 0
            if self.sweep:
                self.start_sweep()
            print('  [pemandu] posisi OK, mengambil frame...')
            self.write_status('capturing', 'posisi OK, mengambil frame...', frames_saved=0, **measured)

    def _guide(self, full, text, problems=(), boxes=(), target_box=None, **measured):
        """Cetak arahan pemandu dan (bila status_dir) tulis status.json + preview.jpg untuk dashboard."""
        print(f'  [pemandu] {text}')
        if self.status_dir is None:
            return
        scale = 960.0 / full.shape[1]
        preview = cv2.resize(full, (960, int(full.shape[0] * scale)))
        for bx in boxes:
            cv2.rectangle(preview, (int(bx[0] * scale), int(bx[1] * scale)),
                          (int(bx[2] * scale), int(bx[3] * scale)), (170, 170, 170), 2)
        if target_box is not None:
            colour = (60, 200, 60) if not problems else (40, 160, 255)
            x0, y0, x1, y1 = (int(v * scale) for v in target_box)
            cv2.rectangle(preview, (x0, y0), (x1, y1), colour, 4)
            cv2.line(preview, ((x0 + x1) // 2, 0), ((x0 + x1) // 2, preview.shape[0]), colour, 1)
        cv2.line(preview, (480, 0), (480, preview.shape[0]), (255, 255, 255), 1)
        self.status_dir.mkdir(parents=True, exist_ok=True)
        tmp = self.status_dir / 'preview.tmp.jpg'
        cv2.imwrite(str(tmp), preview, [cv2.IMWRITE_JPEG_QUALITY, 75])
        tmp.replace(self.status_dir / 'preview.jpg')
        self.write_status('aiming', text, problems=list(problems), ok_streak=self.ok_streak, **measured)

    def view_name(self, tilt):
        if len(self.sweep) == 3:
            return ('bawah', 'tengah', 'atas')[self.sweep.index(tilt)]
        return f'v{self.sweep.index(tilt)}'

    def frames_total(self):
        return self.count_per_view * max(1, len(self.sweep))

    def _set_servo(self, angle):
        if not self.edge_url:
            # Beri waktu discovery DDS (node baru saja dibuat) sebelum menyimpulkan servo tidak ada.
            for _ in range(30):
                if self.servo_pub.get_subscription_count() > 0:
                    break
                time.sleep(0.1)
            if self.servo_pub.get_subscription_count() == 0:
                print(f'  [sapuan] GAGAL set servo {angle}°: tidak ada subscriber {self.servo_topic} '
                      '(service mrm1_servokamera aktif?)')
                return False
            msg = Int32()
            msg.data = int(angle)
            self.servo_pub.publish(msg)
            return True
        from urllib.request import Request, urlopen
        try:
            urlopen(Request(f'{self.edge_url}/api/servo/ds3218', data=json.dumps({'angle': int(angle)}).encode(),
                            method='POST', headers={'Content-Type': 'application/json'}), timeout=3).read()
            return True
        except Exception as error:  # noqa: BLE001
            print(f'  [sapuan] GAGAL set servo {angle}°: {error}')
            return False

    def start_sweep(self):
        self.sweep_queue = list(self.sweep)
        self.sweep_id = datetime.now().strftime('%Y%m%d_%H%M%S')
        self._next_tilt()

    def _next_tilt(self):
        tilt = self.sweep_queue.pop(0)
        if not self._set_servo(tilt):
            # Tanpa servo, sudut frame tidak diketahui -> jangan simpan frame salah label.
            self.sweep_queue, self.done, self.remaining = [], True, 0
            self.write_status('error', f'servo tidak merespons di {tilt}°; cek servo service Jetson')
            self.current_tilt = None
            return
        self.current_tilt, self.remaining = tilt, self.count_per_view
        self.settle_until = self.get_clock().now().nanoseconds + self.settle_ns
        print(f'  [sapuan] servo {tilt}° ({self.view_name(tilt)}), tunggu stabil...')
        self.write_status('capturing', f'servo ke {tilt}° ({self.view_name(tilt)})',
                          frames_saved=self.frames_saved, frames_total=self.frames_total(), tilt_deg=tilt)

    def write_status(self, phase, message, **extra):
        if self.status_dir is None:
            return
        self.status_dir.mkdir(parents=True, exist_ok=True)
        tmp = self.status_dir / 'status.tmp.json'
        tmp.write_text(json.dumps({'phase': phase, 'message': message, 'mission': self.mission,
                                   'plant_id': self.plant_id, 'time': time.time(), **extra}))
        tmp.replace(self.status_dir / 'status.json')


def main():
    rclpy.init()
    node = RgbdSnapshot()
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.5)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def _load_registry(path):
    if not path:
        return None
    try:
        return {p['id'] for p in json.loads(Path(path).expanduser().read_text())['plants']}
    except (OSError, ValueError, KeyError) as exc:
        print(f'Peringatan: registry {path} tidak terbaca ({exc}); ID tidak dicek.')
        return None


def main_plant_scan():
    """Sesi scan interaktif: ketik ID tanaman, node mengambil `count` frame untuk ID itu."""
    rclpy.init()
    node = RgbdSnapshot()
    node.declare_parameter('registry', '')
    node.declare_parameter('guide', True)
    node.declare_parameter('target_distance_m', 0.8)
    node.declare_parameter('distance_tolerance_m', 0.05)
    # Model 4 kelas (daun, buah, polybag, tanah) YOLOv8m-seg; guide hanya pakai box kelas 2.
    default_model = Path.home() / 'models' / 'melon_4cls' / 'best.pt'
    if not default_model.exists():
        default_model = Path.home() / 'grasp_ws' / 'runs' / 'melon_4cls' / 'seg_yolov8m2' / 'weights' / 'best.pt'
    node.declare_parameter('yolo_model', str(default_model))
    node.declare_parameter('yolo_imgsz', 640)
    node.yolo_imgsz = int(node.get_parameter('yolo_imgsz').value)
    guide = bool(node.get_parameter('guide').value)
    # Dashboard mengirim ID lewat stdin tanpa dialog konfirmasi "ulangi?".
    node.declare_parameter('no_confirm', False)
    node.no_confirm = bool(node.get_parameter('no_confirm').value)
    if guide:
        from ultralytics import YOLO
        node.yolo = YOLO(str(node.get_parameter('yolo_model').value))
        print(f"Pemandu jarak aktif: target {node.get_parameter('target_distance_m').value} m "
              'kamera -> permukaan depan polybag (guide:=false untuk mematikan).')
    if node.sweep:
        print(f'Scan multi-sudut: pemandu di tilt {node.aim_tilt}°, lalu servo otomatis ke '
              f'{", ".join(f"{t}° ({node.view_name(t)})" for t in node.sweep)}, {node.count_per_view} frame/sudut.')
    known = _load_registry(str(node.get_parameter('registry').value))
    count = max(1, int(node.get_parameter('count').value))
    node.remaining, node.done = 0, True
    if not node.mission:
        node.mission = datetime.now().strftime('misi_%Y%m%d')
    scanned = set()
    stop = threading.Event()

    def ask():
        while not stop.is_set():
            try:
                text = input(f'\n[{node.mission}] ID tanaman (q = selesai, sudah {len(scanned)}): ').strip()
            except EOFError:
                text = 'q'
            if text.lower() in ('q', 'quit', 'selesai'):
                stop.set()
                return
            if not text:
                continue
            plant_id = text.upper()
            if known is not None and plant_id not in known:
                print(f'  {plant_id} tidak ada di registry; ketik ulang (ID terdaftar: {", ".join(sorted(known))})')
                node.write_status('error', f'{plant_id} tidak ada di registry')
                continue
            if plant_id in scanned and not node.no_confirm and \
                    input(f'  {plant_id} sudah discan; ulangi? (y/N): ').strip().lower() != 'y':
                continue
            node.plant_id, node.frame_index, node.frames_saved = plant_id, 0, 0
            node.aiming, node.ok_streak, node.aim_info = guide, 0, None
            if node.sweep:
                # Pemandu selalu di aim_tilt (mis. sapuan sebelumnya dibatalkan di sudut lain).
                node._set_servo(node.aim_tilt)
                node.current_tilt, node.sweep_queue = None, []
                node.settle_until = node.get_clock().now().nanoseconds + node.settle_ns
            node.write_status('aiming' if guide else 'capturing', f'mulai {plant_id}', frames_saved=0)
            node._last_ns, node.remaining, node.done = 0, count, False
            if node.sweep and not guide:
                node.start_sweep()
            while not node.done and not stop.is_set():
                stop.wait(0.2)
            if not node.done:
                print(f'  {plant_id} DIBATALKAN: frame belum tersimpan')
                node.write_status('cancelled', f'{plant_id} dibatalkan, frame belum tersimpan')
                node.aiming, node.remaining, node.done = False, 0, True
                return
            scanned.add(plant_id)
            print(f'  OK {plant_id}: {node.frames_saved} frame tersimpan di {node.output_dir / node.mission / plant_id}')
            if known is not None:
                left = sorted(known - scanned)
                print(f'  Belum discan ({len(left)}): {", ".join(left) if left else "-"}')

    node.plant_id = ''
    node.write_status('ready', 'siap menerima ID tanaman')
    thread = threading.Thread(target=ask, daemon=True)
    thread.start()
    try:
        while rclpy.ok() and not stop.is_set():
            rclpy.spin_once(node, timeout_sec=0.2)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        stop.set()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
