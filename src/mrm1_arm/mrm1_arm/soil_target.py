#!/usr/bin/env python3
"""
Target lengan = tanah di dalam polybag, dari kamera ZED (Subbab 3.3.4, Pers. 3.6) -- LAPTOP.

/arm/scan_soil (std_srvs/Trigger)
  1 snapshot RGB-D (rgbd_snapshot) -> pipeline semantic yang SAMA dengan Misi 4
  (plant_density_offline, YOLOv8m-seg 4 kelas + validasi tanah-di-dalam-polybag) ->
  titik tanah tanaman target -> median permukaan tanah di frame kamera -> TF ke frame
  `odom` (diam; tetap benar walau platform direposisi IK) -> titik tancap:
    * digeser `insert_offset` m MENJAUHI robot (ruang lengan dari dinding polybag
      yang menghadap robot; lengan masuk polybag dari sisi robot),
    * sumbu gripper = tanah + `sensor_length` - `insert_depth` (sensor tegak ke bawah,
      gripper mendatar sesuai proposal Subbab 3.3.6).
/arm/insert_soil (std_srvs/Trigger)
  urutan ke /arm/ik_target (menunggu /arm/ik_target_executed tiap titik):
    atas polybag (ujung sensor `rim_clearance` di atas bibir) -> turun bertahap ->
    tancap -> tahan `dwell_s` -> naik ke atas bibir -> /arm/go_rest.
  Selama urutan, hold_s arm_ik_node di-0-kan supaya tidak pulang sendiri di tengah jalan.

Ukuran (user 2026-10-28): sensor 5 cm dari sumbu gripper, masuk 2 cm; bibir polybag
25,5 cm dari lantai, tanah rata-rata 11 cm di bawah bibir; diameter polybag 30,5 cm.

  ros2 run mrm1_arm soil_target
  ros2 service call /arm/scan_soil std_srvs/srv/Trigger
  ros2 service call /arm/insert_soil std_srvs/srv/Trigger
"""
import json
import math
import os
import shlex

# Default = domain laptop lama (7 + Cyclone loopback). Dikunci SEBELUM rclpy dimuat
# supaya node ini tidak "tuli" bila terminal lupa export; nilainya bisa diganti lewat
# MRM1_ROS_DOMAIN_ID/MRM1_RMW_IMPLEMENTATION/MRM1_CYCLONEDDS_URI (mis. unit systemd
# Jetson, domain 0) tanpa mengubah perilaku laptop yang sudah teruji.
os.environ['ROS_DOMAIN_ID'] = os.environ.get('MRM1_ROS_DOMAIN_ID', '7')
os.environ['RMW_IMPLEMENTATION'] = os.environ.get('MRM1_RMW_IMPLEMENTATION', 'rmw_cyclonedds_cpp')
os.environ['CYCLONEDDS_URI'] = os.environ.get(
    'MRM1_CYCLONEDDS_URI', 'file:///home/ais/mrm1_ws/config/cyclonedds_laptop.xml')

import subprocess
import math
import threading
from datetime import datetime
import time
from pathlib import Path

import numpy as np
import rclpy
from mrm1_arm.clean_run import run_clean
from geometry_msgs.msg import PointStamped, TransformStamped
from rosidl_runtime_py.set_message import set_message_fields
from .session_measurements import DwellSamples, save_no_sensor, save_samples
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters, GetParameters
from sensor_msgs.msg import JointState
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener
import tf2_geometry_msgs  # noqa: F401  (registrasi do_transform_point)

from mrm1_algorithms.arm_kinematics import MRM1_REAL_PARAMS
from mrm1_semantic_mapping.soil_map_target import load_target, confirm_local

WS = Path.home() / 'mrm1_ws'
# Checkpoint laptop lama tetap jadi default; MRM1_MODEL_PATH memberi jalur Jetson
# tanpa menghapus default yang sudah teruji. Parameter ROS 'model' tetap bisa
# menimpa keduanya per-peluncuran (lihat declare_parameter di bawah).
def density_command():
    """Perintah analisis semantic.  Bila venv AI ada (ultralytics+torch CUDA, tidak ada di Python sistem), jalankan skrip dengan venv itu."""
    py = os.environ.get('MRM1_AI_PYTHON') or str(Path.home() / 'venvs' / 'mrm1_ai' / 'bin' / 'python')
    if os.path.isfile(py):
        return f'{shlex.quote(py)} "$(ros2 pkg prefix mrm1_semantic_mapping)/lib/mrm1_semantic_mapping/plant_density_offline"'
    return 'ros2 run mrm1_semantic_mapping plant_density_offline'

DEFAULT_MODEL = Path(os.environ.get(
    'MRM1_MODEL_PATH', str(next((c for c in (Path.home() / 'models' / 'melon_4cls' / 'best.pt',) if c.is_file()), Path.home() / 'grasp_ws' / 'runs' / 'melon_4cls' / 'seg_yolov8m2' / 'weights' / 'best.pt'))))


def read_ply_xyz(path):
    data = Path(path).read_bytes()
    head, body = data.split(b'end_header\n', 1)
    n = int(next(l for l in head.decode().splitlines() if l.startswith('element vertex')).split()[-1])
    rec = np.dtype([('x', '<f4'), ('y', '<f4'), ('z', '<f4'), ('r', 'u1'), ('g', 'u1'), ('b', 'u1')])
    arr = np.frombuffer(body[:n * rec.itemsize], dtype=rec)
    return np.stack([arr['x'], arr['y'], arr['z']], axis=1).astype(float)


class SoilTarget(Node):
    def __init__(self):
        super().__init__('soil_target')
        p = self.declare_parameter
        p('odom_frame', 'odom')
        p('base_frame', 'mast_link')
        edge_role = os.environ.get('MRM1_DEPLOYMENT_ROLE') == 'edge' or os.environ.get('ROS_DOMAIN_ID') == '0'
        p('joint_states_topic', '/joint_states' if edge_role else '/remote_joint_states')
        p('soil_topic', '/sensors/soil' if edge_role else '/remote/sensors/soil')
        p('captures_dir', str(WS / 'captures' / 'arm_soil'))
        p('model', str(DEFAULT_MODEL))
        p('semantic_map_path', '')
        # 'true' = tanpa pembacaan sensor valid, penancapan dianggap gagal; 'false' = sensor opsional
        # (dicatat 'tanpa data sensor' dan misi tetap lanjut). String agar bisa disetel per misi.
        p('sensor_required', 'false')
        # 'true' = setelah penancapan: lengan ke pose istirahat LALU lift turun ke limit bawah (home).
        p('home_lift_after_insert', 'true')
        # true: setelah penancapan langsung ke pose home (permintaan operator 2026-11-17); false: naik keluar polybag (langkah lurus) dulu.
        p('retreat_direct_home', 'true')
        p('lift_steps_topic', '/remote/lift/steps')
        p('plant_id', '')
        p('scan_frame_path', '')
        p('session_dir', '')
        p('target_registry', '')
        p('imgsz', 640)
        p('soil_imgsz', 1280)
        p('sensor_length', 0.05)      # sumbu gripper -> ujung sensor (tegak ke bawah)
        p('insert_depth', 0.02)       # kedalaman tancap (dikembalikan 2026-11-22; sensor tidak dipakai)
        p('soil_below_rim', 0.11)     # tanah -> bibir polybag (rata-rata)
        p('rim_clearance', 0.02)      # ujung sensor di atas bibir saat masuk/keluar
        p('insert_offset', 0.04)      # titik tancap digeser menjauhi robot dari pusat tanah
        p('descent_steps', 3)
        p('dwell_s', 5.0)      # dikembalikan 2026-11-22; sensor tanah tidak dipakai
        p('settle_s', 20.0)    # buang pembacaan <20 s setelah penancapan
        p('waypoint_timeout_s', 120.0)
        p('waypoint_attempts', 2)
        self.odom_frame = self.get_parameter('odom_frame').value
        self.base_frame = self.get_parameter('base_frame').value
        self.group = ReentrantCallbackGroup()
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.pub_ik = self.create_publisher(PointStamped, '/arm/ik_target', 10)
        self.pub_target = self.create_publisher(PointStamped, '/arm/soil_target', 10)
        self.pub_status = self.create_publisher(String, '/arm/soil_status', 10)
        self.executed = threading.Event()
        self.create_subscription(PointStamped, '/arm/ik_target_executed',
                                 lambda _m: self.executed.set(), 10, callback_group=self.group)
        self.create_subscription(String, '/arm/ik_status', self._on_ik_status, 10, callback_group=self.group)
        self.ik_failed = threading.Event()
        self.ik_params = self.create_client(SetParameters, '/arm_ik_node/set_parameters', callback_group=self.group)
        self.rest_params = self.create_client(GetParameters, '/arm_ik_node/get_parameters', callback_group=self.group)
        self.joints = {}
        self.joints_at = 0.0
        self.create_subscription(JointState, self.get_parameter('joint_states_topic').value,
                                 self._on_joints, 10, callback_group=self.group)
        self.go_rest = self.create_client(Trigger, '/arm/go_rest', callback_group=self.group)
        # Hasil terstruktur tiap langkah dari arm_ik_node -> direkam per tanaman (arm_steps.json).
        self.ik_result, self.ik_result_at = None, 0.0
        self.arm_steps = []
        self.create_subscription(String, '/arm/ik_result', self._on_ik_result, 10, callback_group=self.group)
        self.home_lift = self.create_client(Trigger, '/arm/home_lift', callback_group=self.group)
        self.lift_steps, self.lift_steps_at = None, 0.0
        from std_msgs.msg import Int32 as _Int32
        self.create_subscription(_Int32, self.get_parameter('lift_steps_topic').value, self._on_lift_steps, 10,
                                 callback_group=self.group)
        self.create_service(Trigger, '/arm/scan_soil', self._on_scan, callback_group=self.group)
        self.create_service(Trigger, '/arm/insert_soil', self._on_insert, callback_group=self.group)
        self.cancelled = threading.Event()
        self.create_service(Trigger, '/arm/cancel_soil', self._on_cancel, callback_group=self.group)
        self.soil_odom = None          # (titik tancap di odom, z tanah di odom)
        self.busy = threading.Lock()
        self.dwell_samples = DwellSamples()
        self.scan_frame = None
        self.create_subscription(String, self.get_parameter('soil_topic').value,
                                 lambda msg: self.dwell_samples.record(msg.data), 10, callback_group=self.group)
        self.get_logger().info('soil_target siap: /arm/scan_soil lalu /arm/insert_soil')

    def _on_ik_result(self, msg):
        try:
            self.ik_result, self.ik_result_at = json.loads(msg.data), time.monotonic()
        except ValueError:
            pass

    def _record_step(self, label, z_target, ok, t0):
        # Hasil IK diterbitkan sebelum event 'executed'; tunggu sebentar bila callback-nya belum tiba.
        end = time.monotonic() + 1.0
        while self.ik_result_at < t0 and time.monotonic() < end:
            time.sleep(0.05)
        result = self.ik_result if self.ik_result_at >= t0 else None
        self.arm_steps.append({'label': label, 'z_target_odom': None if z_target is None else round(float(z_target), 4), 'reached': bool(ok),
                               'time': datetime.now().astimezone().isoformat(timespec='seconds'), 'ik': result})

    def _write_arm_steps(self, res):
        g = self.get_parameter
        session_dir, plant_id = str(g('session_dir').value or ''), str(g('plant_id').value or '')
        if not session_dir or not plant_id:
            return
        try:
            folder = Path(session_dir) / plant_id
            folder.mkdir(parents=True, exist_ok=True)
            doc = {'plant_id': plant_id, 'session_id': Path(session_dir).name, 'steps': self.arm_steps,
                   'outcome': {'success': bool(res.success), 'message': str(res.message)}}
            (folder / 'arm_steps.json').write_text(json.dumps(doc, indent=2, ensure_ascii=False))
        except OSError as exc:
            self.get_logger().warn(f'Gagal menyimpan arm_steps.json: {exc}')

    def _on_lift_steps(self, msg):
        self.lift_steps, self.lift_steps_at = int(msg.data), time.monotonic()

    def _on_joints(self, msg):
        self.joints = dict(zip(msg.name, msg.position))
        self.joints_at = time.monotonic()

    def _return_home(self):
        """Lengan ke pose istirahat (dikonfirmasi <= 4 deg), lalu lift turun ke limit bawah (step 0)."""
        if not self.rest_params.wait_for_service(timeout_sec=2) or not self.go_rest.wait_for_service(timeout_sec=2):
            return False
        params = self.rest_params.call_async(GetParameters.Request(names=['rest_pose']))
        deadline = time.monotonic()+3
        while not params.done() and time.monotonic()<deadline:
            time.sleep(.05)
        if not params.done():
            return False
        targets = params.result().values[0].double_array_value
        names = ('pan_joint', 'shoulder_joint', 'elbow_joint', 'wrist_joint')
        if len(targets) != len(names):
            return False
        # Konfirmasi pose istirahat: toleransi 4 deg; setelah 15 s diterima <= 8 deg (servo bebas beban
        # punya galat tunak), perintah dikirim ulang pada 15 s dan 30 s bila belum sampai.
        start = time.monotonic()
        deadline = start+45
        at_rest = False
        resends = 0
        future = self.go_rest.call_async(Trigger.Request())
        worst = {}
        while time.monotonic()<deadline and not self.cancelled.is_set():
            if future.done() and not future.result().success:
                if resends >= 3:
                    return False
                time.sleep(1.0)                      # IK masih menyelesaikan gerakan sebelumnya
                resends += 1
                future = self.go_rest.call_async(Trigger.Request())
                continue
            elapsed = time.monotonic()-start
            tol = math.radians(4.0 if elapsed < 15 else 8.0)
            if future.done() and time.monotonic()-self.joints_at < 2:
                worst = {n: abs(self.joints[n]-v) for n, v in zip(names, targets) if n in self.joints}
                if len(worst) == len(names) and all(e < tol for e in worst.values()):
                    at_rest = True
                    break
            if future.done() and elapsed > 15*(resends+1) and resends < 2:
                resends += 1
                future = self.go_rest.call_async(Trigger.Request())
            time.sleep(.1)
        if not at_rest:
            self.get_logger().error('Pose istirahat belum tercapai; galat sendi (deg): '
                                    + ', '.join(f'{n} {math.degrees(e):.1f}' for n, e in worst.items()))
            return False
        if str(self.get_parameter('home_lift_after_insert').value).strip().lower() in ('0', 'false', 'no', 'tidak'):
            return True
        # Lift hanya diturunkan setelah lengan terkonfirmasi di pose istirahat (tidak menurunkan lengan terjulur).
        if not self.home_lift.wait_for_service(timeout_sec=2):
            return False
        started = False
        for _ in range(20):
            res_future = self.home_lift.call_async(Trigger.Request())
            end = time.monotonic()+3
            while not res_future.done() and time.monotonic() < end:
                time.sleep(.05)
            if res_future.done() and res_future.result().success:
                started = True
                break
            time.sleep(.5)        # IK masih menyelesaikan gerakan sebelumnya
        if not started:
            return False
        self.get_logger().info('Lengan di pose istirahat; lift turun ke home (limit bawah).')
        deadline = time.monotonic()+90
        zero_since = None
        while time.monotonic() < deadline and not self.cancelled.is_set():
            fresh = time.monotonic()-self.lift_steps_at < 2
            if fresh and self.lift_steps is not None and self.lift_steps <= 0 + 500 and self.lift_steps >= -500:
                zero_since = zero_since or time.monotonic()
                if time.monotonic()-zero_since >= 1.5:
                    self.get_logger().info(f'Lift home (step {self.lift_steps}).')
                    return True
            else:
                zero_since = None
            time.sleep(.1)
        return False

    # ------------------------------------------------------------ status
    def _on_cancel(self, req, res):
        self.cancelled.set()
        self.soil_odom = None
        res.success, res.message = True, 'Urutan sensor dibatalkan; tidak ada waypoint baru.'
        return res

    def _status(self, **data):
        self.pub_status.publish(String(data=json.dumps(data)))
        msg = data.get('pesan', '')
        if data.get('ok') is False:
            self.get_logger().error(msg)
        else:
            self.get_logger().info(msg)

    def _on_ik_status(self, msg):
        try:
            if not json.loads(msg.data).get('ok', True):
                self.ik_failed.set()
        except ValueError:
            pass

    # ------------------------------------------------------------ scan
    def _run(self, cmd, timeout):
        # ROS_DOMAIN_ID/RMW_IMPLEMENTATION/CYCLONEDDS_URI sudah diset di os.environ
        # sebelum rclpy dimuat (lihat atas berkas); jangan menimpanya lagi di sini
        # dengan nilai laptop yang dikodekan keras, supaya override Jetson ikut berlaku.
        env = dict(os.environ, PYTHONUNBUFFERED='1')
        return run_clean(['bash', '-lc', cmd], timeout=timeout, env=env, capture_output=True, text=True)

    def _on_scan(self, _req, res):
        if not self.busy.acquire(blocking=False):
            res.success, res.message = False, 'Sedang sibuk (scan/insert).'
            return res
        self.cancelled.clear()
        try:
            res.success, res.message = self._scan()
            if self.cancelled.is_set():
                self.soil_odom = None
                res.success, res.message = False, 'Scan dibatalkan operator.'
        except Exception as exc:  # pragma: no cover - laporkan ke pemanggil service
            res.success, res.message = False, f'Scan gagal: {exc}'
        finally:
            self.busy.release()
        self._status(ok=res.success, pesan=res.message)
        return res

    def _scan(self):
        self.soil_odom = None  # a failed fresh scan must invalidate any old insertion target
        semantic_path = self.get_parameter('semantic_map_path').value
        plant_id = self.get_parameter('plant_id').value
        prior, prior_doc = load_target(semantic_path, plant_id) if semantic_path else (None, None)
        supplied = self.get_parameter('scan_frame_path').value
        if supplied:
            frame = Path(supplied).expanduser().resolve()
            session = Path(self.get_parameter('session_dir').value).resolve()
            if session not in frame.parents or frame.parent.name != plant_id:
                return False, 'Frame scan tidak sesuai sesi/tanaman.'
            registry = json.loads(Path(self.get_parameter('target_registry').value).read_text())
            address = next(p for p in registry['plants'] if p['id'] == plant_id)
            # Registry selects the search region only; current ground, sidewall and
            # interior depth must still validate the actual insertion surface.
            # Bila semantic map LAMA diberikan, titik tanahnya yang menjadi prior (dikonfirmasi oleh depth
            # frame scan kunjungan ini dan dibatasi koreksi maks. 0,30 m / 0,12 m); tanpa itu, alamat registry.
            if prior is None:
                prior = np.array([address['x'], address['y'], .255-self.get_parameter('soil_below_rim').value])
            scan = json.loads((frame / 'scan.json').read_text())
            if scan.get('plant_id') != plant_id or scan.get('mission') != session.name:
                return False, 'Identitas scan tidak sesuai sesi/tanaman.'
        else:
            root = Path(self.get_parameter('captures_dir').value).expanduser()
            root.mkdir(parents=True, exist_ok=True)
            before = set(root.iterdir())
            snap = self._run(f'ros2 run mrm1_semantic_mapping rgbd_snapshot --ros-args -p count:=1 '
                             f'-p output_dir:={shlex.quote(str(root))}', timeout=60)
            new = sorted(set(root.iterdir()) - before)
            if snap.returncode or not new:
                return False, f'Snapshot gagal (kamera/RGB-D receiver aktif?): {snap.stderr[-300:]}'
            frame = new[-1]
        # Use the image timestamp, not the robot pose after the inference delay.
        captured_info = json.loads((frame / 'camera_info.json').read_text())
        stamp = captured_info['stamp']
        snapshot_time = Time(seconds=stamp['sec'], nanoseconds=stamp['nanosec'])
        try:
            if supplied:
                cached = json.loads((frame / 'robot_transforms.json').read_text())
                if cached['image_stamp'] != stamp:
                    return False, 'Waktu TF tidak sesuai gambar scan.'
                cam_to_odom = TransformStamped()
                set_message_fields(cam_to_odom, cached['camera_to_odom'])
                camera_to_map = TransformStamped()
                set_message_fields(camera_to_map, cached['camera_to_map'])
                map_to_camera = TransformStamped()
                set_message_fields(map_to_camera, cached['map_to_camera'])
            else:
                cam_to_odom = self.tf_buffer.lookup_transform(self.odom_frame, 'camera_color_optical_frame',
                                                              snapshot_time, timeout=Duration(seconds=1.0))
            if prior is not None and not supplied:
                map_to_camera = self.tf_buffer.lookup_transform('camera_color_optical_frame', 'map',
                                                                snapshot_time, timeout=Duration(seconds=1.0))
                camera_to_map = self.tf_buffer.lookup_transform('map', 'camera_color_optical_frame',
                                                                snapshot_time, timeout=Duration(seconds=1.0))
        except TransformException as exc:
            return False, f'TF kamera -> {self.odom_frame}: {exc}'
        self.get_logger().info(f'Snapshot {frame.name}; menjalankan analisis semantic (YOLOv8m-seg)...')
        analysis = frame / 'analysis_seg'
        metrics_path = analysis / 'metrics.json'
        metrics_path.unlink(missing_ok=True)  # hasil lama tidak boleh dipakai bila analisis baru gagal
        proc = self._run(f'{density_command()} {shlex.quote(str(frame))} '
                         f'--model {shlex.quote(str(self.get_parameter("model").value))} --segment '
                         f'--imgsz {self.get_parameter("imgsz").value} --select-target '
                         f'--soil-imgsz {self.get_parameter("soil_imgsz").value}', timeout=300)
        if proc.returncode or not metrics_path.exists():
            return False, f'Analisis gagal: {proc.stderr[-400:]}'
        metrics = json.loads(metrics_path.read_text())
        if prior is not None:
            prior_pt = PointStamped()
            prior_pt.header.frame_id = 'map'
            prior_pt.point.x, prior_pt.point.y, prior_pt.point.z = map(float, prior)
            local = tf2_geometry_msgs.do_transform_point(prior_pt, map_to_camera).point
            prior_camera = np.array([local.x, local.y, local.z])
            info = json.loads((frame / 'camera_info.json').read_text())
            def layer(index, name):
                path = analysis / f'plant{index}_{name}.ply'
                return read_ply_xyz(path) if path.exists() else np.empty((0, 3))
            soil, validation = confirm_local(prior_camera, prior[2], metrics,
                                             np.load(frame / 'depth_m.npy'),
                                             info['depth_and_rgb']['k'], layer)
            source = ('semantic_map+session_scan' if semantic_path else 'session_scan+local_depth') if supplied else 'semantic_map+local_depth'
            centre = np.median(soil, axis=0)
        else:
            target = metrics.get('target_plant')
            if target is None:
                return False, 'Tidak ada polybag target (utuh, barisan terdepan) di citra.'
            target_row = next((row for row in metrics['plants'] if row['plant'] == target), None)
            validation = (target_row or {}).get('soil_validation') or {}
            if validation.get('reason') != 'accepted':
                return False, f"Tanah target belum tervalidasi: {validation.get('reason', 'tidak ada bukti')}"
            soil_path = analysis / f'plant{target}_soil.ply'
            if not soil_path.is_file():
                return False, 'Target polybag ditemukan, tetapi tidak ada titik tanah tervalidasi.'
            soil = read_ply_xyz(soil_path)
            if len(soil) < 30:
                return False, f'Tanah tanaman target hanya {len(soil)} titik; arahkan kamera ke permukaan tanah.'
            centre = np.median(soil, axis=0)
            source = 'camera'
        pt = PointStamped()
        pt.header.frame_id = 'camera_color_optical_frame'
        pt.point.x, pt.point.y, pt.point.z = (float(v) for v in centre)
        if prior is not None:
            confirmed_map = tf2_geometry_msgs.do_transform_point(pt, camera_to_map).point
            correction = np.array([confirmed_map.x, confirmed_map.y, confirmed_map.z]) - prior
            if np.linalg.norm(correction[:2]) > .30 or abs(correction[2]) > .12:
                return False, 'Koreksi depth terlalu jauh dari target semantic; periksa lokalisasi.'
            validation['correction_map_m'] = correction.tolist()
        if supplied:
            # Fresh soil is tied to this ID only if its measured map position agrees
            # with the registry and is unambiguously nearest to the requested plant.
            from .session_measurements import validate_address
            measured = tf2_geometry_msgs.do_transform_point(pt, camera_to_map).point
            registry = json.loads(Path(self.get_parameter('target_registry').value).read_text())
            validate_address(plant_id, (measured.x, measured.y), registry['plants'])
            source = 'semantic_map+session_scan' if semantic_path else 'session_scan+local_depth'
        soil_odom = tf2_geometry_msgs.do_transform_point(pt, cam_to_odom)
        s = np.array([soil_odom.point.x, soil_odom.point.y, soil_odom.point.z])
        # Arah menjauhi robot di bidang mendatar odom: dari sumbu pan (mast_link) ke tanah.
        try:
            mast = self.tf_buffer.lookup_transform(self.odom_frame, self.base_frame, Time(),
                                                   timeout=Duration(seconds=1.0)).transform.translation
        except TransformException as exc:
            return False, f'TF {self.base_frame} -> {self.odom_frame}: {exc}'
        away = s[:2] - np.array([mast.x, mast.y])
        away /= max(np.linalg.norm(away), 1e-6)
        insert_xy = s[:2] + away * float(self.get_parameter('insert_offset').value)
        out = PointStamped()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = self.odom_frame
        out.point.x, out.point.y, out.point.z = float(insert_xy[0]), float(insert_xy[1]), float(s[2])
        self.pub_target.publish(out)
        # Ringkasan dalam {0} saat ini (untuk dicek manusia).
        latest = PointStamped()
        latest.header.frame_id, latest.point = self.odom_frame, out.point     # stamp 0 = TF terbaru
        out_base = self.tf_buffer.transform(latest, self.base_frame, timeout=Duration(seconds=1.0))
        p_m = math.hypot(out_base.point.x - MRM1_REAL_PARAMS.pan_x, out_base.point.y)
        summary = {'source': source, 'plant_id': plant_id, 'semantic_map': semantic_path,
                   'semantic_target_map': prior.tolist() if prior is not None else None,
                   'local_confirmation': validation, 'frame': str(frame), 'soil_points': int(len(soil)),
                   'soil_cam': [round(float(v), 3) for v in centre],
                   'insert_odom': [round(float(v), 3) for v in (*insert_xy, s[2])],
                   'insert_base': [round(out_base.point.x, 3), round(out_base.point.y, 3), round(out_base.point.z, 3)],
                   'p_m': round(p_m, 3)}
        if supplied:
            summary['session_id'] = session.name
            summary['soil_surface_map'] = [float(measured.x), float(measured.y), float(measured.z)]
        (frame / 'soil_target.json').write_text(json.dumps(summary, indent=2))
        if self.cancelled.is_set():
            return False, 'Scan dibatalkan operator.'
        self.scan_frame = frame
        self.soil_odom = (insert_xy, float(s[2]))
        return True, (f'Target {plant_id or "kamera"} dari {source} ({len(soil)} titik). Titik tancap di {{0}}: '
                      f'x={out_base.point.x:.3f} y={out_base.point.y:+.3f} z(tanah)={out_base.point.z:.3f} m, '
                      f'p={p_m:.3f} m. Lanjut: /arm/insert_soil')

    # ------------------------------------------------------------ insert
    def _set_hold(self, value):
        if not self.ik_params.wait_for_service(timeout_sec=2.0):
            return False
        param = Parameter(name='hold_s', value=ParameterValue(type=ParameterType.PARAMETER_DOUBLE,
                                                              double_value=float(value)))
        future = self.ik_params.call_async(SetParameters.Request(parameters=[param]))
        deadline = time.time() + 3.0
        while not future.done() and time.time() < deadline:
            time.sleep(0.05)
        return future.done()

    def _goto(self, z_gripper, label):
        if self.cancelled.is_set() or self.soil_odom is None:
            return False
        xy, _ = self.soil_odom
        msg = PointStamped()
        msg.header.stamp = Time().to_msg()           # 0 = pakai TF terbaru di arm_ik_node
        msg.header.frame_id = self.odom_frame
        msg.point.x, msg.point.y, msg.point.z = float(xy[0]), float(xy[1]), float(z_gripper)
        self.executed.clear()
        self.ik_failed.clear()
        t0 = time.monotonic()
        # Beberapa percobaan: target dikirim ulang bila tidak ada eksekusi dalam batas waktu
        # (mis. reposisi terganggu). Setiap percobaan memakai TF terbaru.
        attempts = max(1, int(self.get_parameter('waypoint_attempts').value))
        per_attempt = float(self.get_parameter('waypoint_timeout_s').value) / attempts
        for attempt in range(attempts):
            msg.header.stamp = Time().to_msg()
            self.pub_ik.publish(msg)
            self.get_logger().info(
                f'-> {label}: sumbu gripper z(odom)={z_gripper:.3f}'
                + (f' (percobaan {attempt + 1}/{attempts})' if attempt else ''))
            deadline = time.time() + per_attempt
            while time.time() < deadline:
                if self.cancelled.is_set():
                    self._record_step(label, z_gripper, False, t0)
                    return False
                if self.executed.wait(0.2):
                    self._record_step(label, z_gripper, True, t0)
                    return True
                if self.ik_failed.is_set():
                    # IK gagal / sedang reposisi: reposisi otomatis memanggil IK lagi -> tunggu.
                    self.ik_failed.clear()
        self._record_step(label, z_gripper, False, t0)
        return False

    def _sensor_required(self):
        return str(self.get_parameter('sensor_required').value).strip().lower() not in ('0', 'false', 'no', 'tidak')

    def _on_insert(self, _req, res):
        if self.soil_odom is None:
            res.success, res.message = False, 'Belum ada target: panggil /arm/scan_soil dulu.'
            return res
        if not self.busy.acquire(blocking=False):
            res.success, res.message = False, 'Sedang sibuk (scan/insert).'
            return res
        self.cancelled.clear()
        self.arm_steps = []
        g = self.get_parameter
        _, soil_z = self.soil_odom
        z_final = soil_z + g('sensor_length').value - g('insert_depth').value
        z_above = soil_z + g('soil_below_rim').value + g('rim_clearance').value + g('sensor_length').value
        steps = max(1, int(g('descent_steps').value))
        plan = [(z_above, 'di atas bibir polybag')]
        plan += [(z_above + (z_final - z_above) * (i + 1) / steps, f'turun {i + 1}/{steps}') for i in range(steps)]
        try:
            self._set_hold(0.0)
            for z, label in plan:
                if not self._goto(z, label):
                    res.success, res.message = False, f'Berhenti: {label} tidak tercapai (cek log arm_ik_node).'
                    break
            else:
                self.get_logger().info(f'Sensor tertancap; tahan {g("dwell_s").value:.0f} s')
                session_dir = g('session_dir').value
                if session_dir:
                    self.dwell_samples.begin(settle_s=float(g('settle_s').value))
                self.cancelled.wait(float(g('dwell_s').value))
                rows = self.dwell_samples.finish()
                res.success, res.message = True, 'Tancap selesai.'
                if session_dir and not self.cancelled.is_set():
                    try:
                        count = save_samples(session_dir, g('plant_id').value, self.scan_frame, rows)
                        res.message = f'Tancap selesai; {count} pembacaan sensor tersimpan.'
                    except (OSError, ValueError) as exc:
                        if not rows and not self._sensor_required():
                            save_no_sensor(session_dir, g('plant_id').value, self.scan_frame)
                            res.message = 'Tancap selesai; tanpa data sensor (sensor opsional, tidak ada pembacaan valid).'
                        else:
                            res.success, res.message = False, f'Pengukuran gagal: {exc}'
            # Selalu keluar lurus ke atas dulu sebelum pulang (jangan menyapu dinding polybag).
            if self.cancelled.is_set():
                res.success, res.message = False, 'Penancapan dihentikan operator; posisi ditahan.'
            else:
                direct = str(g('retreat_direct_home').value).strip().lower() not in ('0', 'false', 'no', 'tidak')
                if direct:
                    self.get_logger().info('Setelah penancapan: langsung ke posisi home (tanpa langkah naik keluar polybag).')
                elif not self._goto(z_above, 'naik keluar polybag'):
                    res.success, res.message = False, 'Sensor gagal naik keluar; misi dihentikan.'
                    return res
            if not self.cancelled.is_set():
                if g('session_dir').value:
                    t_home = time.monotonic()
                    home_ok = self._return_home()
                    if str(g('retreat_direct_home').value).strip().lower() not in ('0', 'false', 'no', 'tidak'):
                        self._record_step('langsung home', None, home_ok, t_home)
                    if not home_ok:
                        res.success, res.message = False, 'Sensor sudah dilepas; pose istirahat arm belum terkonfirmasi.'
                elif self.go_rest.wait_for_service(timeout_sec=2.0):
                    self.go_rest.call_async(Trigger.Request())
        finally:
            self._write_arm_steps(res)
            self.dwell_samples.finish()
            self.soil_odom = None
            self._set_hold(5.0)
            self.busy.release()
        self._status(ok=res.success, pesan=res.message)
        return res


def main(args=None):
    rclpy.init(args=args)
    node = SoilTarget()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
