#!/usr/bin/env python3
"""
Misi tancap sensor otomatis per tanaman -- LAPTOP.

Peta 2D = acuan global. Registry tanaman (peta_*_plants.json: pusat polybag x,y di
frame map + view_yaw) memberi alamat tiap tanaman. Untuk tiap ID:
  1. Nav2 -> titik depan polybag: kamera `view_distance` m dari pusat polybag,
     menghadap view_yaw (framing kamera selalu sama -> tidak perlu dipaskan manual).
  2. Tilt kamera ke `tilt_deg` (sudut terkalibrasi), tunggu servo diam.
  3. /arm/scan_soil  (soil_target: titik tanah presisi dari kamera saat itu).
  4. /arm/insert_soil (reposisi maju otomatis oleh arm_ik_node, tancap, keluar, home).
  5. Mundur `backoff_m` supaya Nav2 tidak berputar mepet polybag.
Hasil per tanaman -> CSV.

Prasyarat (dashboard): Nav2 aktif dengan peta yang sama, kontrol arm & teleop basis
aktif, kamera + RGB-D receiver + servo kamera aktif; terminal lain menjalankan
arm_ik_real.launch.py dan soil_target.

  ros2 run mrm1_arm arm_plant_mission --ros-args -p plants:="['GHB-R1-01','GHB-R1-02']"
  ros2 run mrm1_arm arm_plant_mission --ros-args -p plants:="['GHB-R1-01']" -p dry_run:=true
"""
import csv
import json
import math
import os
import shlex
import subprocess

# Default = domain laptop lama (7 + Cyclone loopback). Tetap dikunci SEBELUM rclpy
# dimuat supaya node tidak "tuli" bila terminal lupa export; tetapi nilainya kini
# bisa diganti lewat MRM1_ROS_DOMAIN_ID/MRM1_RMW_IMPLEMENTATION/MRM1_CYCLONEDDS_URI
# (mis. unit systemd Jetson) tanpa mengubah perilaku laptop yang sudah teruji.
os.environ['ROS_DOMAIN_ID'] = os.environ.get('MRM1_ROS_DOMAIN_ID', '7')
os.environ['RMW_IMPLEMENTATION'] = os.environ.get('MRM1_RMW_IMPLEMENTATION', 'rmw_cyclonedds_cpp')
os.environ['CYCLONEDDS_URI'] = os.environ.get(
    'MRM1_CYCLONEDDS_URI', 'file:///home/ais/mrm1_ws/config/cyclonedds_laptop.xml')

import threading
import time
from collections import deque
import urllib.request
from datetime import datetime
from pathlib import Path

import rclpy
from mrm1_arm.clean_run import run_clean
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import CameraInfo
from rclpy.time import Time
from std_srvs.srv import Trigger
from rosidl_runtime_py.convert import message_to_ordereddict
from rcl_interfaces.srv import SetParameters
from rcl_interfaces.msg import Parameter, ParameterValue, ParameterType
from tf2_ros import Buffer, TransformException, TransformListener

WS = Path.home() / 'mrm1_ws'
MAST_X = 0.02            # sumbu tiang (kamera) di depan pusat base_footprint (URDF mast_x)
# Checkpoint laptop lama tetap jadi default; MRM1_MODEL_PATH memberi jalur Jetson
# tanpa mengubah perilaku yang sudah teruji. Parameter ROS 'model' bisa menimpa
# keduanya per-peluncuran (lihat declare_parameter di __init__).
LOW_LIGHT_MEAN = 45.0    # rata-rata kecerahan 0-255; foto lebih gelap dari ini hampir pasti tidak terdeteksi (sore hari: ~29)


def frame_brightness(frame_dir):
    """Rata-rata kecerahan rgb.png (0-255) atau None bila tidak terbaca.  Hanya peringatan; tidak menggagalkan misi."""
    try:
        import cv2
        image = cv2.imread(str(Path(frame_dir) / 'rgb.png'))
        return None if image is None else float(image.mean())
    except Exception:
        return None


def density_command():
    """Perintah analisis semantic.  Bila venv AI ada (ultralytics+torch CUDA, tidak ada di Python sistem), jalankan skrip dengan venv itu."""
    py = os.environ.get('MRM1_AI_PYTHON') or str(Path.home() / 'venvs' / 'mrm1_ai' / 'bin' / 'python')
    if os.path.isfile(py):
        return f'{shlex.quote(py)} "$(ros2 pkg prefix mrm1_semantic_mapping)/lib/mrm1_semantic_mapping/plant_density_offline"'
    return 'ros2 run mrm1_semantic_mapping plant_density_offline'

DEFAULT_MODEL = Path(os.environ.get(
    'MRM1_MODEL_PATH', str(next((c for c in (Path.home() / 'models' / 'melon_4cls' / 'best.pt',) if c.is_file()), Path.home() / 'grasp_ws' / 'runs' / 'melon_4cls' / 'seg_yolov8m2' / 'weights' / 'best.pt'))))


def _post(url, body, timeout=3.0):
    req = urllib.request.Request(url, data=json.dumps(body).encode(), headers={'Content-Type': 'application/json'})
    try:
        with urllib.request.urlopen(req, timeout=timeout) as resp:
            return json.loads(resp.read().decode())
    except Exception as exc:  # HTTP 403 dll. -> laporkan sebagai gagal
        return {'success': False, 'message': str(exc)}


class ArmPlantMission(Node):
    def __init__(self):
        super().__init__('arm_plant_mission')
        p = self.declare_parameter
        p('registry', str(WS / 'maps' / 'peta_Greenhouse_plants.json'))
        p('model', str(DEFAULT_MODEL))
        p('semantic_segmenter', 'yolo')          # 'yolo' (mask YOLO-seg) | 'mobilesam' (kotak YOLO -> MobileSAM, plant-recon-viewpoints)
        p('plants', [''])
        p('semantic_map_path', '')
        p('integrated', False)
        p('session_dir', '')
        p('gateway', 'http://127.0.0.1:9091')
        # Laptop role may still direct servo calls to the remote Jetson; a
        # Jetson-native worker uses the co-located gateway by default.
        p('edge', os.environ.get('MRM1_EDGE_GATEWAY_URL', 'http://127.0.0.1:9091'))
        p('view_distance', 0.70)          # sumbu kamera -> pusat polybag; semua ID misi sensor
        p('tilt_deg', 45)
        p('servo_settle_s', 3.0)
        p('goal_tol_xy', 0.27)            # Nav2 xy_goal_tolerance 0.25 (nav2_params; dilonggarkan karena robot lambat/busur lebar)
        p('rotate_in_place', True)        # misi scan: dekat goal -> Nav2 dibatalkan, worker memutar robot di tempat ke arah akhir
        p('rotate_trigger_m', 0.45)       # jarak ke goal di mana worker mengambil alih pendekatan akhir (hadap goal -> maju lurus -> putar ke arah akhir)
        p('rotate_timeout_s', 45.0)
        p('nav2_recoveries', 3)           # maks. pemulihan otomatis Nav2 (mulai ulang + pose terakhir) per misi bila TF Nav2 basi
        p('overshoot_m', 0.5)             # pengaman: bila jarak ke goal naik > ini dari jarak terdekat (setelah sempat mendekat) -> goal dibatalkan
        p('goal_tol_yaw_deg', 16.0)       # Nav2 yaw_goal_tolerance 0.25 rad
        p('nav_timeout_s', 180.0)
        p('backoff_m', 0.25)
        p('backoff_speed', 0.10)
        p('status_path', '')
        p('dry_run', False)               # true: hanya navigasi + scan, TANPA tancap
        p('plan', '')                     # JSON [{plant, station: depan|seberang}, ...] (teks); kosong = semua depan sesuai 'plants'
        p('plan_file', '')                # atau berkas JSON berisi daftar yang sama (dipakai dashboard)
        p('route_only', False)            # true: uji rute saja (jalan antar polybag, tanpa scan/tancap)
        p('loc_stale_s', 2.0)             # umur maksimum map->odom (AMCL); lebih tua = lokalisasi macet -> goal dibatalkan, misi tidak berputar
        p('loc_stale_grace_s', 3.0)       # toleransi macet sesaat saat navigasi
        p('camera_duty', False)           # true: kamera MATI saat navigasi, HIDUP hanya untuk scan/tancap (hemat CPU Jetson)
        p('gateway_url', 'http://127.0.0.1:9091')
        p('camera_wait_s', 60.0)          # tunggu frame pertama setelah kamera dinyalakan
        p('return_home', True)            # setelah semua tanaman: kembali ke pose awal misi (frame map)
        p('semantic_partial_ok', True)    # true: tanaman yang tak terdeteksi di semantic map tidak menggagalkan misi
        p('sensor_required', False)       # false: sensor opsional (penancapan tanpa data tetap dianggap berhasil)
        p('decision_path', '')            # bila diisi: gagal -> tunggu keputusan operator (retry/skip/abort) lewat berkas ini
        p('csv_path', str(WS / 'hasil' / f'misi_tancap_{datetime.now():%Y%m%d_%H%M}.csv'))
        self.tf_buffer = Buffer()
        self.trail_stop = threading.Event()
        self.nav_fail_streak = 0
        self.last_fail_tf_stale = False
        self.nav2_recoveries = 0
        self.loc_samples = deque(maxlen=240)       # (waktu, umur map->odom di worker) tiap 0,4 detik: bukti saat Nav2 kehilangan posisi
        self.current_pid = ''
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.soil_params = self.create_client(SetParameters, '/soil_target/set_parameters')
        self.scan = self.create_client(Trigger, '/arm/scan_soil')
        self.info_count = 0
        self.create_subscription(CameraInfo, '/semantic_transport/camera_info', self._on_info,
                                 QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=1))
        self.insert = self.create_client(Trigger, '/arm/insert_soil')
        registry = json.loads(Path(self.get_parameter('registry').value).expanduser().read_text())
        self.registry = {pl['id']: pl for pl in registry['plants']}
        self.frame = registry.get('frame_id', 'map')

    # ------------------------------------------------------------ util
    def status(self, phase, plant_id='', message='', **extra):
        path = self.get_parameter('status_path').value
        if path:
            file = Path(path).expanduser()
            file.parent.mkdir(parents=True, exist_ok=True)
            tmp = file.with_suffix('.tmp')
            tmp.write_text(json.dumps(dict(phase=phase, plant_id=plant_id,
                                          message=message, time=time.time(), **extra)))
            tmp.replace(file)
        session = self.get_parameter('session_dir').value
        if session:
            manifest = Path(session)/'mission_info.json'
            if manifest.is_file():
                info = json.loads(manifest.read_text())
                info.update(phase=phase, current_plant=plant_id, message=message,
                            updated_at=datetime.now().astimezone().isoformat())
                tmp = manifest.with_suffix('.tmp')
                tmp.write_text(json.dumps(info, indent=2))
                tmp.replace(manifest)

    # ------------------------------------------------------------ jejak robot
    def _trail_loop(self):
        """Catat jejak pose robot (frame map) selama misi -> <run_dir>/path.json untuk ditampilkan di peta."""
        status_path = self.get_parameter('status_path').value
        if not status_path:
            return
        file = Path(status_path).expanduser().with_name('path.json')
        points, last, flushed = [], None, 0.0
        while not self.trail_stop.is_set():
            try:
                age = self.loc_age()
                self.loc_samples.append((round(time.time(), 1), None if age is None else round(age, 2)))
            except Exception:
                pass
            pose = self.pose()
            if pose and (last is None or math.hypot(pose[0] - last[0], pose[1] - last[1]) > 0.03
                         or abs(math.atan2(math.sin(pose[2] - last[2]), math.cos(pose[2] - last[2]))) > 0.1):
                points.append([round(time.time(), 2), round(pose[0], 3), round(pose[1], 3), round(pose[2], 3),
                               self.current_pid])
                last = pose
            if time.time() - flushed > 3.0 and points:
                self._write_trail(file, points)
                flushed = time.time()
            self.trail_stop.wait(0.4)
        if points:
            self._write_trail(file, points)

    @staticmethod
    def _write_trail(file, points):
        try:
            tmp = file.with_suffix('.tmp')
            tmp.write_text(json.dumps(dict(fields=['t', 'x', 'y', 'yaw', 'plant'], points=points)))
            tmp.replace(file)
        except OSError:
            pass

    def log(self, text, error=False):
        if error:
            self.get_logger().error(text)
        else:
            self.get_logger().info(text)

    def _on_info(self, _msg):
        self.info_count += 1

    def camera_power(self, on):
        """Giliran kamera: mati saat navigasi, hidup saat scan.  Tidak melakukan apa pun bila camera_duty=false."""
        if not bool(self.get_parameter('camera_duty').value):
            return True
        base = str(self.get_parameter('gateway_url').value).rstrip('/')
        before = self.info_count
        reply = _post(f'{base}/api/service/{"start_camera" if on else "stop_camera"}', {}, timeout=20.0)
        message = str(reply.get('message', ''))
        if not reply.get('success') and 'sudah aktif' not in message and 'tidak sedang aktif' not in message:
            self.log(f'Kamera {"dinyalakan" if on else "dimatikan"} gagal: {message}', error=True)
            return not on                                   # gagal mematikan tidak fatal; gagal menyalakan: scan akan gagal sendiri
        if not on:
            self.log('Kamera dimatikan selama navigasi.')
            return True
        self.status('camera', self.current_pid, 'Menyalakan kamera untuk scan')
        deadline = time.time() + float(self.get_parameter('camera_wait_s').value)
        while time.time() < deadline:
            if self.info_count >= before + 2:
                self.log('Kamera hidup; frame mengalir.')
                return True
            time.sleep(0.5)
        self.log('Kamera dinyalakan tetapi frame belum terlihat; scan tetap dicoba.', error=True)
        return False

    def loc_age(self):
        """Umur transformasi map->odom terbaru (detik); None bila tidak ada.  Stempel AMCL bisa di masa depan (negatif = segar)."""
        try:
            t = self.tf_buffer.lookup_transform(self.frame, 'odom', Time(), timeout=Duration(seconds=0.5))
        except TransformException:
            return None
        stamp = t.header.stamp.sec + t.header.stamp.nanosec * 1e-9
        return self.get_clock().now().nanoseconds * 1e-9 - stamp

    def loc_fresh(self, wait_s=0.0):
        """True bila lokalisasi segar; menunggu paling lama wait_s detik agar pulih."""
        limit = float(self.get_parameter('loc_stale_s').value)
        end = time.time() + wait_s
        while True:
            age = self.loc_age()
            if age is not None and age <= limit:
                return True
            if time.time() >= end:
                return False
            time.sleep(0.3)

    def rotate_to(self, yaw_goal, tol_deg, generation=None):
        """Putar robot di tempat (linear 0) ke yaw_goal lewat /api/cmd_vel.  Berhenti bila sampai, timeout, lokalisasi macet, atau robot bergeser."""
        base = str(self.get_parameter('gateway_url').value).rstrip('/')
        if generation is not None:
            _post(self.get_parameter('gateway').value + '/api/nav2/cancel-goal', {'generation': generation})
            time.sleep(0.6)
        start = self.pose()
        if start is None:
            return False, 'Pose robot tidak tersedia untuk putar di tempat.'
        tol = math.radians(tol_deg) * 0.6
        end = time.time() + float(self.get_parameter('rotate_timeout_s').value)
        stable = None
        stale = None
        reason = ''
        try:
            while time.time() < end:
                pose = self.pose()
                if pose is None or not self.loc_fresh():
                    stale = stale or time.time()
                    if time.time() - stale > 3.0:
                        reason = 'lokalisasi macet saat memutar'
                        break
                    _post(f'{base}/api/cmd_vel', {'linear': 0.0, 'angular': 0.0}, timeout=2.0)
                    time.sleep(0.1)
                    continue
                stale = None
                if math.hypot(pose[0] - start[0], pose[1] - start[1]) > 0.40:
                    reason = 'robot bergeser >40 cm saat memutar'
                    break
                err = math.atan2(math.sin(yaw_goal - pose[2]), math.cos(yaw_goal - pose[2]))
                if abs(err) <= tol:
                    stable = stable or time.time()
                    _post(f'{base}/api/cmd_vel', {'linear': 0.0, 'angular': 0.0}, timeout=2.0)
                    if time.time() - stable >= 0.8:
                        return True, f'tiba (putar di tempat, sisa {math.degrees(abs(err)):.0f} deg)'
                else:
                    stable = None
                    w = max(0.40, min(0.80, 1.2 * abs(err))) * (1.0 if err > 0 else -1.0)
                    reply = _post(f'{base}/api/cmd_vel', {'linear': 0.0, 'angular': w}, timeout=2.0)
                    if not reply.get('success'):
                        reason = f'perintah putar ditolak: {reply.get("message")}'
                        break
                time.sleep(0.1)
            else:
                reason = 'putar di tempat melewati batas waktu'
        finally:
            _post(f'{base}/api/cmd_vel', {'linear': 0.0, 'angular': 0.0}, timeout=2.0)
        return False, reason

    def final_approach(self, gx, gy, gyaw, tol_yaw_deg, generation=None):
        """Pendekatan akhir oleh worker: Nav2 dibatalkan; (1) putar menghadap goal, (2) maju lurus pelan, (3) putar ke yaw goal."""
        base = str(self.get_parameter('gateway_url').value).rstrip('/')
        stop = lambda: _post(f'{base}/api/cmd_vel', {'linear': 0.0, 'angular': 0.0}, timeout=2.0)
        if generation is not None:
            _post(self.get_parameter('gateway').value + '/api/nav2/cancel-goal', {'generation': generation})
            time.sleep(0.6)
        tol_xy = float(self.get_parameter('goal_tol_xy').value) * 0.6
        pose = self.pose()
        if pose is None:
            return False, 'Pose robot tidak tersedia untuk pendekatan akhir.'
        start = pose
        dist = math.hypot(gx - pose[0], gy - pose[1])
        if dist > tol_xy:
            bearing = math.atan2(gy - pose[1], gx - pose[0])
            ok, msg = self.rotate_to(bearing, 25.0)
            if not ok:
                return False, 'Menghadap goal: ' + msg
            best = dist
            end = time.time() + 40.0
            stale = None
            try:
                while time.time() < end:
                    pose = self.pose()
                    if pose is None or not self.loc_fresh():
                        stale = stale or time.time()
                        stop()
                        if time.time() - stale > 3.0:
                            return False, 'Maju lurus dibatalkan: lokalisasi macet.'
                        time.sleep(0.1)
                        continue
                    stale = None
                    dist = math.hypot(gx - pose[0], gy - pose[1])
                    best = min(best, dist)
                    if dist <= tol_xy:
                        break
                    if dist - best > 0.15:
                        return False, f'Maju lurus dibatalkan: robot menjauh dari goal (terdekat {best * 100:.0f} cm).'
                    if math.hypot(pose[0] - start[0], pose[1] - start[1]) > 0.9:
                        return False, 'Maju lurus dibatalkan: jarak tempuh melebihi 90 cm.'
                    err = math.atan2(math.sin(math.atan2(gy - pose[1], gx - pose[0]) - pose[2]), math.cos(math.atan2(gy - pose[1], gx - pose[0]) - pose[2]))
                    w = 0.0 if abs(err) < math.radians(8) else max(-0.3, min(0.3, 1.2 * err))
                    _post(f'{base}/api/cmd_vel', {'linear': 0.25, 'angular': w}, timeout=2.0)
                    time.sleep(0.1)
                else:
                    return False, 'Maju lurus melewati batas waktu.'
            finally:
                stop()
        ok, msg = self.rotate_to(gyaw, tol_yaw_deg)
        if not ok:
            return False, 'Putar ke arah akhir: ' + msg
        pose = self.pose()
        left = math.hypot(gx - pose[0], gy - pose[1]) * 100 if pose else float('nan')
        return True, f'tiba (pendekatan akhir oleh worker; selisih {left:.0f} cm; {msg})'

    def pose(self):
        try:
            t = self.tf_buffer.lookup_transform(self.frame, 'base_footprint', Time(),
                                                timeout=Duration(seconds=0.5)).transform
        except TransformException:
            return None
        q = t.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        return t.translation.x, t.translation.y, yaw

    def call(self, client, timeout):
        if not client.wait_for_service(timeout_sec=5.0):
            return False, f'service {client.srv_name} tidak tersedia (node belum jalan?)'
        future = client.call_async(Trigger.Request())
        deadline = time.time() + timeout
        while not future.done() and time.time() < deadline:
            time.sleep(0.1)
        if not future.done():
            return False, f'{client.srv_name} timeout'
        res = future.result()
        return res.success, res.message

    # ------------------------------------------------------------ langkah
    def approach_goal(self, plant, station='depan'):
        if station == 'seberang':
            opposite = plant.get('opposite') or {}
            if not opposite.get('ok'):
                raise ValueError(f"{plant['id']}: stasiun seberang tidak tersedia/layak di registry.")
            return float(opposite['x']), float(opposite['y']), float(opposite['yaw'])
        yaw = plant['view_yaw']
        d = self.get_parameter('view_distance').value + MAST_X      # pusat base -> pusat polybag
        return plant['x'] - d * math.cos(yaw), plant['y'] - d * math.sin(yaw), yaw

    def navigate(self, goal, via=False):
        """Bungkus _navigate: hitung kegagalan beruntun; bila TF Nav2 basi, pulihkan Nav2 otomatis (batas per misi) lalu coba lagi."""
        self.last_fail_tf_stale = False
        ok, message = self._navigate(goal, via)
        while (not ok and self.last_fail_tf_stale
               and getattr(self, 'nav2_recoveries', 0) < int(self.get_parameter('nav2_recoveries').value)):
            self.nav2_recoveries = getattr(self, 'nav2_recoveries', 0) + 1
            self.log(f'TF Nav2 basi: pemulihan otomatis {self.nav2_recoveries}/{int(self.get_parameter("nav2_recoveries").value)}', error=True)
            if not self.recover_nav2():
                break
            self.last_fail_tf_stale = False
            ok, message = self._navigate(goal, via)
        if not ok and self.last_fail_tf_stale:
            self.nav_fail_streak = 2
        self.nav_fail_streak = 0 if ok else getattr(self, 'nav_fail_streak', 0) + 1
        return ok, message

    def nav2_active(self):
        """True bila bt_navigator dan controller_server berstatus lifecycle active."""
        for node in ('/bt_navigator', '/controller_server'):
            try:
                out = run_clean(['ros2', 'lifecycle', 'get', node], timeout=12, capture_output=True, text=True).stdout
            except Exception:
                return False
            if 'active' not in out or 'inactive' in out:
                return False
        return True

    def recover_nav2(self):
        """Mulai ulang Nav2 dengan pose map terakhir (dari AMCL yang masih sehat di worker); True bila Nav2 aktif lagi dan posisinya segar."""
        pose = self.pose()
        if pose is None:
            self.log('Pemulihan Nav2 dibatalkan: pose robot tidak tersedia.', error=True)
            return False
        base = self.get_parameter('gateway').value
        self.status('navigating', self.current_pid, 'Nav2 kehilangan posisi: memulai ulang Nav2')
        reply = _post(base + '/api/initialpose', {'x': pose[0], 'y': pose[1], 'yaw': pose[2]}, timeout=60.0)
        if not reply.get('success'):
            self.log(f'Pemulihan Nav2 gagal: {reply.get("message")}', error=True)
            return False
        end = time.time() + 150.0
        stable = 0
        while time.time() < end:
            time.sleep(3.0)
            if self.nav2_active() and self.loc_fresh():
                stable += 1
            else:
                stable = 0
            if stable >= 3:
                self.log('Nav2 pulih: aktif dan posisi segar.')
                time.sleep(2.0)
                return True
        self.log('Pemulihan Nav2 melewati batas waktu.', error=True)
        return False

    def write_diag(self, reason):
        """Simpan bukti kegagalan navigasi beruntun ke <run_dir>/diag.json (dibandingkan dengan log Nav2 pada jam yang sama)."""
        status_path = self.get_parameter('status_path').value
        if not status_path:
            return
        try:
            file = Path(status_path).expanduser().with_name('diag.json')
            file.write_text(json.dumps(dict(waktu=time.time(), alasan=reason, kegagalan_beruntun=self.nav_fail_streak,
                                            umur_map_odom_worker_sekarang=self.loc_age(), sampel_umur_map_odom_worker=list(self.loc_samples)), indent=1))
        except Exception:
            pass

    def _navigate(self, goal, via=False):
        """via=True: titik jalur antara (toleransi xy lebih longgar, arah akhir diabaikan)."""
        gx, gy, gyaw = goal
        if not self.loc_fresh(wait_s=8.0):
            age = self.loc_age()
            return False, ('Lokalisasi macet: map->odom ' + ('tidak ada' if age is None else f'berumur {age:.0f} detik') +
                           '; goal tidak dikirim. Periksa AMCL/lidar/odometri lalu coba lagi.')
        try:
            with urllib.request.urlopen(self.get_parameter('gateway').value + '/api/nav2/goal-status', timeout=3) as response:
                if json.load(response).get('tf_stale'):
                    self.last_fail_tf_stale = True
                    return False, 'Navigasi: Nav2 kehilangan posisi (TF basi); goal tidak dikirim. Mulai ulang Nav2 dan tetapkan posisi awal.'
        except Exception:
            pass
        res = _post(self.get_parameter('gateway').value + '/api/nav2/goal', {'x': gx, 'y': gy, 'yaw': gyaw},
                    timeout=40.0)
        if not res.get('success'):
            return False, f'Nav2 menolak goal: {res.get("message")}'
        generation = res.get('generation')
        self.navigation_generation = generation
        integrated = bool(self.get_parameter('integrated').value)
        if integrated and generation is None:
            return False, 'Gateway belum mendukung konfirmasi hasil Nav2; restart gateway.'
        tol_xy = max(0.30, self.get_parameter('goal_tol_xy').value) if via else self.get_parameter('goal_tol_xy').value
        tol_yaw = math.pi if via else math.radians(self.get_parameter('goal_tol_yaw_deg').value)
        deadline = time.time() + self.get_parameter('nav_timeout_s').value
        settled_since = None
        inconsistent_since = None
        stale_since = None
        best_dist = None
        while time.time() < deadline:
            if self.loc_fresh():
                stale_since = None
            else:
                stale_since = stale_since or time.time()
                if time.time() - stale_since > float(self.get_parameter('loc_stale_grace_s').value):
                    if generation is not None:
                        _post(self.get_parameter('gateway').value + '/api/nav2/cancel-goal', {'generation': generation})
                    age = self.loc_age()
                    return False, ('Lokalisasi macet di tengah navigasi: map->odom ' + ('hilang' if age is None else f'berumur {age:.0f} detik') +
                                   '; goal dibatalkan agar robot tidak berputar/menabrak.')
            if via:
                # Titik jalur: cukup mendekat (<= tol_xy). Jangan menunggu Nav2 'succeeded' -- Nav2 masih
                # mencoba memutar ke arah akhir dan bisa macet di titik ini.
                near = self.pose()
                if near and math.hypot(near[0] - gx, near[1] - gy) <= tol_xy:
                    if generation is not None:
                        _post(self.get_parameter('gateway').value + '/api/nav2/cancel-goal', {'generation': generation})
                    time.sleep(0.5)
                    return True, f'titik jalur tercapai (selisih {math.hypot(near[0] - gx, near[1] - gy) * 100:.0f} cm)'
            nav_done = not integrated
            if integrated:
                with urllib.request.urlopen(self.get_parameter('gateway').value + '/api/nav2/goal-status', timeout=3) as response:
                    nav = json.load(response)
                if nav.get('tf_stale'):
                    self.last_fail_tf_stale = True
                    return False, 'Navigasi: Nav2 kehilangan posisi (TF basi). Mulai ulang Nav2 dan tetapkan posisi awal.'
                if nav.get('generation') != generation or nav.get('phase') in ('failed', 'cancelled'):
                    return False, 'Navigasi gagal/digantikan sebelum scan.'
                nav_done = nav.get('phase') == 'succeeded'
            pose = self.pose()
            if pose:
                dist_now = math.hypot(pose[0] - gx, pose[1] - gy)
                best_dist = dist_now if best_dist is None else min(best_dist, dist_now)
                limit = float(self.get_parameter('overshoot_m').value)
                if best_dist < 1.0 and dist_now - best_dist > limit:
                    if generation is not None:
                        _post(self.get_parameter('gateway').value + '/api/nav2/cancel-goal', {'generation': generation})
                    return False, (f'Robot menjauh dari goal setelah sempat mendekat (terdekat {best_dist * 100:.0f} cm, sekarang {dist_now * 100:.0f} cm); '
                                   'goal dibatalkan agar robot tidak menabrak. Periksa kecepatan/putaran motor.')
            if (pose and integrated and not via and bool(self.get_parameter('rotate_in_place').value)
                    and math.hypot(pose[0] - gx, pose[1] - gy) <= float(self.get_parameter('rotate_trigger_m').value)
                    ):
                self.log(f'Dekat goal ({math.hypot(pose[0] - gx, pose[1] - gy) * 100:.0f} cm): Nav2 dibatalkan, worker menyelesaikan pendekatan akhir.')
                self.status('navigating', self.current_pid, 'Pendekatan akhir: hadap, maju, putar')
                return self.final_approach(gx, gy, gyaw, math.degrees(tol_yaw), generation)
            if pose and nav_done:
                dxy = math.hypot(pose[0] - gx, pose[1] - gy)
                dyaw = abs(math.atan2(math.sin(pose[2] - gyaw), math.cos(pose[2] - gyaw)))
                if integrated and (dxy > tol_xy or dyaw > tol_yaw):
                    inconsistent_since = inconsistent_since or time.time()
                    if time.time() - inconsistent_since > 2.0:
                        return False, (f'Nav2 mengaku selesai tetapi pose belum sesuai '
                                       f'(selisih {dxy * 100:.0f} cm, {math.degrees(dyaw):.0f} deg). '
                                       'Periksa lokalisasi dan TF map-odom; scan dibatalkan.')
                else:
                    inconsistent_since = None
                if dxy <= tol_xy and dyaw <= tol_yaw:
                    settled_since = settled_since or time.time()
                    if time.time() - settled_since > 2.0:
                        return True, f'tiba (selisih {dxy * 100:.0f} cm, {math.degrees(dyaw):.0f} deg)'
                else:
                    settled_since = None
            time.sleep(0.3)
        if generation is not None:
            _post(self.get_parameter('gateway').value + '/api/nav2/cancel-goal', {'generation': generation})
        return False, 'Nav2 tidak tiba sebelum timeout'

    def set_soil_context(self, plant_id):
        if not self.soil_params.wait_for_service(timeout_sec=3):
            return False, 'Parameter target tanah belum tersedia.'
        context = [('plant_id', plant_id),
                   ('semantic_map_path', self.get_parameter('semantic_map_path').value),
                   ('scan_frame_path', str(getattr(self, 'scan_frame', ''))),
                   ('session_dir', self.get_parameter('session_dir').value),
                   ('target_registry', self.get_parameter('registry').value),
                   ('sensor_required', 'true' if self.get_parameter('sensor_required').value else 'false')]
        params = [Parameter(name=key, value=ParameterValue(type=ParameterType.PARAMETER_STRING, string_value=value))
                  for key, value in context]
        f = self.soil_params.call_async(SetParameters.Request(parameters=params))
        end = time.monotonic()+4
        while not f.done() and time.monotonic()<end:time.sleep(.05)
        if not f.done():return False, 'Pengaturan target semantic timeout.'
        results=f.result().results
        ok=len(results)==len(context) and all(r.successful for r in results)
        return ok, 'Target semantic disetel.' if ok else 'Parameter target ditolak.'

    def set_tilt(self, angle=None):
        angle = int(self.get_parameter('tilt_deg').value if angle is None else angle)
        edge = self.get_parameter('edge').value
        res = _post(edge + '/api/servo/ds3218', {'angle': angle})
        if not res.get('success') and '403' in str(res.get('message', '')):
            # Kanal servo kamera di edge belum ARMED (mis. Jetson/gateway edge baru dinyalakan). Servo hanya memiringkan kamera;
            # misi yang dimulai operator mengaktifkannya sendiri lalu mengulang sekali.
            armed = _post(edge + '/api/edge/arm/servo', {'token': ''})
            self.log(f'Kanal servo edge belum ARMED; diaktifkan otomatis: {armed.get("message", armed)}', error=not armed.get('success', False))
            res = _post(edge + '/api/servo/ds3218', {'angle': angle})
        time.sleep(float(self.get_parameter('servo_settle_s').value))
        return bool(res.get('success', False)), f'tilt {angle} deg: {res.get("message", "")}'

    def capture_plant(self, plant_id, station='depan'):
        """Same RGB-D files and three camera views as plant_scan, at Nav2's pose.

        Keep stamped TF with each image before its history expires during inference.
        The lowest view is reused for soil targeting; no second snapshot is taken.
        """
        root = Path(self.get_parameter('session_dir').value)
        # Stasiun seberang disimpan di folder terpisah supaya percobaan ulang/lewati tidak menyentuh frame stasiun depan.
        plant_dir = root / (plant_id if station == 'depan' else f'{plant_id}__{station}')
        plant_dir.mkdir(parents=True, exist_ok=True)
        sweep = f'{root.name}_{plant_id}' + ('' if station == 'depan' else f'_{station}')
        self.scan_frame = None
        for index, angle in enumerate((45, 85, 115)):
            if not self.loc_fresh(wait_s=5.0):
                return False, 'Scan dibatalkan: lokalisasi macet (map->odom tidak segar). Periksa/ulang Nav2 lalu coba lagi.'
            self.status('plant_scan', plant_id, f'Scan tanaman: sudut {angle} derajat')
            ok, message = self.set_tilt(angle)
            if not ok:
                return False, message
            before = set(plant_dir.iterdir())
            proc = run_clean(['ros2', 'run', 'mrm1_semantic_mapping', 'rgbd_snapshot',
                                   '--ros-args', '-p', 'count:=1', '-p', 'output_dir:='+str(plant_dir)],
                                  timeout=60, check=False)
            frames = sorted(p for p in set(plant_dir.iterdir())-before if p.is_dir())
            if proc.returncode or len(frames) != 1:
                return False, 'Scan RGB-D gagal/tidak menghasilkan satu frame.'
            frame = frames[0]
            bright = frame_brightness(frame)
            if bright is not None and bright < LOW_LIGHT_MEAN:
                self.log(f'PERINGATAN cahaya rendah: kecerahan foto {bright:.0f}/255 (<{LOW_LIGHT_MEAN:.0f}); deteksi mungkin gagal. Tambah lampu atau tunggu cahaya cukup.', error=True)
                self.status('plant_scan', plant_id, f'Cahaya rendah (kecerahan {bright:.0f}/255) -- deteksi bisa gagal')
            info = json.loads((frame/'camera_info.json').read_text())
            stamp = Time(seconds=info['stamp']['sec'], nanoseconds=info['stamp']['nanosec'])
            transforms = dict(image_stamp=info['stamp'])
            for key, dest in [('camera_to_odom', 'odom'), ('camera_to_map', self.frame), ('map_to_camera', 'camera_color_optical_frame')]:
                source = self.frame if key == 'map_to_camera' else 'camera_color_optical_frame'
                try:
                    tf = self.tf_buffer.lookup_transform(dest, source, stamp,
                                                        timeout=Duration(seconds=2.0))
                except TransformException as exc:
                    age = self.loc_age()
                    return False, ('Scan dibatalkan: transformasi kamera ke peta tidak tersedia (lokalisasi macet'
                                   + ('' if age is None else f', map->odom berumur {age:.0f} detik') + f'). {str(exc)[:120]}')
                transforms[key] = message_to_ordereddict(tf)
            (frame/'robot_transforms.json').write_text(json.dumps(transforms, indent=2))
            (frame/'scan.json').write_text(json.dumps(dict(
                mission=root.name, plant_id=plant_id, frame_index=index, aim=None,
                sweep_id=sweep, tilt_deg=angle, aim_tilt_deg=45,
                view=('bawah', 'tengah', 'atas')[index], reference=index == 0,
                session_id=root.name, station=station, captured_at=datetime.now().astimezone().isoformat()), indent=2))
            if index == 0:
                self.scan_frame = frame
        return self.set_tilt(45)

    def generate_session_map(self, ids):
        root = Path(self.get_parameter('session_dir').value)
        if not self.get_parameter('dry_run').value:
            for plant_id in ids:
                sample = root/plant_id/'soil_measurement.json'
                if not sample.is_file():
                    raise ValueError(f'{plant_id}: data sensor sesi ini belum tersimpan.')
                measurement = json.loads(sample.read_text())
                no_sensor_ok = (measurement.get('sensor_available') is False and not self.get_parameter('sensor_required').value
                                and measurement.get('samples') == [])
                if (measurement.get('session_id') != root.name or measurement.get('plant_id') != plant_id
                        or not (measurement.get('samples') or no_sensor_ok) or measurement.get('sampled_while_inserted') is not True):
                    raise ValueError(f'{plant_id}: identitas/pembacaan sensor sesi tidak valid.')
        segmenter = str(self.get_parameter('semantic_segmenter').value)
        segmenter = segmenter if segmenter in ('yolo', 'mobilesam') else 'yolo'
        label = 'MobileSAM' if segmenter == 'mobilesam' else 'YOLOv8-seg'
        self.status('processing', message=f'Semua tanaman selesai; memproses scan dan semantic map ({label})')
        commands = [
            ['bash', '-c', density_command() + ' ' + shlex.join([str(root),
             '--model', str(self.get_parameter('model').value),
             '--segmenter', segmenter, '--imgsz', '640', '--soil-imgsz', '1280'])],
            ['ros2', 'run', 'mrm1_semantic_mapping', 'semantic_plant_map', str(root),
             '--registry', self.get_parameter('registry').value,
             '--analysis', 'analysis_mobilesam' if segmenter == 'mobilesam' else 'analysis_seg']]
        for command in commands:
            run_clean(command, timeout=14400, check=True)
        path = root/'semantic_map'/'semantic_map.json'
        doc = json.loads(path.read_text())
        mapped = {p['id'] for p in doc['plants']}
        if set(ids)-mapped:
            missing = ', '.join(sorted(set(ids)-mapped))
            if not self.get_parameter('semantic_partial_ok').value:
                raise ValueError('Semantic map belum memuat semua tanaman misi: '+missing)
            # Penancapan lengan sudah selesai untuk semua tanaman; tanaman yang tidak terdeteksi oleh
            # YOLO (mis. gelap/polybag tak terlihat) hanya tidak masuk peta semantic -> peringatan.
            self.log(f'Semantic map parsial: tanaman belum masuk peta ({missing}); misi lengan tetap dianggap selesai.', error=True)
        info = json.loads((root/'mission_info.json').read_text())
        doc.update(session_id=root.name, session_started_at=info['started'], semantic_segmenter=segmenter,
                   semantic_model=str(self.get_parameter('model').value),
                   soil_measurements_csv='../soil_measurements.csv',
                   generated_at=datetime.now().astimezone().isoformat())
        for plant in doc['plants']:
            targets = list((root/plant['id']).glob('*/soil_target.json'))
            if len(targets) != 1:
                raise ValueError(f"{plant['id']}: target tanah kunjungan tidak unik/tidak tersimpan.")
            target = json.loads(targets[0].read_text())
            if target.get('session_id') != root.name or target.get('plant_id') != plant['id']:
                raise ValueError('Identitas target tanah tidak sesuai sesi.')
            from mrm1_semantic_mapping.soil_geometry import SOIL_VALIDATION
            plant['soil_target'] = dict(xyz_map=target['soil_surface_map'], points=target['soil_points'],
                                       validation=SOIL_VALIDATION, frame_id='map',
                                       source=target.get('source', 'session_scan+local_depth'), scan_frame=target['frame'])
            plant['arm_target_at_visit'] = target
            sample = root/plant['id']/'soil_measurement.json'
            if sample.exists():
                plant['soil_measurement'] = json.loads(sample.read_text())
        path.write_text(json.dumps(doc, indent=2))
        info.update(phase='done', completed_at=doc['generated_at'],
                    semantic_map='semantic_map/semantic_map.json', soil_csv='soil_measurements.csv')
        (root/'mission_info.json').write_text(json.dumps(info, indent=2))

    def backoff(self):
        """Mundur lurus pelan (keepalive cmd_vel, watchdog teleop Jetson 0.5 s)."""
        speed = float(self.get_parameter('backoff_speed').value)
        duration = float(self.get_parameter('backoff_m').value) / speed
        url = self.get_parameter('gateway').value + '/api/cmd_vel'
        end = time.time() + duration
        while time.time() < end:
            if not _post(url, {'linear': -speed, 'angular': 0.0}, timeout=0.5).get('success'):
                break
            time.sleep(0.1)
        _post(url, {'linear': 0.0, 'angular': 0.0})

    # ------------------------------------------------------------ misi
    def check_semantic_sources(self, ids):
        """Semantic map lama sebagai prior titik tanah: tiap ID wajib punya target tervalidasi dan alamat registry
        yang sama dengan saat peta dibuat. Gagal di sini = robot belum bergerak sama sekali."""
        path = self.get_parameter('semantic_map_path').value
        if not path:
            return
        from mrm1_semantic_mapping.soil_map_target import load_target
        problems = []
        for pid in ids:
            try:
                _, doc = load_target(path, pid)
                old = next(row for row in doc['plants'] if row['id'] == pid)
                address = self.registry[pid]
                if abs(old['x'] - address['x']) > .01 or abs(old['y'] - address['y']) > .01:
                    problems.append(f'{pid}: alamat tanaman berubah sejak semantic map dibuat')
            except (ValueError, KeyError, StopIteration) as exc:
                problems.append(f'{pid}: {exc}')
        if problems:
            raise ValueError('Semantic map lama tidak memenuhi syarat: ' + '; '.join(problems))

    def ask_operator(self, pid, message, retryable):
        """Tunggu keputusan operator (berkas JSON {"action": retry|skip|abort}). Bila tidak aman diulang
        (mis. sensor mungkin masih tertancap), hanya 'abort' yang diterima."""
        path = Path(self.get_parameter('decision_path').value).expanduser()
        path.unlink(missing_ok=True)
        self.status('needs_operator', pid, message, retryable=retryable)
        self.log(f'{pid}: menunggu keputusan operator ({"ulangi/lewati/hentikan" if retryable else "hanya hentikan"})', error=True)
        end = time.time() + 6 * 3600
        while time.time() < end:
            if not rclpy.ok():                       # SIGTERM/shutdown (mis. gateway restart): jangan menggantung sampai SIGKILL
                return 'abort'
            if path.is_file():
                try:
                    action = json.loads(path.read_text()).get('action')
                except (OSError, ValueError):
                    action = None
                path.unlink(missing_ok=True)
                if action == 'abort' or (retryable and action in ('retry', 'skip')):
                    return action
            time.sleep(0.5)
        return 'abort'

    def set_aside(self, pid, reason, attempt, station='depan'):
        """Pindahkan frame percobaan yang gagal ke luar sesi, supaya tidak ikut diproses menjadi semantic map."""
        session = self.get_parameter('session_dir').value
        if not session:
            return
        folder = pid if station == 'depan' else f'{pid}__{station}'
        source = Path(session) / folder
        if source.is_dir():
            target = WS / 'hasil' / 'soil_missions' / Path(session).name / 'dilewati' / f'{folder}_{reason}{attempt}_{datetime.now():%H%M%S}'
            target.parent.mkdir(parents=True, exist_ok=True)
            source.rename(target)

    def visit(self, pid, dry, integrated, prev='', station='depan'):
        """Satu kunjungan: Nav2 -> tilt -> (scan 3 sudut) -> target tanah -> tancap -> mundur.
        Mengembalikan (ok, goal, msg_nav, msg_scan, msg_ins, retryable, reason)."""
        plant = self.registry[pid]
        self.current_pid = pid
        goal = self.approach_goal(plant, station)
        self.log(f'=== {pid} [{station}]: ke {station} polybag ({goal[0]:.2f}, {goal[1]:.2f}, {math.degrees(goal[2]):.0f} deg)')
        self.camera_power(False)
        self.status('navigating', pid, 'Menuju depan polybag', dry_run=dry)
        # Jalur buatan operator: titik antara yang dilewati berurutan sebelum tujuan akhir.
        ok_nav, msg_nav = True, ''
        # Jalur khusus untuk asal tertentu (via_from[prev]) menggantikan jalur bawaan (via).
        routes = plant.get('via_from') or {}
        chosen = (routes.get(prev) if prev and routes.get(prev) else plant.get('via')) if station == 'depan' else None   # jalur wp hanya untuk stasiun depan
        via = [v for v in (chosen or []) if isinstance(v, (list, tuple)) and len(v) >= 2]
        if via:
            self.log(f'{pid}: jalur {"dari " + prev if prev and routes.get(prev) else "bawaan"} ({len(via)} wp)')
        for index, point in enumerate(via):
            nxt = via[index + 1] if index + 1 < len(via) else goal
            heading = math.atan2(nxt[1] - point[1], nxt[0] - point[0])
            self.log(f'{pid}: titik jalur {index + 1}/{len(via)} ({point[0]:.2f}, {point[1]:.2f})')
            self.status('navigating', pid, f'Titik jalur {index + 1}/{len(via)}', dry_run=dry)
            ok_nav, msg_nav = self.navigate((float(point[0]), float(point[1]), heading), via=True)
            if not ok_nav:
                msg_nav = f'titik jalur {index + 1}: {msg_nav}'
                break
        if ok_nav:
            ok_nav, msg_nav = self.navigate(goal)
        self.log(f'{pid} Nav2: {msg_nav}', error=not ok_nav)
        msg_scan = msg_ins = '-'
        ok_scan = ok_ins = False
        route_only = bool(self.get_parameter('route_only').value)
        if ok_nav and route_only:
            self.status('navigating', pid, 'Tiba di polybag (uji rute)', dry_run=True)
            time.sleep(2.0)                              # jeda singkat agar kedatangan terlihat
        if ok_nav and not route_only:
            self.camera_power(True)
        if ok_nav and station == 'seberang' and not route_only:
            # Stasiun seberang: hanya memindai (tiga tilt); tanpa target tanah dan penancapan.
            self.status('camera', pid, 'Mengatur tilt kamera (stasiun seberang)')
            ok_tilt, msg_tilt = self.set_tilt()
            if ok_tilt and integrated:
                ok_tilt, msg_tilt = self.capture_plant(pid, station)
            self.log(f'{pid} seberang: {msg_tilt}', error=not ok_tilt)
            ok_scan, msg_scan, ok_ins, msg_ins = ok_tilt, msg_tilt, True, 'tanpa penancapan (stasiun seberang)'
        if ok_nav and not route_only and station == 'depan':
            self.status('camera', pid, 'Mengatur tilt kamera')
            ok_tilt, msg_tilt = self.set_tilt()
            self.log(f'{pid} {msg_tilt}', error=not ok_tilt)
            if integrated and ok_tilt:
                ok_tilt, msg_tilt = self.capture_plant(pid)
            self.status('scanning', pid, 'Menentukan target tanah dari semantic map sebelumnya' if self.get_parameter('semantic_map_path').value else 'Mencari tanah dalam polybag')
            context_ok, context_message = self.set_soil_context(pid)
            ok_scan, msg_scan = (self.call(self.scan, timeout=360.0) if ok_tilt and context_ok
                                 else (False, context_message if not context_ok else 'Scan dilewati: tilt kamera gagal'))
            self.log(f'{pid} scan: {msg_scan}', error=not ok_scan)
            if ok_scan and not dry:
                self.status('inserting', pid, 'Reposisi basis dan penancapan sensor')
                ok_ins, msg_ins = self.call(self.insert, timeout=600.0)
                self.log(f'{pid} tancap: {msg_ins}', error=not ok_ins)
                if ok_ins:
                    self.status('backoff', pid, 'Sensor sudah keluar; basis mundur')
                    self.backoff()
        ok = ok_nav if route_only else (ok_nav and ok_scan and (dry or ok_ins))
        # Operator boleh memilih scan ulang / lewati juga setelah penancapan gagal, tetapi harus memeriksa
        # dulu bahwa sensor tidak masih tertancap (peringatan ditambahkan pada pesan).
        retryable = True
        reason = '' if ok else (f'Navigasi: {msg_nav}' if not ok_nav else f'Scan/target tanah: {msg_scan}' if not ok_scan else f'Penancapan: {msg_ins}')
        if not ok and ok_scan and not dry and not ok_ins:
            reason += ' | PERIKSA dulu: pastikan sensor tidak masih tertancap/lengan aman sebelum scan ulang atau lewati.'
        return ok, goal, msg_nav, msg_scan, msg_ins, retryable, reason

    def run(self):
        ids = [i for i in self.get_parameter('plants').value if i]
        plan_file = str(self.get_parameter('plan_file').value or '').strip()
        plan_text = Path(plan_file).expanduser().read_text() if plan_file else str(self.get_parameter('plan').value or '').strip()
        stops = json.loads(plan_text) if plan_text else [dict(plant=i, station='depan') for i in ids]
        ids = list(dict.fromkeys(stop['plant'] for stop in stops if stop.get('station', 'depan') == 'depan')) or ids
        unknown = [i for i in ids if i not in self.registry]
        if not ids or unknown:
            self.log(f'Daftar tanaman kosong / tidak dikenal: {unknown or ids}. '
                     f'Tersedia: {", ".join(sorted(self.registry))}', error=True)
            return
        time.sleep(2.0)                                   # TF terisi
        start_pose = self.pose()                          # titik awal misi (frame map) untuk kembali di akhir
        path = Path(self.get_parameter('csv_path').value).expanduser()
        path.parent.mkdir(parents=True, exist_ok=True)
        dry = bool(self.get_parameter('dry_run').value)
        integrated = bool(self.get_parameter('integrated').value)
        if integrated and not self.get_parameter('session_dir').value:
            raise ValueError('Misi terpadu membutuhkan sesi baru (session_dir).')
        self.check_semantic_sources(ids)
        interactive = bool(self.get_parameter('decision_path').value)
        done_ids, skipped = [], []
        with path.open('w', newline='') as handle:
            writer = csv.writer(handle)
            writer.writerow(['waktu', 'plant_id', 'stasiun', 'goal_x', 'goal_y', 'goal_yaw_deg', 'nav', 'scan', 'insert', 'hasil'])
            prev = ''
            for stop_no, stop in enumerate(stops, 1):
                pid, station = stop['plant'], stop.get('station', 'depan')
                label = pid if station == 'depan' else f'{pid} (seberang)'
                attempt = 0
                while True:
                    attempt += 1
                    ok, goal, msg_nav, msg_scan, msg_ins, retryable, reason = self.visit(pid, dry, integrated, prev, station)
                    writer.writerow([f'{datetime.now():%H:%M:%S}', pid, station, f'{goal[0]:.3f}', f'{goal[1]:.3f}',
                                     f'{math.degrees(goal[2]):.1f}', msg_nav, msg_scan, msg_ins, 'ok' if ok else 'gagal'])
                    handle.flush()
                    if ok:
                        if station == 'depan':
                            done_ids.append(pid)
                        break
                    if not interactive:
                        self.status('failed', pid, reason)
                        return
                    if self.nav_fail_streak >= 2 and 'Navigasi' in reason:
                        self.write_diag(reason)
                        self.status('failed', pid, 'Navigasi gagal 2 kali beruntun: Nav2 kemungkinan kehilangan posisi. Hentikan lalu jalankan ulang Nav2 dan tetapkan posisi awal, kemudian mulai lagi.')
                        self.log(f'{label}: navigasi gagal {self.nav_fail_streak}x beruntun; misi dihentikan (lihat diag.json).', error=True)
                        return
                    action = self.ask_operator(label, reason, retryable)
                    if action == 'abort':
                        self.status('failed', pid, reason + ' (misi dihentikan operator)')
                        return
                    self.set_aside(pid, 'ulang' if action == 'retry' else 'lewati', attempt, station)
                    if action == 'skip':
                        skipped.append(label)
                        self.log(f'{label} dilewati operator')
                        break
                prev = pid
                self.status('plant_done', pid, 'Stasiun selesai' if station == 'seberang' else 'Tanaman selesai', completed=stop_no, total=len(stops), skipped=skipped)
        if bool(self.get_parameter('return_home').value) and start_pose is not None:
            self.status('returning', message='Kembali ke titik awal', completed=len(done_ids) + len(skipped), total=len(ids), skipped=skipped)
            self.camera_power(False)
            ok_home, msg_home = self.navigate(start_pose)
            self.log(f'Kembali ke titik awal ({start_pose[0]:.2f}, {start_pose[1]:.2f}): {msg_home}', error=not ok_home)
        elif bool(self.get_parameter('return_home').value):
            self.log('Pose awal tidak tersedia; robot tidak kembali ke titik awal.', error=True)
        if not done_ids:
            self.status('failed', message='Tidak ada tanaman yang selesai.', completed=0, total=len(ids), skipped=skipped)
            return
        if integrated:
            self.generate_session_map(done_ids)
        self.status('done', message='Misi selesai' + (f'; dilewati: {", ".join(skipped)}' if skipped else ''),
                    completed=len(done_ids), total=len(ids), skipped=skipped)
        self.log(f'Misi selesai; hasil: {path}')

def main(args=None):
    rclpy.init(args=args)
    node = ArmPlantMission()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    spin = threading.Thread(target=executor.spin, daemon=True)
    spin.start()
    trail = threading.Thread(target=node._trail_loop, daemon=True)
    trail.start()
    try:
        node.run()
    except Exception as exc:
        node.status('failed', message=str(exc))
        node.log(f'Misi gagal: {exc}', error=True)
        if getattr(node, 'navigation_generation', None) is not None:
            _post(node.get_parameter('gateway').value + '/api/nav2/cancel-goal', {'generation': node.navigation_generation})
        _post(node.get_parameter('gateway').value + '/api/cmd_vel', {'linear': 0.0, 'angular': 0.0})
    except KeyboardInterrupt:
        node.status('cancelled', message='Misi dihentikan operator')
        if getattr(node, 'navigation_generation', None) is not None:
            _post(node.get_parameter('gateway').value + '/api/nav2/cancel-goal', {'generation': node.navigation_generation})
        _post(node.get_parameter('gateway').value + '/api/cmd_vel', {'linear': 0.0, 'angular': 0.0})
    finally:
        node.trail_stop.set()
        trail.join(timeout=3.0)
        node.scan_frame = ''
        node.set_parameters([rclpy.parameter.Parameter('session_dir', value=''),
                             rclpy.parameter.Parameter('semantic_map_path', value='')])
        try:
            node.set_soil_context('')
        except Exception:
            pass
        executor.shutdown()
        spin.join(timeout=2.0)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
