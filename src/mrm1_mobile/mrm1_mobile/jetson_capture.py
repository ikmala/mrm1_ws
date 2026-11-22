"""Penyimpan capture RGB-D LOKAL di Jetson (docs/mesin_misi_jetson.md).  Gambar disimpan di disk Jetson, TIDAK dialirkan lewat WiFi.

Berlangganan topik ZED lokal (domain 0) dan menyimpan frame set atas perintah JSON, dengan format identik plant_scan (lihat capture_store.py):

  /capture/command  (String JSON)  {"cmd":"capture","id":"x1","mission":"M1","plant_id":"GHB-R2-01","count":3,"interval_s":1.0,
                                    "station":"depan","tilt_deg":55,"note":""}   |   {"cmd":"cancel"}
  /capture/ack      (String JSON)  hasil tiap perintah: ok, error, folder frame, jumlah byte, detik, pose robot
  /capture/state    (String JSON)  1 Hz: kamera hidup?, umur frame, ruang disk, sibuk?, jumlah tersimpan
  Pratinjau JPEG kecil sesekali ke <preview>/latest.jpg (ditulis atomik) untuk ditarik UI bila perlu.

Aturan: hanya frame yang LEBIH BARU dari permintaan yang disimpan; menolak bila ruang disk < min_free_gb; satu perintah pada satu waktu.
"""
import json
import math
import os
import shutil
import threading
import time

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseWithCovarianceStamped
from message_filters import ApproximateTimeSynchronizer, Subscriber
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Int32, String

from mrm1_mobile import capture_store as store

HOME = os.path.expanduser('~')


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def free_gb(path):
    os.makedirs(path, exist_ok=True)
    usage = shutil.disk_usage(path)
    return usage.free / 1e9


def parse_command(text):
    """Validasi perintah JSON.  Kembalikan (dict bersih, None) atau (None, alasan)."""
    try:
        cmd = json.loads(text)
    except ValueError:
        return None, 'JSON tidak valid'
    if not isinstance(cmd, dict):
        return None, 'perintah harus objek JSON'
    kind = cmd.get('cmd')
    if kind == 'cancel':
        return dict(cmd='cancel', id=str(cmd.get('id', ''))), None
    if kind != 'capture':
        return None, 'cmd harus capture atau cancel'
    try:
        mission, plant = store.safe_name(str(cmd.get('mission', ''))), store.safe_name(str(cmd.get('plant_id', '')))
    except ValueError as exc:
        return None, str(exc)
    count, interval = cmd.get('count', 3), cmd.get('interval_s', 1.0)
    if isinstance(count, bool) or not isinstance(count, int) or not 1 <= count <= 20:
        return None, 'count harus bilangan bulat 1..20'
    if isinstance(interval, bool) or not isinstance(interval, (int, float)) or not 0.0 <= interval <= 30.0:
        return None, 'interval_s harus 0..30'
    tilt = cmd.get('tilt_deg')
    if tilt is not None and (isinstance(tilt, bool) or not isinstance(tilt, (int, float)) or not 0 <= tilt <= 180):
        return None, 'tilt_deg harus 0..180'
    sweep_id, view, reference = cmd.get('sweep_id'), cmd.get('view'), cmd.get('reference')
    if sweep_id is not None:
        try:
            sweep_id = store.safe_name(str(sweep_id))
        except ValueError as exc:
            return None, 'sweep_id ' + str(exc)
    if view is not None and (not isinstance(view, str) or not 0 < len(view) <= 32):
        return None, 'view harus teks 1..32 karakter'
    if reference is not None and not isinstance(reference, bool):
        return None, 'reference harus boolean'
    return dict(cmd='capture', id=str(cmd.get('id', '')), mission=mission, plant_id=plant, count=count, interval_s=float(interval),
                station=str(cmd.get('station', ''))[:64], tilt_deg=tilt, note=str(cmd.get('note', ''))[:200], sweep_id=sweep_id, view=view, reference=reference), None


class JetsonCapture(Node):
    def __init__(self):
        super().__init__('jetson_capture')
        d = self.declare_parameter
        self.root = os.path.expanduser(d('root', '~/mrm1_data/captures').value)
        self.preview_path = os.path.expanduser(d('preview_path', '~/mrm1_data/preview/latest.jpg').value)
        self.depth_factor = int(d('depth_factor', store.DEFAULT_DEPTH_FACTOR).value)
        self.min_free_gb = float(d('min_free_gb', 2.0).value)
        self.preview_period = float(d('preview_period_s', 5.0).value)
        self.frame_timeout = float(d('frame_timeout_s', 6.0).value)
        rgb_topic, depth_topic, info_topic = (d('rgb_topic', '/zed/zed_node/rgb/image_rect_color').value, d('depth_topic', '/zed/zed_node/depth/depth_registered').value,
                                              d('info_topic', '/zed/zed_node/rgb/camera_info').value)
        self.bridge = CvBridge()
        self.lock = threading.Lock()
        self.latest = None                    # (rgb_msg, depth_msg, info_msg, tiba_monotonic)
        self.busy = False
        self.cancel = threading.Event()
        self.saved = 0
        self.last_dir = ''
        self.last_preview = 0.0
        self.tilt = None
        self.amcl = None
        sync = ApproximateTimeSynchronizer([Subscriber(self, Image, rgb_topic, qos_profile=qos_profile_sensor_data),
                                            Subscriber(self, Image, depth_topic, qos_profile=qos_profile_sensor_data),
                                            Subscriber(self, CameraInfo, info_topic, qos_profile=qos_profile_sensor_data)], 10, 0.05)
        sync.registerCallback(self._frame)
        self.create_subscription(String, '/capture/command', self._command, 10)
        self.create_subscription(Int32, '/camera/ds3218/angle', lambda m: setattr(self, 'tilt', int(m.data)), 10)
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self._amcl,
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.ack = self.create_publisher(String, '/capture/ack', 10)
        self.state_pub = self.create_publisher(String, '/capture/state', 10)
        self.create_timer(1.0, self._publish_state)
        os.makedirs(self.root, exist_ok=True)
        self.get_logger().info(f'jetson_capture siap -> {self.root} (depth_factor={self.depth_factor}, bebas {free_gb(self.root):.0f} GB)')

    # --- masukan
    def _frame(self, rgb, depth, info):
        now = time.monotonic()
        with self.lock:
            self.latest = (rgb, depth, info, now)
        if self.preview_period > 0 and now - self.last_preview >= self.preview_period:
            self.last_preview = now
            self._write_preview(rgb)

    def _amcl(self, msg):
        c, p = msg.pose.covariance, msg.pose.pose
        self.amcl = dict(x=p.position.x, y=p.position.y, yaw=yaw_of(p.orientation), sd_xy=math.sqrt(max(c[0], c[7], 0.0)),
                         stamp=msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9, got=time.time())

    def _write_preview(self, rgb_msg):
        try:
            image = self.bridge.imgmsg_to_cv2(rgb_msg, 'bgr8')
            width = 320
            small = cv2.resize(image, (width, max(1, int(image.shape[0] * width / image.shape[1]))), interpolation=cv2.INTER_AREA)
            ok, buf = cv2.imencode('.jpg', small, [cv2.IMWRITE_JPEG_QUALITY, 60])
            if ok:
                os.makedirs(os.path.dirname(self.preview_path), exist_ok=True)
                tmp = self.preview_path + '.tmp'
                with open(tmp, 'wb') as handle:
                    handle.write(buf.tobytes())
                os.replace(tmp, self.preview_path)
        except Exception as exc:                                               # noqa: BLE001  pratinjau tidak boleh mengganggu capture
            self.get_logger().warn(f'pratinjau gagal: {exc}')

    # --- perintah
    def _command(self, msg):
        cmd, error = parse_command(msg.data)
        if cmd is None:
            return self._reply(dict(ok=False, error=error))
        if cmd['cmd'] == 'cancel':
            self.cancel.set()
            return self._reply(dict(ok=True, id=cmd['id'], message='pembatalan diminta'))
        with self.lock:
            if self.busy:
                return self._reply(dict(ok=False, id=cmd['id'], error='capture lain sedang berjalan'))
            self.busy = True
        self.cancel.clear()
        threading.Thread(target=self._capture, args=(cmd,), daemon=True).start()

    def _reply(self, body):
        self.ack.publish(String(data=json.dumps(body)))

    def _capture(self, cmd):
        t0, folders, total_bytes, error = time.monotonic(), [], 0, None
        try:
            if free_gb(self.root) < self.min_free_gb:
                raise RuntimeError('ruang disk Jetson kurang dari %.1f GB' % self.min_free_gb)
            store.cleanup_stale_tmp(self.root, cmd['mission'])
            asked = time.monotonic()
            last_seen = asked
            for index in range(cmd['count']):
                deadline = time.monotonic() + self.frame_timeout
                frame = None
                while time.monotonic() < deadline and not self.cancel.is_set():
                    with self.lock:
                        cur = self.latest
                    if cur is not None and cur[3] > last_seen:                 # HANYA frame yang lebih baru dari permintaan dan dari frame sebelumnya
                        frame = cur
                        break
                    time.sleep(0.02)
                if self.cancel.is_set():
                    raise RuntimeError('dibatalkan')
                if frame is None:
                    raise RuntimeError('kamera tidak mengirim frame baru dalam %.0f s (layanan kamera lokal hidup?)' % self.frame_timeout)
                last_seen = frame[3]
                rgb_msg, depth_msg, info_msg = frame[0], frame[1], frame[2]
                rgb = self.bridge.imgmsg_to_cv2(rgb_msg, 'bgr8')
                depth = self.bridge.imgmsg_to_cv2(depth_msg, 'passthrough').astype(np.float32)
                amcl = self.amcl
                # kunci yang dibaca analisis di laptop (semantic_plant_map / plant_density_offline): station, sweep_id, view, tilt_deg, reference
                meta = dict(frame_index=index, station=cmd['station'] or 'depan', tilt_deg=cmd['tilt_deg'], sweep_id=cmd['sweep_id'], view=cmd['view'], reference=cmd['reference'], tilt_last_command=self.tilt, note=cmd['note'], request_id=cmd['id'],
                            robot_pose=None if amcl is None else dict(x=amcl['x'], y=amcl['y'], yaw=amcl['yaw'], sd_xy=amcl['sd_xy'], age_s=round(time.time() - amcl['got'], 1)),
                            saved_at=time.time())
                info_full = store.info_dict(info_msg.width, info_msg.height, info_msg.k, info_msg.distortion_model, info_msg.d)
                folder, valid, size = store.write_frame(self.root, cmd['mission'], cmd['plant_id'], rgb, depth, info_full,
                                                        (depth_msg.header.stamp.sec, depth_msg.header.stamp.nanosec), depth_msg.header.frame_id, meta, self.depth_factor)
                folders.append(folder)
                total_bytes += size
                self.saved += 1
                self.last_dir = folder
                if index + 1 < cmd['count'] and cmd['interval_s'] > 0:
                    end = time.monotonic() + cmd['interval_s']
                    while time.monotonic() < end and not self.cancel.is_set():
                        time.sleep(0.05)
        except Exception as exc:                                               # noqa: BLE001
            error = str(exc)
            self.get_logger().error(f'capture gagal: {error}')
        finally:
            with self.lock:
                self.busy = False
        amcl = self.amcl
        self._reply(dict(ok=error is None, id=cmd['id'], error=error, mission=cmd['mission'], plant_id=cmd['plant_id'], frames=len(folders), folders=folders,
                         bytes=total_bytes, seconds=round(time.monotonic() - t0, 2),
                         pose=None if amcl is None else dict(x=amcl['x'], y=amcl['y'], yaw=amcl['yaw'], sd_xy=amcl['sd_xy'])))

    def _publish_state(self):
        with self.lock:
            latest, busy = self.latest, self.busy
        age = None if latest is None else round(time.monotonic() - latest[3], 2)
        self.state_pub.publish(String(data=json.dumps(dict(camera_ok=age is not None and age < 2.0, frame_age_s=age, busy=busy, saved=self.saved, last_dir=self.last_dir,
                                                           free_gb=round(free_gb(self.root), 1), root=self.root, t=time.time()))))


def main(args=None):
    rclpy.init(args=args)
    node = JetsonCapture()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
