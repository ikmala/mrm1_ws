#!/usr/bin/env python3
"""ZED 2i RGB-D via V4L2 mentah + rektifikasi stereo manual -- pengganti
zed2i_rgbd_publisher (ZED SDK) selama bug nvargus-daemon di Jetson ini (L4T
R36.5.2) belum diperbaiki NVIDIA (lihat camera.launch.py untuk detail
strace). ZED SDK (pyzed) tetap mencoba Argus secara internal walau device
sudah dipilih via serial number, jadi SEGV-nya tidak bisa dihindari dari
kode kita -- satu-satunya jalan aman adalah melewati SDK itu sendiri.

ZED 2i tetap device UVC standar: /dev/video0 mengeluarkan satu frame YUYV
berisi mata kiri+kanan bersisian (side-by-side), ukuran 2x lebar-per-mata di
mrm1_algorithms.zed_stereo_calib.RESOLUTION_DIMENSIONS (dikonfirmasi lewat
v4l2-ctl --list-formats-ext). Modul itu juga mem-parse file kalibrasi pabrik
ZED SDK (/usr/local/zed/settings/SN<serial>.conf) supaya rektifikasi stereo
bisa dihitung sendiri dengan OpenCV (cv2.stereoRectify + initUndistortRectifyMap),
tanpa SDK sama sekali.

PERINGATAN AKURASI (lihat juga docstring mrm1_algorithms.zed_stereo_calib):
konvensi rotasi antar-lensa yang dipakai di sini (Rz * Ry * Rx) diambil dari
proyek open-source zed-open-capture, BUKAN didokumentasikan resmi oleh
Stereolabs. Node ini TIDAK BOLEH dipakai mengarahkan gerakan lengan nyata
sebelum diverifikasi langsung di kamera sungguhan (baris epipolar lurus
setelah rektifikasi, jarak depth sesuai jarak terukur pada beberapa titik
uji) -- lihat rencana gerbang 3.

Topic, parameter nama, dan protokol Zenoh SAMA dengan zed2i_rgbd_publisher
(RgbdZenohSender di-reuse langsung dari situ) supaya camera_target.py,
rgbd_zenoh_receiver.py, dan dashboard tidak perlu tahu bedanya.

  ros2 run mrm1_perception zed_v4l2_stereo_publisher

CATATAN ABI cv2/numpy (Jetson ini): python3-opencv dari apt (4.5.4) dikompilasi
untuk NumPy 1.x, tapi pyzed (dipakai backend 'sdk' di zed2i_rgbd_publisher,
lihat exec_depend-nya) butuh NumPy>=2.0 dan terpasang di user site-packages
(~/.local/.../site-packages/numpy 2.2.6), yang menang di sys.path dan
mematahkan `import cv2` sistem (`AttributeError: _ARRAY_API not found`).
Node ini sama sekali tidak memakai pyzed, jadi singkirkan user site-packages
dari sys.path SEBELUM import cv2/numpy supaya keduanya ambil versi sistem
yang kompatibel (numpy 1.21.5 apt) -- diverifikasi read-only di Jetson lewat
`PYTHONNOUSERSITE=1 python3 -c 'import numpy, cv2'`. Ini tidak menyentuh
instalasi numpy 2.x milik pyzed sama sekali, jadi backend 'sdk' tetap bisa
dipakai (di proses lain) bila bug Argus suatu saat diperbaiki NVIDIA.
"""
import array as _array_module
import glob
import site
import sys

_USER_SITE = site.getusersitepackages()
sys.path = [p for p in sys.path if p != _USER_SITE]

import cv2  # noqa: E402  (harus sesudah pembersihan sys.path di atas)
import numpy as np  # noqa: E402
# The OpenCV/NumPy ABI workaround above removes ~/.local from sys.path.
# Import Zenoh while briefly adding that site directory back; keep the loaded
# module cached, then restore the clean path so user NumPy cannot shadow apt NumPy.
sys.path.append(_USER_SITE)
try:
    import zenoh  # noqa: F401, E402
finally:
    sys.path.remove(_USER_SITE)
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image

from mrm1_algorithms.zed_stereo_calib import RESOLUTION_DIMENSIONS, parse_zed_conf, resolution_key_for_eye_size
from mrm1_perception.zed2i_rgbd_publisher import RgbdZenohSender

# Depth di luar jangkauan ini jelas noise/kosong (mis. tembok kosong tanpa
# tekstur bikin disparity salah-match) -- diset NaN, bukan angka salah yang
# diam-diam diteruskan ke TF/arm_ik_node. camera_target.py sendiri sudah
# memfilter per-ROI 0.2--3.0 m, jadi ini hanya sanitasi tambahan di sumber.
DEPTH_MIN_M, DEPTH_MAX_M = 0.2, 10.0


def _find_calib_file():
    matches = sorted(glob.glob('/usr/local/zed/settings/SN*.conf'))
    return matches[0] if matches else ''


class ZedV4l2StereoPublisher(Node):
    def __init__(self):
        super().__init__('zed_v4l2_stereo_publisher')
        self.declare_parameter('device', '/dev/video0')
        # Kunci mrm1_algorithms.zed_stereo_calib.RESOLUTION_DIMENSIONS, BUKAN
        # nama sl.RESOLUTION punya ZED SDK (HD2K dst) -- node ini tidak lagi
        # memakai SDK. HD dipilih default: StereoSGBM di CPU Jetson pada 2K
        # (2208x1242/mata) terlalu berat untuk 15 Hz.
        self.declare_parameter('resolution', 'HD')
        self.declare_parameter('camera_fps', 15)
        # '' = autodiscover satu-satunya SN*.conf di folder settings ZED SDK
        # (file ini tertulis oleh ZED SDK saat kamera pertama kali terdeteksi,
        # tapi SDK sendiri tidak dipakai lagi untuk capture).
        self.declare_parameter('calib_path', '')
        self.declare_parameter('frame_id', 'camera_color_optical_frame')
        self.declare_parameter('rgb_topic', '/zed/zed_node/rgb/image_rect_color')
        self.declare_parameter('legacy_rgb_topic', '/zed/zed_node/rgb/color/rect/image')
        self.declare_parameter('depth_topic', '/zed/zed_node/depth/depth_registered')
        self.declare_parameter('camera_info_topic', '/zed/zed_node/rgb/camera_info')
        self.declare_parameter('laptop_downsample', 4)
        self.declare_parameter('rgb_laptop_topic', '/zed/zed_node/rgb/image_rect_color_laptop')
        self.declare_parameter('depth_laptop_topic', '/zed/zed_node/depth/depth_registered_laptop')
        self.declare_parameter('camera_info_laptop_topic', '/zed/zed_node/rgb/camera_info_laptop')
        self.declare_parameter('publish_laptop_dds', False)
        self.declare_parameter('stream_enabled', True)
        self.declare_parameter(
            'zenoh_connect', ['tcp/192.168.198.190:7447', 'tcp/100.65.166.116:7447'])
        self.declare_parameter('zenoh_key', 'mrm1/camera/rgbd')
        self.declare_parameter('stream_fps', 2.0)
        self.declare_parameter('stream_downsample', 1)
        self.declare_parameter('stream_depth_downsample', 4)
        self.declare_parameter('stream_jpeg_quality', 90)
        # Parameter StereoSGBM (lihat dok OpenCV cv2.StereoSGBM_create) --
        # dibuat parameter run-time, bukan konstanta kode, karena nilai yang
        # pas untuk ZED 2i ini masih harus disetel langsung di kamera nyata
        # (lihat peringatan akurasi di atas) sebelum dipakai mengarahkan lengan.
        self.declare_parameter('num_disparities', 128)
        self.declare_parameter('block_size', 7)
        self.declare_parameter('min_disparity', 0)
        self.declare_parameter('uniqueness_ratio', 10)
        self.declare_parameter('speckle_window_size', 100)
        self.declare_parameter('speckle_range', 2)

        self.frame_id = self.get_parameter('frame_id').value
        self.rgb_pub = self.create_publisher(
            Image, self.get_parameter('rgb_topic').value, qos_profile_sensor_data)
        self.legacy_rgb_pub = self.create_publisher(
            Image, self.get_parameter('legacy_rgb_topic').value, qos_profile_sensor_data)
        self.depth_pub = self.create_publisher(
            Image, self.get_parameter('depth_topic').value, qos_profile_sensor_data)
        self.info_pub = self.create_publisher(
            CameraInfo, self.get_parameter('camera_info_topic').value, qos_profile_sensor_data)
        self.rgb_laptop_pub = self.create_publisher(
            Image, self.get_parameter('rgb_laptop_topic').value, qos_profile_sensor_data)
        self.depth_laptop_pub = self.create_publisher(
            Image, self.get_parameter('depth_laptop_topic').value, qos_profile_sensor_data)
        self.info_laptop_pub = self.create_publisher(
            CameraInfo, self.get_parameter('camera_info_laptop_topic').value, qos_profile_sensor_data)

        calib_path = self.get_parameter('calib_path').value or _find_calib_file()
        if not calib_path:
            raise RuntimeError(
                'Tidak ada file kalibrasi ZED (/usr/local/zed/settings/SN*.conf) ditemukan; '
                'set parameter calib_path secara eksplisit.')
        with open(calib_path, encoding='utf-8') as handle:
            self.calib = parse_zed_conf(handle.read())
        self.get_logger().info(f'Kalibrasi ZED dibaca dari {calib_path}.')

        requested_key = self.get_parameter('resolution').value
        if requested_key not in RESOLUTION_DIMENSIONS:
            raise RuntimeError(
                f"resolution '{requested_key}' tidak dikenal "
                f'(pilihan: {sorted(RESOLUTION_DIMENSIONS)}).')
        eye_w, eye_h = RESOLUTION_DIMENSIONS[requested_key]

        device = self.get_parameter('device').value
        self.capture = cv2.VideoCapture(device, cv2.CAP_V4L2)
        if not self.capture.isOpened():
            raise RuntimeError(f'Tidak bisa membuka {device} (ZED 2i via V4L2).')
        self.capture.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'YUYV'))
        self.capture.set(cv2.CAP_PROP_FRAME_WIDTH, eye_w * 2)
        self.capture.set(cv2.CAP_PROP_FRAME_HEIGHT, eye_h)
        self.capture.set(cv2.CAP_PROP_FPS, int(self.get_parameter('camera_fps').value))

        ok, frame = self.capture.read()
        if not ok or frame is None:
            raise RuntimeError(f'{device} terbuka tapi gagal membaca frame pertama.')
        full_h, full_w = frame.shape[:2]
        if full_w % 2:
            raise RuntimeError(
                f'Frame {device} lebar {full_w}px ganjil -- bukan side-by-side kiri+kanan ZED 2i.')
        actual_eye_w, actual_eye_h = full_w // 2, full_h
        resolution_key = resolution_key_for_eye_size(actual_eye_w, actual_eye_h)
        if resolution_key is None:
            # Fail closed: tanpa kecocokan resolusi/mata yang persis, intrinsik
            # kalibrasi (fx/fy/cx/cy per resolusi) akan salah skala secara
            # senyap dan depth yang dihasilkan bisa salah tanpa terdeteksi.
            raise RuntimeError(
                f'Ukuran frame {device} per mata ({actual_eye_w}x{actual_eye_h}) tidak '
                f'cocok resolusi kalibrasi yang dikenal ({sorted(RESOLUTION_DIMENSIONS)}); '
                f'{device} mungkin tidak menerima resolution={requested_key} yang diminta.')
        if resolution_key != requested_key:
            self.get_logger().warn(
                f"{device} memberi resolusi '{resolution_key}' ({actual_eye_w}x{actual_eye_h}/mata), "
                f"bukan '{requested_key}' yang diminta; dipakai apa adanya.")
        self.eye_w, self.eye_h, self.resolution_key = actual_eye_w, actual_eye_h, resolution_key

        self._build_rectify_maps()
        self.matcher = cv2.StereoSGBM_create(
            minDisparity=int(self.get_parameter('min_disparity').value),
            numDisparities=int(self.get_parameter('num_disparities').value),
            blockSize=int(self.get_parameter('block_size').value),
            uniquenessRatio=int(self.get_parameter('uniqueness_ratio').value),
            speckleWindowSize=int(self.get_parameter('speckle_window_size').value),
            speckleRange=int(self.get_parameter('speckle_range').value),
            P1=8 * 3 * int(self.get_parameter('block_size').value) ** 2,
            P2=32 * 3 * int(self.get_parameter('block_size').value) ** 2,
            mode=cv2.STEREO_SGBM_MODE_SGBM_3WAY,
        )

        self.camera_info = self._camera_info()
        self.laptop_camera_info = self._scaled_camera_info(
            int(self.get_parameter('laptop_downsample').value))
        self.stream_sender = None
        self._last_stream_ns = 0
        if self.get_parameter('stream_enabled').value:
            self.stream_sender = RgbdZenohSender(
                self.get_parameter('zenoh_connect').value,
                self.get_parameter('zenoh_key').value,
                self.get_parameter('stream_jpeg_quality').value)
        self.create_timer(1.0 / int(self.get_parameter('camera_fps').value), self._tick)
        self.get_logger().info(
            f'ZED V4L2 stereo manual aktif ({device}, {self.resolution_key} '
            f'{self.eye_w}x{self.eye_h}/mata); SDK/Argus tidak dipakai.')

    def _build_rectify_maps(self):
        key = self.resolution_key
        left, right = self.calib.left.get(key), self.calib.right.get(key)
        if left is None or right is None:
            raise RuntimeError(
                f"File kalibrasi ZED tidak punya intrinsik untuk resolusi '{key}'.")
        k_left = np.array(left.camera_matrix())
        k_right = np.array(right.camera_matrix())
        d_left = np.array(left.distortion())
        d_right = np.array(right.distortion())
        r = np.array(self.calib.rotation_matrix(key))
        t = np.array(self.calib.translation_m(key))
        size = (self.eye_w, self.eye_h)
        r1, r2, p1, p2, q, _, _ = cv2.stereoRectify(
            k_left, d_left, k_right, d_right, size, r, t,
            flags=cv2.CALIB_ZERO_DISPARITY, alpha=0)
        self.map_left = cv2.initUndistortRectifyMap(k_left, d_left, r1, p1, size, cv2.CV_32FC1)
        self.map_right = cv2.initUndistortRectifyMap(k_right, d_right, r2, p2, size, cv2.CV_32FC1)
        self.rect_fx, self.rect_fy = float(p1[0, 0]), float(p1[1, 1])
        self.rect_cx, self.rect_cy = float(p1[0, 2]), float(p1[1, 2])
        self.q_matrix = q

    def _camera_info(self):
        info = CameraInfo()
        info.width, info.height = self.eye_w, self.eye_h
        info.distortion_model = 'plumb_bob'
        # Gambar yang diterbitkan sudah direktifikasi (image_rect_color) --
        # tidak ada distorsi sisa untuk dilaporkan, beda dengan sensor mentah.
        info.d = []
        info.k = [self.rect_fx, 0.0, self.rect_cx, 0.0, self.rect_fy, self.rect_cy, 0.0, 0.0, 1.0]
        info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        info.p = [self.rect_fx, 0.0, self.rect_cx, 0.0,
                  0.0, self.rect_fy, self.rect_cy, 0.0,
                  0.0, 0.0, 1.0, 0.0]
        return info

    def _scaled_camera_info(self, factor):
        base = self.camera_info
        info = CameraInfo()
        info.width, info.height = base.width // factor, base.height // factor
        info.distortion_model, info.d, info.r = base.distortion_model, base.d, base.r
        info.k = [base.k[0] / factor, 0.0, base.k[2] / factor,
                  0.0, base.k[4] / factor, base.k[5] / factor,
                  0.0, 0.0, 1.0]
        info.p = [base.p[0] / factor, 0.0, base.p[2] / factor, 0.0,
                  0.0, base.p[5] / factor, base.p[6] / factor, 0.0,
                  0.0, 0.0, 1.0, 0.0]
        return info

    @staticmethod
    def _image_msg(array, encoding, stamp, frame_id):
        array = np.ascontiguousarray(array)
        msg = Image()
        msg.header.stamp, msg.header.frame_id = stamp, frame_id
        msg.height, msg.width = array.shape[:2]
        msg.encoding, msg.is_bigendian = encoding, 0
        msg.step = array.strides[0]
        # array.array('B', bytes) lewat fast-path setter Image.data
        # (rosidl_generator_py) yang langsung assign tanpa validasi
        # per-elemen; assign `bytes`/numpy array biasa jatuh ke validasi
        # Python murni all(isinstance(v, int)...)/all(0<=v<256...) per BYTE
        # (2.76 juta elemen di HD), diukur ~0.45s/frame di CPU Jetson ini --
        # itulah bottleneck asli rate node (bukan StereoSGBM seperti diduga
        # awal). array.array harus dibangun dari `bytes`, BUKAN langsung dari
        # memoryview numpy (`array.tobytes().data`), yang diukur malah lebih
        # lambat (~0.21s, constructor array.array lewat buffer protocol beda
        # jalur dari lewat bytes).
        msg.data = _array_module.array('B', array.tobytes())
        return msg

    def _rectify_and_depth(self, frame):
        left_raw, right_raw = frame[:, :self.eye_w], frame[:, self.eye_w:]
        left = cv2.remap(left_raw, self.map_left[0], self.map_left[1], cv2.INTER_LINEAR)
        right = cv2.remap(right_raw, self.map_right[0], self.map_right[1], cv2.INTER_LINEAR)
        gray_left = cv2.cvtColor(left, cv2.COLOR_BGR2GRAY)
        gray_right = cv2.cvtColor(right, cv2.COLOR_BGR2GRAY)
        disparity = self.matcher.compute(gray_left, gray_right).astype(np.float32) / 16.0
        # depth = baseline * fx / disparity (lihat
        # mrm1_algorithms.zed_stereo_calib.disparity_to_depth_m, versi
        # ter-vektorisasi numpy di sini karena dipanggil per-piksel/frame).
        with np.errstate(divide='ignore', invalid='ignore'):
            depth = np.where(disparity > 0, self.calib.baseline_m * self.rect_fx / disparity, np.nan)
        depth[(depth < DEPTH_MIN_M) | (depth > DEPTH_MAX_M)] = np.nan
        return left, depth

    def _tick(self):
        now_ns = self.get_clock().now().nanoseconds
        stream_due = self.stream_sender is not None and (
            now_ns - self._last_stream_ns
            >= int(1_000_000_000 / float(self.get_parameter('stream_fps').value)))
        laptop_dds = self.get_parameter('publish_laptop_dds').value
        publish_legacy = bool(
            self.get_parameter('legacy_rgb_topic').value != self.get_parameter('rgb_topic').value
            and self.legacy_rgb_pub.get_subscription_count())
        publish_rgb = bool(self.rgb_pub.get_subscription_count())
        publish_depth = bool(self.depth_pub.get_subscription_count())
        need_anything = (stream_due or laptop_dds or publish_rgb or publish_legacy
                          or publish_depth or self.info_pub.get_subscription_count())
        if not need_anything:
            return
        ok, frame = self.capture.read()
        if not ok or frame is None:
            self.get_logger().warn('Frame ZED (V4L2) tidak tersedia.', throttle_duration_sec=3.0)
            return
        stamp = self.get_clock().now().to_msg()
        self.camera_info.header.stamp, self.camera_info.header.frame_id = stamp, self.frame_id
        self.info_pub.publish(self.camera_info)
        # Rektifikasi+disparity selalu dihitung bersama (StereoSGBM butuh
        # kedua mata sekalipun hanya RGB yang diminta) -- beda dengan ZED SDK
        # yang bisa retrieve_image/measure terpisah.
        bgr, depth = self._rectify_and_depth(frame)
        if publish_rgb or publish_legacy:
            rgb_msg = self._image_msg(bgr, 'bgr8', stamp, self.frame_id)
            if publish_rgb:
                self.rgb_pub.publish(rgb_msg)
            if publish_legacy:
                self.legacy_rgb_pub.publish(rgb_msg)
        if publish_depth:
            self.depth_pub.publish(self._image_msg(depth, '32FC1', stamp, self.frame_id))
        if laptop_dds:
            factor = int(self.get_parameter('laptop_downsample').value)
            self.rgb_laptop_pub.publish(self._image_msg(bgr[::factor, ::factor], 'bgr8', stamp, self.frame_id))
            self.depth_laptop_pub.publish(self._image_msg(depth[::factor, ::factor], '32FC1', stamp, self.frame_id))
            self.laptop_camera_info.header.stamp, self.laptop_camera_info.header.frame_id = stamp, self.frame_id
            self.info_laptop_pub.publish(self.laptop_camera_info)
        if stream_due:
            factor = int(self.get_parameter('stream_downsample').value)
            depth_factor = int(self.get_parameter('stream_depth_downsample').value)
            self.stream_sender.submit(bgr[::factor, ::factor],
                                      depth[::factor, ::factor], self._scaled_camera_info(factor),
                                      depth_factor, stamp)
            self._last_stream_ns = now_ns

    def destroy_node(self):
        if self.stream_sender is not None:
            self.stream_sender.close()
        if hasattr(self, 'capture'):
            self.capture.release()
        return super().destroy_node()


def main():
    rclpy.init()
    node = ZedV4l2StereoPublisher()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
