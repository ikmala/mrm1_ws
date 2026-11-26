#!/usr/bin/env python3
"""Minimal ZED SDK publisher for the Jetson.

It intentionally publishes RGB-D primitives, not a dense PointCloud2.  The
laptop receives the three synchronized topics and reconstructs only points
selected by semantic masks, saving network bandwidth and Jetson compute.
"""
import array as _array_module
import io
import json
import queue
import struct
import threading
import zlib

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, Imu

try:
    # cv2 di Jetson ini rusak (dikompilasi untuk NumPy 1.x, terpasang 2.x);
    # PIL sistem tetap bisa encode JPEG 2K q90 dalam ~30 ms.
    from PIL import Image as PilImage
except ImportError:
    PilImage = None


class RgbdZenohSender:
    """Best-effort RGB-D transport to the workstation over Zenoh, without ROS/DDS LAN traffic.

    Protokol RGD3 (RGD2 + pitch IMU): RGB resolusi penuh (JPEG) + depth terdesimasi (zlib uint16 mm)
    + sudut pitch IMU ZED (derajat, NaN bila tidak tersedia) yang diukur PADA SAAT FRAME INI, bukan
    ditaksir dari perintah servo -- lihat Zed2iRgbdPublisher._pitch_deg.  Intrinsik di header berlaku
    untuk RGB; laptop menskalakannya untuk depth dengan depth_factor.  Laptop (rgbd_zenoh_receiver)
    listen; Jetson connect.  MAGIC dinaikkan dari RGD2 karena ukuran payload berubah (field baru);
    penerima RGD2 lama akan menolak paket ini dengan aman (magic tidak cocok), bukan salah-parse.
    """

    MAGIC = b'RGD3'
    CODEC_ZLIB, CODEC_JPEG = 0, 1
    _META = struct.Struct('!4sIIHHHHddddIIBBd')

    def __init__(self, connect, key, jpeg_quality):
        import zenoh
        endpoints = [str(e) for e in connect if str(e)]
        if not endpoints:
            raise ValueError('Minimal satu zenoh_connect wajib diisi.')
        self.jpeg_quality = int(jpeg_quality)
        config = zenoh.Config()
        config.insert_json5('mode', '"peer"')
        # LAN dan Tailscale dicoba bersamaan; Zenoh menyambung ulang sendiri
        # bila laptop belum hidup atau WiFi putus, tanpa restart ZED.
        config.insert_json5('connect/endpoints', json.dumps(endpoints))
        config.insert_json5('connect/exit_on_failure', 'false')
        config.insert_json5('scouting/multicast/enabled', 'false')
        self._session = zenoh.open(config)
        # DROP: frame lama dibuang bila WiFi tersendat, bukan menumpuk latensi.
        self._publisher = self._session.declare_publisher(
            key, congestion_control=zenoh.CongestionControl.DROP)
        self.frames = queue.Queue(maxsize=1)
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True, name='rgbd-zenoh')
        self._thread.start()

    def submit(self, bgr, depth_m, info, depth_factor, stamp, pitch_deg=None):
        # Hanya salin di sini; encode JPEG/zlib dikerjakan thread pengirim agar
        # loop grab ZED tidak tertahan oleh kompresi frame 2K.
        sample = (np.ascontiguousarray(bgr), np.array(depth_m[::depth_factor, ::depth_factor]),
                  (info.k[0], info.k[4], info.k[2], info.k[5]), int(depth_factor),
                  stamp.sec, stamp.nanosec, float('nan') if pitch_deg is None else float(pitch_deg))
        try:
            self.frames.put_nowait(sample)
        except queue.Full:
            try:
                self.frames.get_nowait()
            except queue.Empty:
                pass
            try:
                self.frames.put_nowait(sample)
            except queue.Full:
                pass

    def _encode(self, sample):
        bgr, depth_m, (fx, fy, cx, cy), depth_factor, sec, nanosec, pitch_deg = sample
        if PilImage is not None:
            buffer = io.BytesIO()
            PilImage.fromarray(bgr[:, :, ::-1]).save(buffer, 'JPEG', quality=self.jpeg_quality)
            rgb_blob, codec = buffer.getvalue(), self.CODEC_JPEG
        else:
            rgb_blob, codec = zlib.compress(bgr.tobytes(), level=1), self.CODEC_ZLIB
        depth_mm = np.nan_to_num(depth_m * 1000.0, nan=0.0, posinf=0.0, neginf=0.0)
        depth_mm = np.clip(depth_mm, 0, 65535).astype(np.uint16)
        depth_blob = zlib.compress(np.ascontiguousarray(depth_mm).tobytes(), level=1)
        meta = self._META.pack(
            self.MAGIC, sec, nanosec, bgr.shape[1], bgr.shape[0],
            depth_mm.shape[1], depth_mm.shape[0], fx, fy, cx, cy,
            len(rgb_blob), len(depth_blob), codec, depth_factor, pitch_deg)
        return meta + rgb_blob + depth_blob

    def _run(self):
        while not self._stop.is_set():
            try:
                sample = self.frames.get(timeout=0.25)
            except queue.Empty:
                continue
            try:
                self._publisher.put(self._encode(sample))
            except Exception:  # noqa: BLE001 - satu frame gagal tidak boleh mematikan thread
                continue

    def close(self):
        self._stop.set()
        self._thread.join(timeout=1.0)
        self._publisher.undeclare()
        self._session.close()


class Zed2iRgbdPublisher(Node):
    def __init__(self):
        super().__init__('zed2i_rgbd_publisher')
        try:
            import pyzed.sl as sl
        except ImportError as exc:
            raise RuntimeError('ZED SDK Python API (pyzed) tidak tersedia.') from exc
        self.sl = sl
        self.declare_parameter('resolution', 'HD2K')
        self.declare_parameter('camera_fps', 15)
        self.declare_parameter('depth_mode', 'PERFORMANCE')
        # 0 = pilih satu-satunya ZED USB/GMSL yang terdeteksi. Menetapkan
        # serial membuat SDK memilih input ZED secara eksplisit; tanpa ini
        # pada Jetson tertentu SDK dapat mencoba Argus/CSI walaupun ZED 2i
        # USB sudah terdeteksi.
        self.declare_parameter('serial_number', 0)
        self.declare_parameter('frame_id', 'camera_color_optical_frame')
        self.declare_parameter('rgb_topic', '/zed/zed_node/rgb/image_rect_color')
        # Preserve the dashboard's existing RGB subscription during migration
        # away from usb_cam.  Semantic mapping uses rgb_topic above.
        self.declare_parameter('legacy_rgb_topic', '/zed/zed_node/rgb/color/rect/image')
        self.declare_parameter('depth_topic', '/zed/zed_node/depth/depth_registered')
        self.declare_parameter('camera_info_topic', '/zed/zed_node/rgb/camera_info')
        # DDS discovery works across the current LAN, but full HD raw images
        # (2.8--3.7 MB/frame) do not.  These decimated streams are solely for
        # the laptop semantic pipeline; dashboard continues using full RGB.
        self.declare_parameter('laptop_downsample', 4)
        self.declare_parameter('rgb_laptop_topic', '/zed/zed_node/rgb/image_rect_color_laptop')
        self.declare_parameter('depth_laptop_topic', '/zed/zed_node/depth/depth_registered_laptop')
        self.declare_parameter('camera_info_laptop_topic', '/zed/zed_node/rgb/camera_info_laptop')
        # Zenoh is the only Jetson-to-laptop camera transport. DDS
        # remains local to each machine for dashboard/RViz convenience.
        self.declare_parameter('publish_laptop_dds', False)
        self.declare_parameter('stream_enabled', True)
        # LAN laptop dan Tailscale laptop; laptop listen di port 7447.
        self.declare_parameter(
            'zenoh_connect', ['tcp/192.168.198.190:7447', 'tcp/100.65.166.116:7447'])
        self.declare_parameter('zenoh_key', 'mrm1/camera/rgbd')
        self.declare_parameter('stream_fps', 2.0)
        # RGB dikirim JPEG resolusi penuh (HD2K = 2208x1242, ~0,5 MB/frame);
        # depth tetap didesimasi karena depth ZED tidak setajam RGB dan
        # node laptop (SAM/semantic) memproyeksikan pada resolusi depth.
        self.declare_parameter('stream_downsample', 1)
        self.declare_parameter('stream_depth_downsample', 4)
        self.declare_parameter('stream_jpeg_quality', 90)
        # Topik RGB kecil khusus browser (web_video_server): di-resize oleh ZED SDK di GPU dan
        # hanya diproses bila ada subscriber, sehingga tidak membebani loop RGB-D utama.
        self.declare_parameter('web_topic', '/zed/zed_node/rgb/web/image')
        # FPS khusus tampilan web (MJPEG). Tidak memengaruhi topik RGB/depth untuk YOLO/semantic (tetap camera_fps).
        self.declare_parameter('web_fps', 5.0)
        self._last_web_ns = 0
        self.declare_parameter('web_width', 640)
        self.declare_parameter('web_height', 360)
        # Pitch IMU bawaan ZED 2i, diukur pada saat frame (bukan ditaksir dari sudut servo).
        # BELUM DIVALIDASI di robot asli: tanda/konvensi sumbu pitch di _pitch_deg() harus dicek
        # dulu (uji kecil: gerakkan servo tilt sudut yang diketahui, lihat apakah delta pitch IMU
        # sepadan) sebelum dipercaya menggantikan tilt_deg servo di pipeline sapuan.
        self.declare_parameter('imu_topic', '/zed/zed_node/imu/data')

        self.frame_id = self.get_parameter('frame_id').value
        self.rgb_pub = self.create_publisher(
            Image, self.get_parameter('rgb_topic').value, qos_profile_sensor_data)
        self.legacy_rgb_pub = self.create_publisher(
            Image, self.get_parameter('legacy_rgb_topic').value, qos_profile_sensor_data)
        self.depth_pub = self.create_publisher(
            Image, self.get_parameter('depth_topic').value, qos_profile_sensor_data)
        self.info_pub = self.create_publisher(
            CameraInfo, self.get_parameter('camera_info_topic').value, qos_profile_sensor_data)
        # Reliable agar web_video_server bisa subscribe (best-effort tidak akan cocok).
        self.web_pub = self.create_publisher(
            Image, self.get_parameter('web_topic').value,
            QoSProfile(reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST, depth=1))
        self.imu_pub = self.create_publisher(
            Imu, self.get_parameter('imu_topic').value, qos_profile_sensor_data)
        self.rgb_laptop_pub = self.create_publisher(
            Image, self.get_parameter('rgb_laptop_topic').value, qos_profile_sensor_data)
        self.depth_laptop_pub = self.create_publisher(
            Image, self.get_parameter('depth_laptop_topic').value, qos_profile_sensor_data)
        self.info_laptop_pub = self.create_publisher(
            CameraInfo, self.get_parameter('camera_info_laptop_topic').value, qos_profile_sensor_data)

        self.camera = sl.Camera()
        init = sl.InitParameters()
        devices = list(sl.Camera.get_device_list())
        requested_serial = int(self.get_parameter('serial_number').value)
        if not devices:
            raise RuntimeError('Tidak ada kamera ZED yang terdeteksi oleh ZED SDK.')
        if requested_serial:
            selected = next(
                (device for device in devices
                 if int(device.serial_number) == requested_serial), None)
            if selected is None:
                available = ', '.join(str(device.serial_number) for device in devices)
                raise RuntimeError(
                    f'ZED serial {requested_serial} tidak ditemukan (tersedia: {available}).')
        else:
            selected = devices[0]
        # Penting untuk ZED 2i USB pada Jetson: ini menghasilkan "Using USB
        # input" dan menghindari fallback Argus/CSI yang tidak relevan.
        init.set_from_serial_number(int(selected.serial_number))
        init.camera_resolution = getattr(sl.RESOLUTION, self.get_parameter('resolution').value)
        init.camera_fps = int(self.get_parameter('camera_fps').value)
        init.depth_mode = getattr(sl.DEPTH_MODE, self.get_parameter('depth_mode').value)
        init.coordinate_units = sl.UNIT.METER
        status = self.camera.open(init)
        if status != sl.ERROR_CODE.SUCCESS:
            raise RuntimeError(f'ZED2i gagal dibuka: {status}')
        self._runtime = sl.RuntimeParameters()
        self.image = sl.Mat()
        self.depth = sl.Mat()
        self.web_image = sl.Mat()
        self.sensors_data = sl.SensorsData()
        self.camera_info = self._camera_info()
        self.laptop_camera_info = self._laptop_camera_info()
        self.stream_sender = None
        self._last_stream_ns = 0
        if self.get_parameter('stream_enabled').value:
            self.stream_sender = RgbdZenohSender(
                self.get_parameter('zenoh_connect').value,
                self.get_parameter('zenoh_key').value,
                self.get_parameter('stream_jpeg_quality').value)
        self.create_timer(1.0 / int(self.get_parameter('camera_fps').value), self._tick)
        self.get_logger().info(
            f'ZED RGB-D aktif (serial {selected.serial_number}); '
            'semantic RGB-D dikirim lewat Zenoh ke laptop.')

    def _camera_info(self):
        configuration = self.camera.get_camera_information().camera_configuration
        calibration = configuration.calibration_parameters.left_cam
        info = CameraInfo()
        info.width, info.height = configuration.resolution.width, configuration.resolution.height
        info.distortion_model = 'plumb_bob'
        info.d = list(calibration.disto)
        info.k = [calibration.fx, 0.0, calibration.cx, 0.0, calibration.fy, calibration.cy, 0.0, 0.0, 1.0]
        info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        info.p = [calibration.fx, 0.0, calibration.cx, 0.0,
                  0.0, calibration.fy, calibration.cy, 0.0,
                  0.0, 0.0, 1.0, 0.0]
        return info

    def _laptop_camera_info(self):
        """Intrinsics must be scaled together with decimated RGB-D pixels."""
        factor = int(self.get_parameter('laptop_downsample').value)
        return self._scaled_camera_info(factor)

    def _scaled_camera_info(self, factor):
        """Return intrinsics matching a simple stride-based decimation."""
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

    def _pitch_deg(self):
        """Sudut pitch (dongak/tunduk, derajat) dari IMU bawaan ZED 2i, time-aligned ke frame gambar
        terakhir yang di-grab() (TIME_REFERENCE.IMAGE) -- bukan ditaksir dari perintah servo tilt.

        Akselerometer memberi referensi gravitasi untuk pitch/roll (tidak ngedrift), beda dengan yaw
        murni-gyro yang ngedrift; karena sapuan tilt cuma butuh pitch, ini cocok dipakai tanpa magnetometer.

        PERINGATAN: tanda dan definisi nol sudut ini mengikuti konvensi sumbu IMU/body ZED SDK, BELUM
        tentu sama dengan definisi tilt_deg servo (0-180, HOME=90) atau pitch_of() di
        plant_density_offline.py (dari normal bidang lantai).  Jangan dipakai menggantikan tilt_deg
        di scan.json sebagai kebenaran mutlak sebelum diverifikasi di robot nyata: gerakkan servo ke
        beberapa sudut yang diketahui (mis. ulangi uji 45/55/70/110 yang sudah ada), bandingkan delta
        derajat yang dilaporkan fungsi ini dengan delta perintah servo.  Dipakai sebagai DELTA antar-
        frame (bukan nilai mutlak) sudah cukup untuk menggantikan tilt_rotation()/skala 0,85.
        """
        if self.camera.get_sensors_data(self.sensors_data, self.sl.TIME_REFERENCE.IMAGE) != self.sl.ERROR_CODE.SUCCESS:
            return None
        qx, qy, qz, qw = self.sensors_data.get_imu_data().get_pose().get_orientation().get()
        sinp = 2.0 * (qw * qx + qy * qz)
        cosp = 1.0 - 2.0 * (qx * qx + qy * qy)
        return float(np.degrees(np.arctan2(sinp, cosp)))

    def _imu_msg(self, pitch_deg, stamp):
        """sensor_msgs/Imu minimal: cuma orientasi pitch yang dipakai (lihat _pitch_deg), roll/yaw
        sengaja dikosongkan (bukan 0 yang sesungguhnya) karena tidak divalidasi/dipakai di pipeline ini."""
        msg = Imu()
        msg.header.stamp, msg.header.frame_id = stamp, self.frame_id
        half = np.radians(pitch_deg) / 2.0
        msg.orientation.x, msg.orientation.w = float(np.sin(half)), float(np.cos(half))
        # covariance[0] = -1 berarti "tidak tersedia" menurut konvensi sensor_msgs/Imu; di sini
        # orientasi (pitch) memang tersedia, jadi dibiarkan 0 (bukan estimasi error yang sudah dihitung).
        return msg

    def _image_msg(self, array, encoding, stamp):
        array = np.ascontiguousarray(array)
        msg = Image()
        msg.header.stamp, msg.header.frame_id = stamp, self.frame_id
        msg.height, msg.width = array.shape[:2]
        msg.encoding, msg.is_bigendian = encoding, 0
        # `msg.data = array.tobytes()` memakan ~1,3 s untuk frame HD2K 8 MB di rclpy Humble (diukur 2026-11-23, Jetson): laju kamera runtuh ke ~0,6 Hz.
        # array.array('B') diterima setter dan ~1,2 ms (isi identik setelah serialisasi bolak-balik).  Sama dengan zed_v4l2_stereo_publisher.
        buffer = _array_module.array('B')
        buffer.frombytes(memoryview(array.reshape(-1).view(np.uint8)))
        msg.step, msg.data = array.strides[0], buffer
        return msg

    def _tick(self):
        # Salin GPU->CPU frame 2K (RGBA 11 MB + depth 11 MB) hanya bila ada yang
        # membutuhkannya: jadwal stream Zenoh atau subscriber DDS lokal.  Tanpa
        # ini node menghabiskan 100% satu core pada 15 Hz dan stream turun <1 Hz.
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
        need_rgb = stream_due or laptop_dds or publish_rgb or publish_legacy
        need_depth = stream_due or laptop_dds or publish_depth
        if not (need_rgb or need_depth or self.info_pub.get_subscription_count()):
            return
        # Depth (GPU+CPU) hanya dihitung bila ada yang memakainya (YOLO/semantic subscribe depth). Hanya tampilan web = tanpa depth.
        self._runtime.enable_depth = bool(need_depth)
        if self.camera.grab(self._runtime) != self.sl.ERROR_CODE.SUCCESS:
            self.get_logger().warn('Frame ZED tidak tersedia.', throttle_duration_sec=3.0)
            return
        stamp = self.get_clock().now().to_msg()
        self.camera_info.header.stamp, self.camera_info.header.frame_id = stamp, self.frame_id
        self.info_pub.publish(self.camera_info)
        need_imu = stream_due or self.imu_pub.get_subscription_count()
        pitch_deg = self._pitch_deg() if need_imu else None
        if self.imu_pub.get_subscription_count() and pitch_deg is not None:
            self.imu_pub.publish(self._imu_msg(pitch_deg, stamp))
        bgr = depth = None
        if need_rgb:
            # LEFT_BGR = BGR 3 kanal eksplisit. VIEW.LEFT di ZED SDK 5.x berurutan BGRA, sehingga
            # irisan [:, :, 2::-1] sebelumnya menghasilkan RGB yang berlabel bgr8 (warna tertukar).
            self.camera.retrieve_image(self.image, self.sl.VIEW.LEFT_BGR)
            # View (tanpa salinan); disalin hanya saat dikirim/diterbitkan.
            bgr = self.image.get_data()
        if need_depth:
            self.camera.retrieve_measure(self.depth, self.sl.MEASURE.DEPTH)
            depth = self.depth.get_data().astype(np.float32, copy=False)
        if publish_rgb or publish_legacy:
            rgb_msg = self._image_msg(bgr, 'bgr8', stamp)
            if publish_rgb:
                self.rgb_pub.publish(rgb_msg)
            if publish_legacy:
                self.legacy_rgb_pub.publish(rgb_msg)
        web_period_ns = int(1_000_000_000 / max(0.5, float(self.get_parameter('web_fps').value)))
        if self.web_pub.get_subscription_count() and now_ns - self._last_web_ns >= web_period_ns:
            self._last_web_ns = now_ns
            resolution = self.sl.Resolution(int(self.get_parameter('web_width').value),
                                            int(self.get_parameter('web_height').value))
            self.camera.retrieve_image(self.web_image, self.sl.VIEW.LEFT_BGR, self.sl.MEM.CPU, resolution)
            self.web_pub.publish(self._image_msg(self.web_image.get_data(), 'bgr8', stamp))
        if publish_depth:
            self.depth_pub.publish(self._image_msg(depth, '32FC1', stamp))
        if laptop_dds:
            factor = int(self.get_parameter('laptop_downsample').value)
            self.rgb_laptop_pub.publish(self._image_msg(bgr[::factor, ::factor], 'bgr8', stamp))
            self.depth_laptop_pub.publish(self._image_msg(depth[::factor, ::factor], '32FC1', stamp))
            self.laptop_camera_info.header.stamp = stamp
            self.laptop_camera_info.header.frame_id = self.frame_id
            self.info_laptop_pub.publish(self.laptop_camera_info)
        if stream_due:
            factor = int(self.get_parameter('stream_downsample').value)
            depth_factor = int(self.get_parameter('stream_depth_downsample').value)
            self.stream_sender.submit(bgr[::factor, ::factor],
                                      depth[::factor, ::factor], self._scaled_camera_info(factor),
                                      depth_factor, stamp, pitch_deg)
            self._last_stream_ns = now_ns

    def destroy_node(self):
        if self.stream_sender is not None:
            self.stream_sender.close()
        if hasattr(self, 'camera'):
            self.camera.close()
        return super().destroy_node()


def main():
    rclpy.init()
    node = Zed2iRgbdPublisher()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
