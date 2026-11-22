"""Parsing + math murni untuk kalibrasi stereo pabrik ZED 2i (file .conf SDK) --
tidak ada import ROS/cv2/numpy di sini, supaya bisa di-unit-test tanpa kamera
maupun ZED SDK sama sekali.

Latar belakang (lihat mrm1_perception/launch/camera.launch.py untuk detail
bug): nvargus-daemon di Jetson ini (L4T R36.5.2) SEGV setiap ada klien
connect -- termasuk ZED SDK (pyzed), yang secara internal tetap mencoba
Argus walau device sudah dipilih via serial number. Downgrade paket
nvidia-l4t-camera dicoba dan dibatalkan: rantai dependensi exact-version
menarik nvidia-l4t-multimedia + nvidia-l4t-multimedia-utils + nvidia-l4t-nvsci
(dan berpotensi lebih jauh lagi, termasuk CUDA yang dipakai YOLO) -- dinilai
terlalu berisiko untuk robot produksi.

ZED 2i tetap device UVC standar (lihat v4l2-ctl --list-formats-ext di
/dev/video0): YUYV side-by-side kiri+kanan, resolusi 4416x1242 (2K),
3840x1080 (FHD), 2560x720 (HD), 1344x376 (VGA) -- bisa diambil langsung
lewat V4L2/OpenCV, sepenuhnya melewati Argus. Modul ini mem-parse file
kalibrasi pabrik yang sudah disimpan ZED SDK sebelumnya di
/usr/local/zed/settings/SN<serial>.conf (format INI khas Stereolabs) supaya
rektifikasi stereo bisa dihitung sendiri dengan OpenCV (cv2.stereoRectify),
tanpa SDK.

PERINGATAN AKURASI: rotasi antar-lensa di file ini disimpan sebagai tiga
sudut Euler (CV, RX, RZ, radian) per Stereolabs -- CV = rotasi di sekitar
sumbu Y (konvergensi), RX = sumbu X, RZ = sumbu Z, diterapkan ke kamera
KANAN relatif kamera KIRI. Urutan perkalian (Rz * Ry * Rx) diambil dari
proyek open-source zed-open-capture (yang memecahkan masalah identik:
rektifikasi V4L2 mandiri dari file .conf yang sama), BUKAN didokumentasikan
resmi oleh Stereolabs untuk publik -- hasilnya harus diverifikasi langsung
di kamera (mis. baris epipolar lurus setelah rektifikasi, jarak depth
terhadap objek pada jarak terukur) sebelum dipercaya untuk estimasi target
lengan. Lihat rencana gerbang 3: data positif dari kamera ini WAJIB
divalidasi sebelum dipakai mengarahkan gerakan nyata.
"""
import configparser
import math
from dataclasses import dataclass
from typing import Dict, Optional, Tuple

Matrix3 = Tuple[Tuple[float, float, float],
                 Tuple[float, float, float],
                 Tuple[float, float, float]]

# (lebar per mata, tinggi) -- dikonfirmasi lewat v4l2-ctl --list-formats-ext
# di /dev/video0 pada ZED 2i ini: frame V4L2 penuh adalah 2x lebar ini.
RESOLUTION_DIMENSIONS = {
    '2K': (2208, 1242),
    'FHD': (1920, 1080),
    'HD': (1280, 720),
    'VGA': (672, 376),
}


@dataclass(frozen=True)
class LensIntrinsics:
    """Intrinsik + distorsi satu lensa pada satu resolusi (bagian [LEFT/RIGHT_CAM_*])."""
    fx: float
    fy: float
    cx: float
    cy: float
    k1: float
    k2: float
    p1: float
    p2: float
    k3: float

    def camera_matrix(self) -> Matrix3:
        return ((self.fx, 0.0, self.cx),
                (0.0, self.fy, self.cy),
                (0.0, 0.0, 1.0))

    def distortion(self) -> Tuple[float, float, float, float, float]:
        # Urutan OpenCV: k1, k2, p1, p2, k3.
        return (self.k1, self.k2, self.p1, self.p2, self.k3)


@dataclass(frozen=True)
class ZedStereoCalibration:
    """Kalibrasi stereo penuh satu unit ZED, semua resolusi yang ada di file."""
    left: Dict[str, LensIntrinsics]
    right: Dict[str, LensIntrinsics]
    baseline_m: float          # jarak antar lensa (sumbu X), dari [STEREO] Baseline (mm)
    ty_m: float
    tz_m: float
    # Rotasi kanan relatif kiri, per resolusi (radian); proyek ZED sering
    # menyimpan nilai identik di semua resolusi, tapi dibaca per-kunci di
    # sini kalau suatu saat berbeda.
    cv_rad: Dict[str, float]
    rx_rad: Dict[str, float]
    rz_rad: Dict[str, float]

    def translation_m(self, resolution: str = '2K') -> Tuple[float, float, float]:
        # Stereolabs menyimpan Baseline sebagai jarak positif; kamera KANAN
        # berada di +X relatif KIRI, jadi T kiri->kanan = (+baseline, TY, TZ).
        return (self.baseline_m, self.ty_m, self.tz_m)

    def rotation_matrix(self, resolution: str = '2K') -> Matrix3:
        cv = self.cv_rad.get(resolution, next(iter(self.cv_rad.values()), 0.0))
        rx = self.rx_rad.get(resolution, next(iter(self.rx_rad.values()), 0.0))
        rz = self.rz_rad.get(resolution, next(iter(self.rz_rad.values()), 0.0))
        return rotation_matrix(cv, rx, rz)


def _matmul3(a: Matrix3, b: Matrix3) -> Matrix3:
    return tuple(
        tuple(sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3))
        for i in range(3)
    )


def rotation_matrix(cv: float, rx: float, rz: float) -> Matrix3:
    """R = Rz(rz) @ Ry(cv) @ Rx(rx), konvensi file .conf ZED (lihat docstring modul)."""
    cx, sx = math.cos(rx), math.sin(rx)
    cy, sy = math.cos(cv), math.sin(cv)
    cz, sz = math.cos(rz), math.sin(rz)
    r_x = ((1.0, 0.0, 0.0), (0.0, cx, -sx), (0.0, sx, cx))
    r_y = ((cy, 0.0, sy), (0.0, 1.0, 0.0), (-sy, 0.0, cy))
    r_z = ((cz, -sz, 0.0), (sz, cz, 0.0), (0.0, 0.0, 1.0))
    return _matmul3(r_z, _matmul3(r_y, r_x))


def resolution_key_for_eye_size(width: int, height: int) -> Optional[str]:
    """Nama bagian ('2K'/'FHD'/'HD'/'VGA') untuk ukuran SATU mata (sudah dibelah dua)."""
    for key, (w, h) in RESOLUTION_DIMENSIONS.items():
        if (w, h) == (width, height):
            return key
    return None


def disparity_to_depth_m(disparity_px: float, baseline_m: float, fx_px: float) -> Optional[float]:
    """Pers. depth = baseline * fx / disparity. None bila disparity tidak valid (<=0)."""
    if disparity_px is None or disparity_px <= 0 or baseline_m <= 0 or fx_px <= 0:
        return None
    return baseline_m * fx_px / disparity_px


def _section_intrinsics(parser: configparser.ConfigParser, section: str) -> Optional[LensIntrinsics]:
    if not parser.has_section(section):
        return None
    get = lambda key: float(parser.get(section, key))  # noqa: E731
    return LensIntrinsics(
        fx=get('fx'), fy=get('fy'), cx=get('cx'), cy=get('cy'),
        k1=get('k1'), k2=get('k2'), p1=get('p1'), p2=get('p2'), k3=get('k3'))


def parse_zed_conf(text: str) -> ZedStereoCalibration:
    """Parse isi file SN<serial>.conf (format Stereolabs) jadi ZedStereoCalibration."""
    parser = configparser.ConfigParser()
    parser.read_string(text)

    left, right = {}, {}
    for key in RESOLUTION_DIMENSIONS:
        lens = _section_intrinsics(parser, f'LEFT_CAM_{key}')
        if lens is not None:
            left[key] = lens
        lens = _section_intrinsics(parser, f'RIGHT_CAM_{key}')
        if lens is not None:
            right[key] = lens
    if not left or not right:
        raise ValueError('File kalibrasi ZED tidak berisi bagian LEFT_CAM_*/RIGHT_CAM_* yang dikenali.')

    if not parser.has_section('STEREO'):
        raise ValueError('File kalibrasi ZED tidak punya bagian [STEREO].')
    stereo = parser['STEREO']
    baseline_m = float(stereo.get('Baseline', fallback='0')) / 1000.0
    ty_m = float(stereo.get('TY', fallback='0')) / 1000.0
    tz_m = float(stereo.get('TZ', fallback='0')) / 1000.0
    if baseline_m <= 0:
        raise ValueError('Baseline stereo di file kalibrasi ZED tidak valid (<= 0).')

    cv_rad, rx_rad, rz_rad = {}, {}, {}
    for key in RESOLUTION_DIMENSIONS:
        if stereo.get(f'CV_{key}') is not None:
            cv_rad[key] = float(stereo[f'CV_{key}'])
        if stereo.get(f'RX_{key}') is not None:
            rx_rad[key] = float(stereo[f'RX_{key}'])
        if stereo.get(f'RZ_{key}') is not None:
            rz_rad[key] = float(stereo[f'RZ_{key}'])
    if not cv_rad:
        raise ValueError('File kalibrasi ZED tidak punya CV_<resolusi> di bagian [STEREO].')

    return ZedStereoCalibration(left=left, right=right, baseline_m=baseline_m,
                                 ty_m=ty_m, tz_m=tz_m, cv_rad=cv_rad, rx_rad=rx_rad, rz_rad=rz_rad)
