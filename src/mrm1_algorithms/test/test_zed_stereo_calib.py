"""Unit test mrm1_algorithms.zed_stereo_calib -- parsing kalibrasi ZED 2i +
matematika rotasi/depth murni (tanpa cv2/kamera asli)."""
import math

import pytest

from mrm1_algorithms.zed_stereo_calib import (
    disparity_to_depth_m,
    parse_zed_conf,
    resolution_key_for_eye_size,
    rotation_matrix,
)

# File sungguhan, dibaca read-only dari ZED 2i terpasang di Jetson MRM1
# (/usr/local/zed/settings/SN34654505.conf), supaya test memakai angka
# nyata, bukan data karangan.
SAMPLE_CONF = """
[LEFT_CAM_2K]
fx=1069.15
fy=1068.81
cx=1088.75
cy=652.668
k1=-0.053692
k2=0.0265645
p1=0.000107317
p2=-0.000315831
k3=-0.0103529

[RIGHT_CAM_2K]
fx=1071.53
fy=1071.8
cx=1091.82
cy=666.678
k1=-0.0545982
k2=0.0271673
p1=3.66001e-05
p2=0.000257372
k3=-0.0106779

[LEFT_CAM_HD]
fx=534.575
fy=534.405
cx=630.875
cy=374.334
k1=-0.053692
k2=0.0265645
p1=0.000107317
p2=-0.000315831
k3=-0.0103529

[RIGHT_CAM_HD]
fx=535.765
fy=535.9
cx=632.41
cy=381.339
k1=-0.0545982
k2=0.0271673
p1=3.66001e-05
p2=0.000257372
k3=-0.0106779

[STEREO]
Baseline=119.695
TY=-0.200397
TZ=0.823371
CV_2K=0.00731564
CV_HD=0.00731564
RX_2K=-0.000980036
RX_HD=-0.000980036
RZ_2K=0.0018005
RZ_HD=0.0018005

[MISC]
Sensor_ID=0
"""


def test_parse_reads_left_right_intrinsics_per_resolution():
    calib = parse_zed_conf(SAMPLE_CONF)
    assert calib.left['2K'].fx == pytest.approx(1069.15)
    assert calib.left['2K'].cx == pytest.approx(1088.75)
    assert calib.right['2K'].fx == pytest.approx(1071.53)
    assert calib.left['HD'].fx == pytest.approx(534.575)


def test_parse_reads_stereo_baseline_in_meters_not_millimeters():
    calib = parse_zed_conf(SAMPLE_CONF)
    # File menyimpan mm (Baseline=119.695); modul harus mengonversi ke meter
    # supaya konsisten dengan seluruh kerangka {0}/TF MRM1 yang berbasis meter.
    assert calib.baseline_m == pytest.approx(0.119695)
    assert calib.ty_m == pytest.approx(-0.000200397)
    assert calib.tz_m == pytest.approx(0.000823371)


def test_parse_rejects_conf_without_stereo_section():
    both_lenses = ('[LEFT_CAM_2K]\nfx=1\nfy=1\ncx=1\ncy=1\nk1=0\nk2=0\np1=0\np2=0\nk3=0\n'
                   '[RIGHT_CAM_2K]\nfx=1\nfy=1\ncx=1\ncy=1\nk1=0\nk2=0\np1=0\np2=0\nk3=0\n')
    with pytest.raises(ValueError, match='STEREO'):
        parse_zed_conf(both_lenses)


def test_parse_rejects_conf_without_any_cam_sections():
    with pytest.raises(ValueError, match='LEFT_CAM'):
        parse_zed_conf('[STEREO]\nBaseline=100\nCV_2K=0\n')


def test_camera_matrix_and_distortion_follow_opencv_convention():
    calib = parse_zed_conf(SAMPLE_CONF)
    lens = calib.left['2K']
    k = lens.camera_matrix()
    assert k[0][0] == pytest.approx(lens.fx)
    assert k[1][1] == pytest.approx(lens.fy)
    assert k[0][2] == pytest.approx(lens.cx)
    assert k[1][2] == pytest.approx(lens.cy)
    # OpenCV distCoeffs = (k1, k2, p1, p2, k3).
    assert lens.distortion() == (lens.k1, lens.k2, lens.p1, lens.p2, lens.k3)


def test_rotation_matrix_identity_when_all_angles_zero():
    r = rotation_matrix(0.0, 0.0, 0.0)
    for i in range(3):
        for j in range(3):
            assert r[i][j] == pytest.approx(1.0 if i == j else 0.0, abs=1e-12)


def test_rotation_matrix_is_orthonormal_for_small_real_angles():
    # Sudut asli dari kamera ini (CV_2K/RX_2K/RZ_2K) sangat kecil (< 0.01 rad);
    # R^T R harus tetap identitas untuk rotasi murni.
    r = rotation_matrix(cv=0.00731564, rx=-0.000980036, rz=0.0018005)
    rt_r = tuple(
        tuple(sum(r[k][i] * r[k][j] for k in range(3)) for j in range(3))
        for i in range(3)
    )
    for i in range(3):
        for j in range(3):
            assert rt_r[i][j] == pytest.approx(1.0 if i == j else 0.0, abs=1e-9)


def test_calibration_rotation_matrix_uses_resolution_specific_angles():
    calib = parse_zed_conf(SAMPLE_CONF)
    r_2k = calib.rotation_matrix('2K')
    r_direct = rotation_matrix(0.00731564, -0.000980036, 0.0018005)
    assert r_2k == r_direct


def test_calibration_rotation_matrix_falls_back_when_resolution_missing():
    calib = parse_zed_conf(SAMPLE_CONF)
    # VGA tidak ada di SAMPLE_CONF: harus jatuh ke salah satu nilai yang ada,
    # bukan error atau diam-diam pakai 0 (yang akan salah secara halus).
    r_vga = calib.rotation_matrix('VGA')
    assert r_vga != rotation_matrix(0.0, 0.0, 0.0)


def test_translation_uses_baseline_as_positive_x_right_relative_left():
    calib = parse_zed_conf(SAMPLE_CONF)
    tx, ty, tz = calib.translation_m()
    assert tx == pytest.approx(0.119695)
    assert ty == pytest.approx(calib.ty_m)
    assert tz == pytest.approx(calib.tz_m)


def test_resolution_key_for_eye_size_matches_known_v4l2_formats():
    # Dikonfirmasi lewat v4l2-ctl --list-formats-ext di /dev/video0 ZED 2i:
    # frame YUYV side-by-side 4416x1242 -> per-mata 2208x1242 = '2K'.
    assert resolution_key_for_eye_size(2208, 1242) == '2K'
    assert resolution_key_for_eye_size(1280, 720) == 'HD'
    assert resolution_key_for_eye_size(99, 99) is None


def test_disparity_to_depth_matches_pinhole_stereo_formula():
    # depth = baseline * fx / disparity; baseline 0.12 m, fx 1000 px,
    # disparity 100 px -> depth 1.2 m.
    depth = disparity_to_depth_m(disparity_px=100.0, baseline_m=0.12, fx_px=1000.0)
    assert depth == pytest.approx(1.2)


def test_disparity_to_depth_rejects_non_positive_disparity():
    # Disparity <= 0 berarti titik tak-hingga/di belakang kamera atau noise
    # match gagal -- harus None, bukan depth negatif/inf yang diam-diam lolos
    # ke hilir (TF kamera/arm_ik_node bisa menerima titik tidak masuk akal).
    assert disparity_to_depth_m(0.0, baseline_m=0.12, fx_px=1000.0) is None
    assert disparity_to_depth_m(-5.0, baseline_m=0.12, fx_px=1000.0) is None
    assert disparity_to_depth_m(None, baseline_m=0.12, fx_px=1000.0) is None


def test_disparity_to_depth_rejects_non_positive_baseline_or_fx():
    assert disparity_to_depth_m(50.0, baseline_m=0.0, fx_px=1000.0) is None
    assert disparity_to_depth_m(50.0, baseline_m=0.12, fx_px=0.0) is None
