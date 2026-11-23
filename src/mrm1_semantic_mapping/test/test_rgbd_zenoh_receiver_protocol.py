"""Protokol RGB-D Zenoh: penerima laptop harus mengerti RGD2 dan RGD3 dan tidak pernah membuang paket tanpa alasan.
Regresi 2026-11-23: pengirim Jetson naik ke RGD3 (pitch IMU) sementara penerima laptop RGD2 -> semua paket dibuang diam-diam, kamera di dashboard OFF."""
import io
import math
import struct
import zlib

import cv2
import numpy as np
import pytest

from mrm1_semantic_mapping import rgbd_zenoh_receiver as rx

W, H, DF = 64, 36, 4          # RGB penuh 64x36, depth 16x9


def make_payload(magic=b'RGD3', codec=rx.CODEC_JPEG, pitch=12.5, depth_factor=DF, depth_w=W // DF, depth_h=H // DF, corrupt_len=0, depth_bytes=None):
    """Meniru zed2i_rgbd_publisher.RgbdZenohSender._encode."""
    rng = np.random.default_rng(1)
    bgr = rng.integers(0, 255, (H, W, 3), dtype=np.uint8)
    if codec == rx.CODEC_JPEG:
        ok, buf = cv2.imencode('.jpg', bgr, [cv2.IMWRITE_JPEG_QUALITY, 90])
        rgb_blob = buf.tobytes()
    else:
        rgb_blob = zlib.compress(bgr.tobytes(), 1)
    depth_mm = np.full((depth_h, depth_w), 1500, dtype=np.uint16)
    depth_blob = zlib.compress(depth_bytes if depth_bytes is not None else depth_mm.tobytes(), 1)
    args = (magic, 100, 200, W, H, depth_w, depth_h, 600.0, 610.0, 32.0, 18.0, len(rgb_blob) + corrupt_len, len(depth_blob), codec, depth_factor)
    meta = rx.META_BY_MAGIC[magic].pack(*(args + ((pitch,) if magic == b'RGD3' else ())))
    return meta + rgb_blob + depth_blob


def test_v3_header_matches_the_jetson_sender_layout():
    assert rx.META_V3.size == rx.META_V2.size + 8                       # tepat satu double (pitch) lebih panjang
    assert rx.META_V3.format.endswith('d') and rx.META_V3.format.startswith(rx.META_V2.format)


@pytest.mark.parametrize('codec', [rx.CODEC_JPEG, rx.CODEC_ZLIB])
def test_rgd3_decodes_with_pitch(codec):
    bgr, depth, full, h = rx.decode_payload(make_payload(b'RGD3', codec, pitch=12.5))
    assert h['pitch_deg'] == 12.5 and h['sec'] == 100 and h['nanosec'] == 200 and h['depth_factor'] == DF
    assert depth.shape == (H // DF, W // DF) and depth.dtype == np.float32 and abs(float(depth[0, 0]) - 1.5) < 1e-6
    assert bgr.shape[:2] == (H // DF, W // DF)                           # RGB diselaraskan ke ukuran depth
    assert full is None


def test_rgd2_still_decodes_and_pitch_is_nan():
    bgr, depth, full, h = rx.decode_payload(make_payload(b'RGD2', rx.CODEC_ZLIB))
    assert math.isnan(h['pitch_deg']) and depth.shape == (H // DF, W // DF)


def test_want_full_returns_full_resolution_rgb():
    bgr, depth, full, h = rx.decode_payload(make_payload(b'RGD3', rx.CODEC_ZLIB), want_full=True)
    assert full is not None and full.shape[:2] == (H, W)


def test_nan_pitch_roundtrips():
    h = rx.parse_header(make_payload(b'RGD3', pitch=float('nan')))[0]
    assert math.isnan(h['pitch_deg'])


@pytest.mark.parametrize('payload,fragment', [
    (b'', 'terlalu pendek'),
    (b'RG', 'terlalu pendek'),
    (b'XXXX' + b'\0' * 80, 'tidak dikenal'),
    (b'RGD9' + b'\0' * 80, 'tidak dikenal'),
    (b'RGD3' + b'\0' * 10, 'terpotong'),
])
def test_rejections_always_have_a_reason(payload, fragment):
    with pytest.raises(rx.PayloadError) as err:
        rx.decode_payload(payload)
    assert fragment in str(err.value)


def test_length_mismatch_and_truncated_body_are_rejected_with_reason():
    with pytest.raises(rx.PayloadError, match='panjang paket tidak cocok'):
        rx.decode_payload(make_payload(b'RGD3', corrupt_len=8))
    with pytest.raises(rx.PayloadError, match='panjang paket tidak cocok'):
        rx.decode_payload(make_payload(b'RGD3')[:-5])


def test_wrong_depth_size_and_zero_depth_factor_are_rejected_with_reason():
    with pytest.raises(rx.PayloadError, match='ukuran depth'):
        rx.decode_payload(make_payload(b'RGD3', depth_bytes=b'\0' * 10))
    with pytest.raises(rx.PayloadError, match='depth_factor nol'):
        rx.decode_payload(make_payload(b'RGD3', depth_factor=0))


def test_the_old_rgd2_only_receiver_would_have_dropped_every_rgd3_packet():
    """Penjelasan regresinya: penerima lama menolak magic selain RGD2 secara diam-diam."""
    assert rx.MAGIC == b'RGD2' and rx.META.size == rx.META_V2.size       # nama lama masih ada untuk kompatibilitas
    p = make_payload(b'RGD3')
    assert p[:4] == b'RGD3' and rx.META_V2.size + len(p[rx.META_V3.size:]) != len(p)   # panjang RGD2 tidak cocok dengan paket RGD3
