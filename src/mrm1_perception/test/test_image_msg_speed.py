"""Regresi 2026-11-23: `msg.data = array.tobytes()` memakan ~1,3 s per frame HD2K (8 MB) di rclpy Humble dan meruntuhkan laju kamera lokal ke ~0,6 Hz
(CPU penerbit 97% pada thread utama, GPU 0%).  `_image_msg` harus memakai array.array('B') (~1,2 ms) dan menghasilkan byte yang IDENTIK."""
import importlib
import time
from types import SimpleNamespace

import numpy as np
import pytest

pytest.importorskip('rclpy')
pytest.importorskip('sensor_msgs')
publisher = importlib.import_module('mrm1_perception.zed2i_rgbd_publisher')
from builtin_interfaces.msg import Time  # noqa: E402
STAMP = Time(sec=1, nanosec=2)


def build(array, encoding):
    return publisher.Zed2iRgbdPublisher._image_msg(SimpleNamespace(frame_id='cam'), array, encoding, STAMP)


@pytest.mark.parametrize('array,encoding', [
    (np.random.default_rng(1).integers(0, 255, (36, 64, 3), dtype=np.uint8), 'bgr8'),
    (np.random.default_rng(2).random((9, 16)).astype(np.float32), '32FC1'),
    (np.asfortranarray(np.arange(24, dtype=np.uint8).reshape(4, 6)), 'mono8'),          # tidak kontigu -> harus dikontigukan
    (np.random.default_rng(3).integers(0, 255, (40, 64, 3), dtype=np.uint8)[::2, ::2], 'bgr8'),   # irisan (stride desimasi)
])
def test_message_bytes_are_identical_to_the_array(array, encoding):
    msg = build(array, encoding)
    flat = np.ascontiguousarray(array)
    assert bytes(msg.data) == flat.tobytes()
    assert (msg.height, msg.width, msg.encoding, msg.step) == (flat.shape[0], flat.shape[1], encoding, flat.strides[0])
    assert msg.header.frame_id == 'cam' and msg.header.stamp.sec == 1


def test_full_hd2k_frame_builds_in_milliseconds_not_seconds():
    frame = np.zeros((1242, 2208, 3), dtype=np.uint8)                   # frame HD2K 8,2 MB
    times = []
    for _ in range(5):
        start = time.perf_counter()
        build(frame, 'bgr8')
        times.append(time.perf_counter() - start)
    assert min(times) < 0.25, 'pembuatan pesan 8 MB %.0f ms: jalur lambat msg.data=bytes kembali? (seharusnya ~2 ms)' % (min(times) * 1000)
