"""capture_store: format identik plant_scan, penulisan atomik, manifes sha256, awan titik.  Citra sintetis kecil."""
import json
import os
import struct
from datetime import datetime

import cv2
import numpy as np
import pytest

from mrm1_mobile import capture_store as cs

H, W = 24, 32
K_FULL = [600.0, 0.0, 16.0, 0.0, 610.0, 12.0, 0.0, 0.0, 1.0]
INFO = cs.info_dict(W, H, K_FULL, 'plumb_bob', [0.1, 0.0, 0.0, 0.0, 0.0])


def _frame(seed=0):
    rng = np.random.default_rng(seed)
    rgb = rng.integers(0, 255, (H, W, 3), dtype=np.uint8)
    depth = rng.uniform(0.5, 3.0, (H, W)).astype(np.float32)
    depth[0:4, :] = np.nan                       # tidak valid
    depth[5, 5] = 0.05                           # terlalu dekat
    depth[6, 6] = 9.0                            # terlalu jauh
    return rgb, depth


def _write(tmp_path, **kw):
    rgb, depth = _frame()
    return cs.write_frame(str(tmp_path), kw.pop('mission', 'M1'), kw.pop('plant', 'GHB-R2-01'), rgb, depth, INFO, (1700000000, 5), 'camera_color_optical_frame',
                          scan_meta=kw.pop('meta', {'tilt_deg': 55}), depth_factor=kw.pop('factor', 2), now=kw.pop('now', datetime(2026, 11, 23, 10, 0, 0, 123000))), rgb, depth


def test_files_shapes_and_names(tmp_path):
    (folder, valid, total), rgb, depth = _write(tmp_path)
    assert os.path.basename(folder) == '20261123_100000_123' and folder.endswith('M1/GHB-R2-01/20261123_100000_123')
    assert sorted(os.listdir(folder)) == ['MANIFEST.json', 'camera_info.json', 'depth_m.npy', 'depth_mm.png', 'rgb.png', 'rgb_full.png', 'scan.json']
    assert cv2.imread(os.path.join(folder, 'rgb_full.png')).shape == (H, W, 3)
    assert cv2.imread(os.path.join(folder, 'rgb.png')).shape == (H // 2, W // 2, 3)          # selaras depth
    assert cv2.imread(os.path.join(folder, 'depth_mm.png'), cv2.IMREAD_UNCHANGED).shape == (H // 2, W // 2)
    assert np.load(os.path.join(folder, 'depth_m.npy')).shape == (H // 2, W // 2)
    assert total > 0 and valid > 0


def test_pixels_match_the_plant_scan_algorithm(tmp_path):
    (folder, valid, _), rgb, depth = _write(tmp_path)
    d = depth[::2, ::2]
    ok = np.isfinite(d) & (d > 0.2) & (d < 6.0)
    mm = cv2.imread(os.path.join(folder, 'depth_mm.png'), cv2.IMREAD_UNCHANGED)
    assert np.array_equal(mm, np.where(ok, np.clip(d * 1000.0, 0, 65535), 0).astype(np.uint16))
    m = np.load(os.path.join(folder, 'depth_m.npy'))
    assert np.array_equal(np.isnan(m), ~ok) and np.allclose(m[ok], d[ok])
    assert np.array_equal(cv2.imread(os.path.join(folder, 'rgb.png')), cv2.resize(rgb, (W // 2, H // 2), interpolation=cv2.INTER_AREA))
    assert valid == int(ok.sum())
    assert (mm[~ok] == 0).all()                                        # tidak valid = 0


def test_camera_info_scaling_and_metadata(tmp_path):
    (folder, _, _), _, _ = _write(tmp_path, factor=2, meta={'tilt_deg': 55, 'station': 'depan'})
    info = json.load(open(os.path.join(folder, 'camera_info.json')))
    assert info['rgb_full']['k'] == K_FULL and info['rgb_full']['width'] == W
    assert info['depth_and_rgb']['k'] == [300.0, 0.0, 8.0, 0.0, 305.0, 6.0, 0.0, 0.0, 1.0]
    assert (info['depth_and_rgb']['width'], info['depth_and_rgb']['height']) == (W // 2, H // 2)
    assert info['stamp'] == {'sec': 1700000000, 'nanosec': 5} and info['frame_id'] == 'camera_color_optical_frame' and info['depth_factor'] == 2
    scan = json.load(open(os.path.join(folder, 'scan.json')))
    assert scan['mission'] == 'M1' and scan['plant_id'] == 'GHB-R2-01' and scan['station'] == 'depan' and scan['tilt_deg'] == 55


def test_factor_one_keeps_full_resolution(tmp_path):
    (folder, _, _), _, _ = _write(tmp_path, factor=1)
    assert np.load(os.path.join(folder, 'depth_m.npy')).shape == (H, W)
    assert json.load(open(os.path.join(folder, 'camera_info.json')))['depth_and_rgb']['k'] == K_FULL


def test_manifest_detects_tampering_loss_and_truncation(tmp_path):
    (folder, _, _), _, _ = _write(tmp_path)
    assert cs.verify_manifest(folder) == []
    path = os.path.join(folder, 'depth_m.npy')
    data = bytearray(open(path, 'rb').read())
    data[-1] ^= 0xFF
    open(path, 'wb').write(bytes(data))
    assert any('depth_m.npy sha256' in p for p in cs.verify_manifest(folder))
    open(path, 'wb').write(bytes(data[:-10]))
    assert any('ukuran berbeda' in p for p in cs.verify_manifest(folder))
    os.remove(os.path.join(folder, 'rgb.png'))
    assert any('rgb.png hilang' in p for p in cs.verify_manifest(folder))
    os.remove(os.path.join(folder, 'MANIFEST.json'))
    assert cs.verify_manifest(folder) == ['MANIFEST.json tidak ada']


def test_write_is_atomic_failure_leaves_nothing_behind(tmp_path, monkeypatch):
    rgb, depth = _frame()
    real = cv2.imwrite
    calls = []

    def flaky(path, img, *a):
        calls.append(path)
        if path.endswith('depth_mm.png'):
            return False                                                 # disk penuh pada berkas ketiga
        return real(path, img, *a)
    monkeypatch.setattr(cs.cv2, 'imwrite', flaky)
    with pytest.raises(OSError):
        cs.write_frame(str(tmp_path), 'M1', 'P1', rgb, depth, INFO, (1, 2), 'f', now=datetime(2026, 1, 1))
    assert len(calls) == 3
    leftovers = [e for _, _, f in os.walk(tmp_path) for e in f] + [d for _, ds, _ in os.walk(tmp_path) for d in ds if d.startswith('.')]
    assert leftovers == []                                              # tidak ada frame final maupun .tmp
    assert cs.list_frames(str(tmp_path), 'M1') == []


def test_duplicate_timestamp_is_refused_not_overwritten(tmp_path):
    _write(tmp_path)
    rgb, depth = _frame(1)
    with pytest.raises(FileExistsError):
        cs.write_frame(str(tmp_path), 'M1', 'GHB-R2-01', rgb, depth, INFO, (1, 2), 'f', now=datetime(2026, 11, 23, 10, 0, 0, 123000))


@pytest.mark.parametrize('bad', ['../x', 'a/b', '', '.', '..', 'a b', 'x' * 80, 'a;b'])
def test_names_are_validated_against_path_traversal(tmp_path, bad):
    rgb, depth = _frame()
    with pytest.raises(ValueError):
        cs.write_frame(str(tmp_path), bad, 'P1', rgb, depth, INFO, (1, 2), 'f')
    with pytest.raises(ValueError):
        cs.write_frame(str(tmp_path), 'M1', bad, rgb, depth, INFO, (1, 2), 'f')
    assert os.listdir(tmp_path) == []


def test_list_frames_ignores_tmp_and_cleanup_removes_stale(tmp_path):
    (folder, _, _), _, _ = _write(tmp_path)
    stale = os.path.join(os.path.dirname(folder), '.20261123_110000_000.tmp')
    os.makedirs(stale)
    open(os.path.join(stale, 'rgb_full.png'), 'wb').write(b'setengah')
    assert [p for p, _ in cs.list_frames(str(tmp_path), 'M1')] == ['GHB-R2-01']
    assert cs.cleanup_stale_tmp(str(tmp_path), 'M1') == 1 and not os.path.exists(stale)
    assert os.path.isdir(folder)


def test_cloud_matches_plant_scan_formula_and_ply_is_valid(tmp_path):
    (folder, valid, _), rgb, depth = _write(tmp_path)
    n = cs.make_cloud(folder)
    assert n == valid
    raw = open(os.path.join(folder, 'cloud.ply'), 'rb').read()
    header, body = raw.split(b'end_header\n', 1)
    assert b'element vertex %d' % n in header and len(body) == n * 15
    d = depth[::2, ::2]
    ok = np.isfinite(d) & (d > 0.2) & (d < 6.0)
    v, u = np.nonzero(ok)
    z = d[v, u]
    fx, fy, cx, cy = 300.0, 305.0, 8.0, 6.0
    expected = np.stack([(u - cx) * z / fx, (v - cy) * z / fy, z], axis=1).astype(np.float32)
    first = struct.unpack('<fffBBB', body[:15])
    assert np.allclose(first[:3], expected[0], atol=1e-5)
    got = np.frombuffer(body, dtype=[('x', '<f4'), ('y', '<f4'), ('z', '<f4'), ('r', 'u1'), ('g', 'u1'), ('b', 'u1')])
    assert np.allclose(np.stack([got['x'], got['y'], got['z']], axis=1), expected, atol=1e-5)
    small = cv2.resize(rgb, (W // 2, H // 2), interpolation=cv2.INTER_AREA)
    assert (got['b'] == small[v, u, 0]).all() and (got['r'] == small[v, u, 2]).all()          # BGR -> RGB dalam PLY


def test_default_depth_factor_matches_the_real_mission_data():
    """Frame nyata lama: depth 552x311 dari 2208x1242 = faktor 4.  Bawaan harus sama agar pipeline analisis (disetel pada ukuran itu) tidak berubah."""
    assert cs.DEFAULT_DEPTH_FACTOR == 4
    rgb = np.zeros((1242, 2208, 3), np.uint8)
    depth = np.full((1242, 2208), 1.0, np.float32)
    arrays, _ = cs.build_arrays(rgb, depth)
    assert arrays['depth_mm'].shape == (311, 552) and arrays['rgb'].shape == (311, 552, 3)
