"""tools/pull_captures.py: tarik capture Jetson -> laptop dengan verifikasi.  Sumber LOKAL (rsync lokal) menggantikan Jetson."""
import importlib.util
import os
import shutil
from datetime import datetime, timedelta

import numpy as np
import pytest

from mrm1_mobile import capture_store as cs

SPEC = importlib.util.spec_from_file_location('pull_captures', os.path.expanduser('~/mrm1_ws/tools/pull_captures.py'))
pc = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(pc)

H, W = 24, 32
INFO = cs.info_dict(W, H, [600.0, 0, 16.0, 0, 610.0, 12.0, 0, 0, 1.0])


def _make_source(tmp_path, plants=('P1', 'P2'), frames=2):
    root = tmp_path / 'jetson'
    rng = np.random.default_rng(0)
    t0 = datetime(2026, 11, 23, 9, 0, 0)
    n = 0
    for plant in plants:
        for _ in range(frames):
            rgb = rng.integers(0, 255, (H, W, 3), dtype=np.uint8)
            depth = rng.uniform(0.5, 3.0, (H, W)).astype(np.float32)
            cs.write_frame(str(root), 'M1', plant, rgb, depth, INFO, (1, 2), 'f', {'station': 's'}, now=t0 + timedelta(seconds=n))
            n += 1
    return str(root)


def test_remote_detection():
    assert pc.is_remote('mrm1@100.124.25.87:~/mrm1_data/captures') and pc.is_remote('host:/data')
    assert not pc.is_remote('/tmp/x') and not pc.is_remote('/home/ais/mrm1_data')


def test_pull_verifies_makes_clouds_writes_report_and_is_idempotent(tmp_path):
    src, dest = _make_source(tmp_path), str(tmp_path / 'laptop')
    r = pc.pull('M1', src, dest)
    assert r['ok'] and r['frames'] == 4 and r['frames_ok'] == 4 and r['refetched'] == 0 and r['clouds_made'] == 4 and r['bytes'] > 0
    assert os.path.isfile(os.path.join(dest, 'M1', 'TRANSFER.json'))
    for _, folder in cs.list_frames(dest, 'M1'):
        assert cs.verify_manifest(folder) == [] and os.path.isfile(os.path.join(folder, 'cloud.ply'))     # cloud.ply bukan bagian manifes
    again = pc.pull('M1', src, dest)
    assert again['ok'] and again['bytes'] == 0 and again['clouds_made'] == 0                              # tidak memindah ulang


def test_truncated_local_file_is_repaired_by_rsync_itself(tmp_path):
    src, dest = _make_source(tmp_path), str(tmp_path / 'laptop')
    pc.pull('M1', src, dest)
    _, folder = cs.list_frames(dest, 'M1')[0]
    victim = os.path.join(folder, 'depth_m.npy')
    open(victim, 'wb').write(open(victim, 'rb').read()[:-100])                                             # transfer terputus di tengah (ukuran berbeda)
    assert cs.verify_manifest(folder)
    r = pc.pull('M1', src, dest)
    assert r['ok'] and cs.verify_manifest(folder) == []


def test_silent_corruption_rsync_cannot_see_is_caught_by_sha256_and_refetched(tmp_path):
    src, dest = _make_source(tmp_path), str(tmp_path / 'laptop')
    pc.pull('M1', src, dest)
    _, folder = cs.list_frames(dest, 'M1')[0]
    victim = os.path.join(folder, 'rgb_full.png')
    stat = os.stat(victim)
    data = bytearray(open(victim, 'rb').read())
    data[len(data) // 2] ^= 0x55                                                                           # satu bit berubah, ukuran dan waktu ubah sama
    open(victim, 'wb').write(bytes(data))
    os.utime(victim, (stat.st_atime, stat.st_mtime))
    assert cs.verify_manifest(folder)                                                                      # sha256 menangkapnya
    r = pc.pull('M1', src, dest)
    assert r['ok'] and r['refetched'] == 1 and cs.verify_manifest(folder) == []


def test_corrupt_source_is_reported_not_silently_accepted(tmp_path):
    src, dest = _make_source(tmp_path), str(tmp_path / 'laptop')
    plant, folder = cs.list_frames(src, 'M1')[1]
    victim = os.path.join(folder, 'rgb_full.png')
    data = bytearray(open(victim, 'rb').read())
    data[-5] ^= 0xFF                                                                                       # korupsi di sumber (disk Jetson rusak)
    open(victim, 'wb').write(bytes(data))
    r = pc.pull('M1', src, dest)
    assert not r['ok'] and len(r['unrecoverable']) == 1 and any('rgb_full.png' in p for p in r['unrecoverable'][0]['problems'])
    assert r['frames_ok'] == 3


def test_half_written_tmp_frames_on_source_are_not_transferred(tmp_path):
    src, dest = _make_source(tmp_path), str(tmp_path / 'laptop')
    stale = os.path.join(src, 'M1', 'P1', '.20261123_235959_000.tmp')
    os.makedirs(stale)
    open(os.path.join(stale, 'rgb_full.png'), 'wb').write(b'setengah')
    r = pc.pull('M1', src, dest)
    assert r['ok'] and r['frames'] == 4
    assert not [e for _, ds, _ in os.walk(dest) for e in ds if e.endswith('.tmp')]


def test_pull_alone_never_deletes_the_source(tmp_path):
    src, dest = _make_source(tmp_path), str(tmp_path / 'laptop')
    before = sorted(f for _, f in cs.list_frames(src, 'M1'))
    pc.pull('M1', src, dest)
    assert sorted(f for _, f in cs.list_frames(src, 'M1')) == before


def test_purge_removes_only_verified_frames_and_refuses_when_any_is_bad(tmp_path):
    src, dest = _make_source(tmp_path), str(tmp_path / 'laptop')
    r = pc.pull('M1', src, dest)
    removed, err = pc.purge_remote('M1', src, dest, r)
    assert err is None and removed == 4 and cs.list_frames(src, 'M1') == []
    assert len(cs.list_frames(dest, 'M1')) == 4                                                            # salinan laptop utuh

    src2, dest2 = _make_source(tmp_path / 'b'), str(tmp_path / 'b' / 'laptop')
    _, folder = cs.list_frames(src2, 'M1')[0]
    victim = os.path.join(folder, 'depth_mm.png')
    open(victim, 'ab').write(b'x')                                                                         # sumber rusak -> tidak terverifikasi
    r2 = pc.pull('M1', src2, dest2)
    removed2, err2 = pc.purge_remote('M1', src2, dest2, r2)
    assert removed2 == 0 and err2 and len(cs.list_frames(src2, 'M1')) == 4                                 # TIDAK ADA yang dihapus


@pytest.mark.parametrize('bad', ['../x', 'a/b', '', 'a b'])
def test_invalid_mission_name_rejected(tmp_path, bad):
    with pytest.raises(ValueError):
        pc.pull(bad, str(tmp_path), str(tmp_path / 'd'))


def test_missing_source_reports_failure(tmp_path):
    r = pc.pull('M1', str(tmp_path / 'tidak_ada'), str(tmp_path / 'laptop'))
    assert not r['ok'] and 'rsync' in r['error']


def test_remote_quote_keeps_tilde_expansion_and_blocks_injection():
    assert pc._remote_quote('~/mrm1_data/captures/M1/P1/f') == "~/mrm1_data/captures/M1/P1/f"
    quoted = pc._remote_quote('~/x; rm -rf /')
    assert quoted.startswith('~/') and "'x; rm -rf /'" in quoted
