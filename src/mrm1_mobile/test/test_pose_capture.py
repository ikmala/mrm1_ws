"""pose_capture: perekam dan evaluator pasangan (lidar, pose) untuk kalibrasi pose_refine.  Rekaman sintetis dengan kebenaran dasar yang diketahui."""
import math

import numpy as np

from mrm1_mobile.pose_capture import (SettleDetector, evaluate_capture, load_capture, load_directory, save_capture, score_at, summarize)
from mrm1_mobile.pose_refine import MapGrid
from test_pose_refine import LASER, ROOM, _grid, _scan


# ----------------------------------------------------------------------------- SettleDetector
def _drive(det, steps):
    """steps: (durasi_s, linear, angular, x).  Kembalikan daftar waktu di mana True."""
    t, fired = 0.0, []
    for duration, v, w, x in steps:
        for _ in range(int(duration / 0.1)):
            t += 0.1
            if det.update(t, v, w, (x, 0.0)):
                fired.append(round(t, 1))
    return fired


def test_fires_once_after_settling():
    fired = _drive(SettleDetector(settle_s=3.0), [(2.0, 0.2, 0.0, 0.0), (6.0, 0.0, 0.0, 1.0)])
    assert len(fired) == 1 and 4.9 <= fired[0] <= 5.3          # 2 s gerak + 3 s diam


def test_does_not_fire_before_settle_time():
    assert _drive(SettleDetector(settle_s=3.0), [(2.0, 0.2, 0.0, 0.0), (2.5, 0.0, 0.0, 1.0)]) == []


def test_no_repeat_when_staying_in_same_place_then_fires_after_moving_away():
    det = SettleDetector(settle_s=1.0, min_move_m=0.30)
    fired = _drive(det, [(3.0, 0.0, 0.0, 0.0),            # diam di titik awal: 1 rekaman
                         (5.0, 0.0, 0.0, 0.0),            # tetap diam: tidak ada rekaman baru
                         (1.0, 0.2, 0.0, 0.1), (3.0, 0.0, 0.0, 0.15),    # gerak kecil (< 0,30 m): tidak ada rekaman
                         (1.0, 0.2, 0.0, 0.8), (3.0, 0.0, 0.0, 0.9)])     # pindah jauh: 1 rekaman lagi
    assert len(fired) == 2


def test_rotation_in_place_counts_as_moving():
    assert _drive(SettleDetector(settle_s=3.0), [(5.0, 0.0, 0.5, 0.0)]) == []


# ----------------------------------------------------------------------------- simpan dan muat
def _meta(scan):
    return dict(angle_min=scan.angle_min, angle_increment=scan.angle_increment, range_min=scan.range_min, range_max=scan.range_max)


def test_save_load_roundtrip(tmp_path):
    grid = _grid(**ROOM)
    scan = _scan(grid, (0.4, -0.5, 0.3))
    path = save_capture(str(tmp_path), 'GHB R2/01', [scan.ranges] * 5, _meta(scan), amcl=[0.4, -0.5, 0.3, 0.05, 2.0], odom=[1, 2, 3], truth=[0.41, -0.5, 0.3], map_yaml='/x.yaml')
    assert 'GHB_R2_01' in path                               # label dibersihkan untuk nama berkas
    cap = load_capture(path)
    assert cap.label == 'GHB R2/01' and cap.has_amcl and cap.has_truth and cap.map_yaml == '/x.yaml'
    assert np.allclose(cap.amcl, [0.4, -0.5, 0.3, 0.05, 2.0]) and len(cap.scan.ranges) == len(scan.ranges)
    assert len(load_directory(str(tmp_path))) == 1


def test_capture_without_amcl_is_marked_unusable(tmp_path):
    grid = _grid(**ROOM)
    scan = _scan(grid, (0.0, 0.0, 0.0))
    cap = load_capture(save_capture(str(tmp_path), 'x', [scan.ranges], _meta(scan)))
    assert not cap.has_amcl and not cap.has_truth
    assert evaluate_capture(cap, grid)['reference'] is None


# ----------------------------------------------------------------------------- evaluasi
def test_score_at_truth_is_high_and_at_wrong_pose_is_low():
    grid = _grid(**ROOM)
    truth = (0.4, -0.5, math.radians(20))
    scan = _scan(grid, truth)
    s_true, i_true, _ = score_at(grid, scan, truth, LASER)
    s_off, i_off, _ = score_at(grid, scan, (truth[0] + 1.0, truth[1] + 0.8, truth[2] + math.radians(40)), LASER)
    assert s_true > 0.9 and i_true > 0.9
    assert s_off < s_true - 0.2


def test_evaluate_prefers_truth_over_amcl_and_recovers(tmp_path):
    grid = _grid(**ROOM)
    truth = (0.4, -0.5, math.radians(20))
    scan = _scan(grid, truth)
    bad_amcl = [truth[0] + 0.4, truth[1] - 0.3, truth[2] + 0.2, 0.05, 2.0]          # AMCL meleset; truth dari meteran
    cap = load_capture(save_capture(str(tmp_path), 'stasiun', [scan.ranges] * 5, _meta(scan), amcl=bad_amcl, truth=list(truth)))
    r = evaluate_capture(cap, grid)
    assert r['reference'] == 'truth' and r['score_at_ref'] > 0.9
    assert all(x['err_xy'] < 0.06 for x in r['runs'])


def test_evaluate_uses_amcl_when_no_truth(tmp_path):
    grid = _grid(**ROOM)
    truth = (-1.0, 0.5, 0.0)
    scan = _scan(grid, truth)
    cap = load_capture(save_capture(str(tmp_path), 's', [scan.ranges] * 5, _meta(scan), amcl=[*truth, 0.05, 2.0]))
    assert evaluate_capture(cap, grid)['reference'] == 'amcl'


def test_summary_reports_gate_too_strict_when_real_scores_are_low(tmp_path):
    grid = _grid(**ROOM)
    other = _grid(width_m=10.0, height_m=8.0, origin=(-5.0, -4.0), boxes=[(1.5, 1.0, 2.5, 1.6), (-3.2, -1.2, -2.8, -0.8)])   # peta nyata sedikit beda dari dunia
    results = []
    for k, truth in enumerate([(0.4, -0.5, 0.3), (-1.0, 0.5, 1.0), (1.0, 1.5, -1.0)]):
        scan = _scan(grid, truth)                                      # dunia nyata punya satu kotak lagi yang tidak ada di peta
        cap = load_capture(save_capture(str(tmp_path), f's{k}', [scan.ranges] * 5, _meta(scan), amcl=[*truth, 0.05, 2.0]))
        results.append(evaluate_capture(cap, other))
    summary, text = summarize(results)
    assert summary['n_usable'] == 3
    assert summary['n_trusted'] == 3 and 'rekaman tepercaya: 3' in text and 'skor lidar-peta PADA pose rujukan' in text
    assert 'BELUM ADA rekomendasi' in text           # baru 3 rekaman (< 10): tidak boleh menyarankan mengubah gerbang


def test_summary_without_usable_captures():
    summary, text = summarize([dict(label='x', has_amcl=False)])
    assert summary['n_usable'] == 0 and 'Tidak ada rekaman' in text


def test_amcl_age_saved_loaded_and_stale_warned(tmp_path):
    grid = _grid(**ROOM)
    truth = (0.4, -0.5, 0.3)
    scan = _scan(grid, truth)
    fresh = load_capture(save_capture(str(tmp_path), 'baru', [scan.ranges] * 5, _meta(scan), amcl=[*truth, 0.05, 2.0], amcl_age_s=2.0))
    old = load_capture(save_capture(str(tmp_path), 'lama', [scan.ranges] * 5, _meta(scan), amcl=[*truth, 0.05, 2.0], amcl_age_s=6000.0))
    assert fresh.amcl_age_s == 2.0 and old.amcl_age_s == 6000.0
    summary, text = summarize([evaluate_capture(fresh, grid), evaluate_capture(old, grid)])
    assert summary['n_trusted'] == 1 and summary['n_excluded'] == 1 and 'DIKECUALIKAN' in text
    unknown = load_capture(save_capture(str(tmp_path), 'tak-tahu', [scan.ranges] * 5, _meta(scan), amcl=[*truth, 0.05, 2.0]))
    assert math.isnan(unknown.amcl_age_s)


def test_unconverged_or_stale_amcl_never_drives_gate_advice(tmp_path):
    """Regresi uji langsung: rekaman dengan AMCL belum konvergen/berumur tua memberi kesimpulan 'gerbang terlalu ketat' yang menyesatkan."""
    grid = _grid(**ROOM)
    other = _grid(width_m=10.0, height_m=8.0, origin=(-5.0, -4.0), boxes=[(-4.0, 2.0, -1.0, 3.0)])
    scan = _scan(other, (0.0, 0.0, 0.0))                              # pemindaian dari tempat lain: skor pasti rendah
    bad_sd = load_capture(save_capture(str(tmp_path), 'sd', [scan.ranges] * 5, _meta(scan), amcl=[0.0, 0.0, 0.0, 1.4, 73.0], amcl_age_s=1.0))
    stale = load_capture(save_capture(str(tmp_path), 'tua', [scan.ranges] * 5, _meta(scan), amcl=[0.0, 0.0, 0.0, 0.05, 2.0], amcl_age_s=6500.0))
    summary, text = summarize([evaluate_capture(bad_sd, grid), evaluate_capture(stale, grid)])
    assert summary['n_trusted'] == 0 and summary['n_excluded'] == 2
    assert 'TIDAK ada kesimpulan' in text and 'terlalu ketat' not in text and 'turunkan' not in text
