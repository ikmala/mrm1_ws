"""Perekaman dan evaluasi pasangan (pemindaian lidar, pose AMCL) NYATA untuk mengkalibrasi `pose_refine`.  Modul murni (numpy), tanpa ROS.

Tujuan: gerbang keyakinan `pose_refine` dikalibrasi di simulasi.  Di robot nyata skor lidar-peta berbeda; modul ini mengumpulkan datanya di misi nyata.

PENTING (batas klaim): pose AMCL BUKAN kebenaran dasar.  Kecocokan `pose_refine` dengan AMCL adalah bukti pendukung dua penaksir yang tidak sepenuhnya independen.
Kebenaran dasar sungguhan hanya dari pengukuran manual (meteran) yang boleh diisi di kolom `truth` (x, y, yaw di bingkai peta).

Format satu rekaman: berkas .npz berisi
    scans [K, N] jarak (inf = tak valid), angle_min, angle_increment, range_min, range_max,
    amcl [x, y, yaw, sd_xy, sd_yaw_deg] (NaN bila tidak ada), odom [x, y, yaw], truth [x, y, yaw] (NaN bila tidak ada),
    t_wall (waktu dinding), label (str), map_yaml (str), source (str)
"""
from __future__ import annotations

import glob
import json
import math
import os
import time
from dataclasses import dataclass

import numpy as np

from mrm1_mobile.pose_refine import MapGrid, Scan, median_scan, refine, usable_beams

NAN3 = [math.nan] * 3


class SettleDetector:
    """Mendeteksi robot BERHENTI: diam >= settle_s dan sudah berpindah >= min_move_m dari pengambilan sebelumnya (atau belum pernah mengambil)."""

    def __init__(self, speed_eps=0.02, ang_eps=0.05, settle_s=3.0, min_move_m=0.30):
        self.speed_eps, self.ang_eps, self.settle_s, self.min_move_m = speed_eps, ang_eps, settle_s, min_move_m
        self._still_since = None
        self._last_xy = None
        self._armed = True

    def update(self, t, linear, angular, xy):
        """Kembalikan True SEKALI per berhenti yang memenuhi syarat."""
        moving = abs(linear) > self.speed_eps or abs(angular) > self.ang_eps
        if moving:
            self._still_since = None
            self._armed = True
            return False
        if self._still_since is None:
            self._still_since = t
        if not self._armed or t - self._still_since < self.settle_s:
            return False
        if self._last_xy is not None and math.hypot(xy[0] - self._last_xy[0], xy[1] - self._last_xy[1]) < self.min_move_m:
            self._armed = False                  # diam di tempat yang sama: jangan ambil ulang sampai bergerak lagi
            return False
        self._last_xy = (xy[0], xy[1])
        self._armed = False
        return True


def save_capture(directory, label, scans, meta, amcl=None, odom=None, truth=None, map_yaml='', source='real', amcl_age_s=None):
    """Simpan satu rekaman; kembalikan jalur berkas.  `scans`: daftar array jarak; `meta`: dict angle_min/angle_increment/range_min/range_max."""
    os.makedirs(directory, exist_ok=True)
    stamp = time.strftime('%Y%m%d_%H%M%S')
    safe = ''.join(c if (c.isalnum() or c in '-_') else '_' for c in (label or 'tanpa-label'))
    path = os.path.join(directory, f'{stamp}_{safe}.npz')
    n = 1
    while os.path.exists(path):
        n += 1
        path = os.path.join(directory, f'{stamp}_{safe}_{n}.npz')
    np.savez_compressed(
        path, scans=np.array([np.asarray(s, dtype=np.float32) for s in scans]), angle_min=meta['angle_min'], angle_increment=meta['angle_increment'],
        range_min=meta['range_min'], range_max=meta['range_max'],
        amcl=np.array(amcl if amcl is not None else [math.nan] * 5, dtype=float), odom=np.array(odom if odom is not None else NAN3, dtype=float),
        truth=np.array(truth if truth is not None else NAN3, dtype=float), amcl_age_s=float('nan') if amcl_age_s is None else float(amcl_age_s), t_wall=time.time(), label=str(label), map_yaml=str(map_yaml), source=str(source))
    return path


@dataclass
class Capture:
    path: str
    label: str
    scan: Scan
    amcl: np.ndarray
    odom: np.ndarray
    truth: np.ndarray
    map_yaml: str
    source: str
    amcl_age_s: float = math.nan      # umur pose AMCL (detik) terhadap pemindaian; NaN bila tidak diketahui (berkas lama)

    @property
    def has_amcl(self):
        return bool(np.all(np.isfinite(self.amcl[:3])))

    @property
    def has_truth(self):
        return bool(np.all(np.isfinite(self.truth)))


def load_capture(path):
    with np.load(path, allow_pickle=False) as data:
        scans = [Scan(np.asarray(row, dtype=float), float(data['angle_min']), float(data['angle_increment']), float(data['range_min']), float(data['range_max']))
                 for row in data['scans']]
        age = float(data['amcl_age_s']) if 'amcl_age_s' in data.files else math.nan
        return Capture(path, str(data['label']), median_scan(scans), data['amcl'], data['odom'], data['truth'], str(data['map_yaml']), str(data['source']), age)


def load_directory(directory):
    return [load_capture(p) for p in sorted(glob.glob(os.path.join(directory, '**', '*.npz'), recursive=True))]


def score_at(grid: MapGrid, scan: Scan, pose, laser_offset=(0.11, 0.0), sigma=0.10, inlier_m=0.15, max_beams=360):
    """Skor kemiripan dan fraksi inlier pada SATU pose tanpa pencarian (sama dengan yang dipakai gerbang pose_refine)."""
    ranges, angles = usable_beams(scan)
    if len(ranges) < 60:
        return math.nan, math.nan, len(ranges)
    if len(ranges) > max_beams:
        idx = np.linspace(0, len(ranges) - 1, max_beams).astype(int)
        ranges, angles = ranges[idx], angles[idx]
    bx = ranges * np.cos(angles) + laser_offset[0]
    by = ranges * np.sin(angles) + laser_offset[1]
    c, s = math.cos(pose[2]), math.sin(pose[2])
    d = grid.distance_at(pose[0] + c * bx - s * by, pose[1] + s * bx + c * by)
    return float(np.mean(0.9 * np.exp(-0.5 * (d / sigma) ** 2) + 0.1)), float(np.mean(d <= inlier_m)), len(ranges)


def _wrap_deg(rad):
    return math.degrees(math.remainder(rad, 2 * math.pi))


PERTURBATIONS = ((0.30, 0.0, 0.0), (-0.20, 0.25, math.radians(12)), (0.0, -0.30, math.radians(-15)), (0.15, 0.15, math.radians(-10)))


def evaluate_capture(cap: Capture, grid: MapGrid, laser_offset=(0.11, 0.0), **gate):
    """Evaluasi satu rekaman.  Rujukan = `truth` bila ada, kalau tidak pose AMCL (proxy, bukan kebenaran)."""
    out = dict(label=cap.label, path=os.path.basename(cap.path), has_amcl=cap.has_amcl, has_truth=cap.has_truth)
    ref = cap.truth if cap.has_truth else (cap.amcl[:3] if cap.has_amcl else None)
    out['reference'] = 'truth' if cap.has_truth else ('amcl' if cap.has_amcl else None)
    if ref is None:
        return out
    out['amcl_sd_xy'] = float(cap.amcl[3]) if np.isfinite(cap.amcl[3]) else None
    out['amcl_age_s'] = None if not math.isfinite(cap.amcl_age_s) else cap.amcl_age_s
    s, i, beams = score_at(grid, cap.scan, ref, laser_offset)
    out.update(score_at_ref=s, inlier_at_ref=i, beams=beams)
    runs = []
    for dx, dy, dyaw in PERTURBATIONS:
        res = refine(grid, cap.scan, (ref[0] + dx, ref[1] + dy, ref[2] + dyaw), laser_offset=laser_offset, **gate)
        err = math.hypot(res.x - ref[0], res.y - ref[1])
        runs.append(dict(err_xy=err, err_yaw=abs(_wrap_deg(res.yaw - ref[2])), score=res.score, inlier=res.inlier_fraction,
                         ambiguity=res.ambiguity, verdict=res.verdict))
    out['runs'] = runs
    return out


MIN_TRUSTED_FOR_ADVICE = 10          # di bawah ini tidak ada rekomendasi tentang gerbang
AMCL_TRUST_SD_M = 0.30
AMCL_TRUST_AGE_S = 60.0


def untrusted_reason(r):
    """Alasan rujukan sebuah hasil TIDAK bisa dipercaya untuk kalibrasi, atau None bila bisa.  truth (meteran) selalu dipercaya."""
    if r.get('reference') == 'truth':
        return None
    sd, age = r.get('amcl_sd_xy'), r.get('amcl_age_s')
    if sd is None:
        return 'sebaran AMCL tidak diketahui'
    if sd > AMCL_TRUST_SD_M:
        return 'AMCL belum konvergen (sd %.2f m > %.2f m)' % (sd, AMCL_TRUST_SD_M)
    if age is not None and age > AMCL_TRUST_AGE_S:
        return 'pose AMCL berumur %.0f s > %.0f s' % (age, AMCL_TRUST_AGE_S)
    return None


def summarize(results):
    """Ringkasan lintas rekaman untuk kalibrasi gerbang, HANYA dari rujukan yang tepercaya.  Mengembalikan (dict, teks)."""
    usable = [r for r in results if r.get('score_at_ref') is not None and math.isfinite(r['score_at_ref'])]
    trusted = [r for r in usable if untrusted_reason(r) is None]
    excluded = [(r, untrusted_reason(r)) for r in usable if untrusted_reason(r) is not None]
    summary = dict(n_total=len(results), n_usable=len(usable), n_trusted=len(trusted), n_excluded=len(excluded))
    lines = []
    if not usable:
        return summary, 'Tidak ada rekaman yang bisa dievaluasi (butuh pose AMCL atau truth).'
    if excluded:
        reasons = {}
        for _, why in excluded:
            key = why.split(' (')[0].split(' ')[0:3]
            reasons[' '.join(key)] = reasons.get(' '.join(key), 0) + 1
        lines.append(f'{len(excluded)} rekaman DIKECUALIKAN dari kalibrasi karena rujukannya tidak tepercaya: ' + '; '.join(f'{k} x{v}' for k, v in reasons.items()))
    if not trusted:
        lines.append('Belum ada rekaman dengan rujukan tepercaya; TIDAK ada kesimpulan tentang gerbang.')
        return summary, '\n'.join(lines)
    scores = np.array([r['score_at_ref'] for r in trusted])
    inliers = np.array([r['inlier_at_ref'] for r in trusted])
    runs = [x for r in trusted for x in r['runs']]
    good = [x for x in runs if x['err_xy'] < 0.15 and x['err_yaw'] < 4.0]
    ok_runs = [x for x in runs if x['verdict'] == 'ok']
    dangerous = [x for x in ok_runs if x['err_xy'] >= 0.20 or x['err_yaw'] >= 5.0]
    from_truth = sum(1 for r in trusted if r['reference'] == 'truth')
    summary.update(score_p5=float(np.percentile(scores, 5)), score_median=float(np.median(scores)), score_min=float(scores.min()),
                   inlier_p5=float(np.percentile(inliers, 5)), runs=len(runs), runs_recovered=len(good), runs_ok=len(ok_runs), ok_but_wrong=len(dangerous))
    lines.append(f'rekaman tepercaya: {len(trusted)} dari {len(results)} (rujukan truth: {from_truth}, rujukan AMCL konvergen dan segar: {len(trusted) - from_truth})')
    lines.append(f'skor lidar-peta PADA pose rujukan: min {scores.min():.3f}, p5 {np.percentile(scores, 5):.3f}, median {np.median(scores):.3f} (simulasi: min 0.872, median 0.962)')
    lines.append(f'fraksi inlier pada pose rujukan: p5 {np.percentile(inliers, 5):.2f}, median {np.median(inliers):.2f}')
    lines.append(f'pencarian dari 4 klik meleset per rekaman: pulih ke rujukan {len(good)}/{len(runs)}; verdict ok {len(ok_runs)}; ok TAPI salah {len(dangerous)}')
    below = int(np.sum(scores < 0.85))
    if len(trusted) < MIN_TRUSTED_FOR_ADVICE:
        lines.append(f'{below}/{len(trusted)} di bawah gerbang 0.85. Rekaman tepercaya baru {len(trusted)} (< {MIN_TRUSTED_FOR_ADVICE}): BELUM ADA rekomendasi tentang gerbang.')
    else:
        lines.append(f'rekaman yang skornya di bawah gerbang 0.85 PADA pose rujukan: {below}/{len(trusted)} -> '
                     + ('gerbang simulasi tampaknya terlalu ketat untuk data nyata; turunkan HANYA setelah memeriksa bahwa pose yang lolos tetap akurat (ok TAPI salah = 0)'
                        if below > 0.1 * len(trusted) else 'gerbang simulasi masih wajar untuk data ini'))
    return summary, '\n'.join(lines)


def main(argv=None):
    import argparse
    ap = argparse.ArgumentParser(description='Evaluasi rekaman pasangan (lidar, pose) nyata terhadap peta dengan pose_refine.')
    ap.add_argument('directory')
    ap.add_argument('--map', default='')
    ap.add_argument('--json', default='')
    args = ap.parse_args(argv)
    caps = load_directory(args.directory)
    if not caps:
        print('tidak ada rekaman .npz di', args.directory)
        return 1
    grids = {}
    results = []
    for cap in caps:
        yaml_path = args.map or cap.map_yaml
        if yaml_path not in grids:
            grids[yaml_path] = MapGrid.load(yaml_path)
        results.append(evaluate_capture(cap, grids[yaml_path]))
    for r in results:
        if r.get('score_at_ref') is None:
            print(f"{r['label']:20s} {r['path']}: tanpa rujukan")
            continue
        worst = max((x['err_xy'] for x in r['runs']), default=math.nan)
        print(f"{r['label']:20s} skor@ref={r['score_at_ref']:.3f} inlier={r['inlier_at_ref']:.2f} rujukan={r['reference']:5s} galat-terburuk-pencarian={worst:.2f} m "
              f"verdict={[x['verdict'] for x in r['runs']]}")
    summary, text = summarize(results)
    print('\n' + text)
    if args.json:
        json.dump(dict(summary=summary, results=results), open(args.json, 'w'), indent=1)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
