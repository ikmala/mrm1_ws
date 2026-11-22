"""Penyempurnaan pose awal dengan pencocokan lidar ke peta (likelihood field).  Modul murni (numpy/scipy), tanpa ROS.

Dipakai prosedur pose awal (docs/saluran_perintah_terjaga.md, bagian pose awal): operator menunjuk pose kira-kira di peta, modul ini mencari pose terbaik
di sekitarnya dan MENGUKUR keyakinannya.  Hasilnya hanyalah usulan untuk dikonfirmasi operator; modul ini tidak menggerakkan apa pun.

Keluaran penting selain pose: `ambiguity` (skor puncak ke-2 yang berjarak cukup jauh dibanding puncak terbaik).  Lorong antar-baris yang panjang dan seragam
membuat posisi sepanjang lorong sulit ditentukan; ambiguitas tinggi berarti "jangan percaya pose ini, minta operator memeriksa".
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np
from scipy import ndimage


@dataclass
class MapGrid:
    occupied: np.ndarray          # bool [baris (atas=0), kolom]
    resolution: float
    origin: tuple                 # (x, y) sudut kiri-bawah peta di dunia
    dist: np.ndarray = field(repr=False, default=None)   # jarak (m) ke sel terisi terdekat
    known_free: np.ndarray = field(repr=False, default=None)  # True hanya untuk sel yang DIKETAHUI bebas (bukan 'tidak dikenal'); None bila peta tak membedakan

    @classmethod
    def from_occupied(cls, occupied, resolution, origin):
        grid = cls(np.asarray(occupied, dtype=bool), float(resolution), (float(origin[0]), float(origin[1])))
        grid.dist = ndimage.distance_transform_edt(~grid.occupied) * grid.resolution
        return grid

    @classmethod
    def load(cls, yaml_path):
        import os
        import yaml
        from PIL import Image
        with open(yaml_path) as handle:
            meta = yaml.safe_load(handle)
        image_path = meta['image'] if os.path.isabs(meta['image']) else os.path.join(os.path.dirname(yaml_path), meta['image'])
        pixels = np.asarray(Image.open(image_path).convert('L'), dtype=float)
        probability = pixels / 255.0 if meta.get('negate', 0) else (255.0 - pixels) / 255.0
        grid = cls.from_occupied(probability > float(meta.get('occupied_thresh', 0.65)), meta['resolution'], meta['origin'][:2])
        grid.known_free = probability < float(meta.get('free_thresh', 0.25))        # sel abu-abu (tidak dikenal) BUKAN bebas
        return grid

    def is_known_free(self, x, y):
        """True bila (x, y) berada di sel yang diketahui bebas.  Tanpa informasi 'dikenal' (peta sintetis) dianggap bebas selama tidak terisi."""
        col = int(round((x - self.origin[0]) / self.resolution))
        row = int(round((self.occupied.shape[0] - 1) - (y - self.origin[1]) / self.resolution))
        if not (0 <= row < self.occupied.shape[0] and 0 <= col < self.occupied.shape[1]):
            return False
        if self.occupied[row, col]:
            return False
        return True if self.known_free is None else bool(self.known_free[row, col])

    def distance_at(self, x, y):
        """Jarak ke dinding terdekat di titik dunia (x, y), interpolasi bilinear; di luar peta dianggap jauh (3 m)."""
        x, y = np.broadcast_arrays(np.asarray(x, dtype=float), np.asarray(y, dtype=float))
        shape = x.shape
        col = (x.reshape(-1) - self.origin[0]) / self.resolution
        row = (self.occupied.shape[0] - 1) - (y.reshape(-1) - self.origin[1]) / self.resolution
        out = ndimage.map_coordinates(self.dist, [row, col], order=1, mode='nearest', cval=3.0)
        return out.reshape(shape) if shape else float(out[0])


@dataclass
class Scan:
    ranges: np.ndarray
    angle_min: float
    angle_increment: float
    range_min: float
    range_max: float


@dataclass
class RefineResult:
    x: float
    y: float
    yaw: float
    score: float                # rata-rata kemiripan 0..1 pada pose terbaik
    inlier_fraction: float      # bagian berkas yang jatuh <= inlier_m dari dinding
    ambiguity: float            # (puncak lokal ke-2 - median skor) / (puncak terbaik - median); 0..1, mendekati 1 = ambigu
    sd_xy: float                # sebaran kandidat bagus (m)
    sd_yaw_deg: float
    beams_used: int
    verdict: str                # 'ok' | 'ambigu' | 'cocok-buruk' | 'berkas-sedikit'
    reasons: list = field(default_factory=list)


# Gerbang keyakinan, dikalibrasi pada 119 pose simulasi (docs/saluran_perintah_terjaga.md, bagian pose awal): 0 hasil berbahaya (galat >= 0,20 m atau >= 5 derajat)
# lolos, 9% alarm palsu pada uji beban, 60/60 lolos pada pemakaian normal.  Di SIMULASI peta cocok sempurna dengan dunia; di robot nyata skor akan lebih rendah,
# jadi nilai ini WAJIB dikalibrasi ulang dengan pasangan (pemindaian, pose) nyata sebelum dipercaya.
SCORE_MIN = 0.85
INLIER_MIN = 0.85
AMBIGUITY_LIMIT = 0.90


def usable_beams(scan: Scan, min_beams_range=0.15):
    ranges = np.asarray(scan.ranges, dtype=float)
    angles = scan.angle_min + np.arange(len(ranges)) * scan.angle_increment
    keep = np.isfinite(ranges) & (ranges > max(scan.range_min, min_beams_range)) & (ranges < scan.range_max * 0.98)
    return ranges[keep], angles[keep]


def _score_grid(grid, bx, by, xs, ys, yaws, sigma):
    """Skor untuk semua kombinasi (yaw, x, y).  bx, by: ujung berkas di bingkai badan robot."""
    cos, sin = np.cos(yaws)[:, None], np.sin(yaws)[:, None]
    rx = cos * bx[None, :] - sin * by[None, :]          # [yaw, berkas]
    ry = sin * bx[None, :] + cos * by[None, :]
    wx = xs[None, :, None, None] + rx[:, None, None, :]  # [yaw, x, y, berkas]
    wy = ys[None, None, :, None] + ry[:, None, None, :]
    wx, wy = np.broadcast_arrays(wx, wy)
    d = grid.distance_at(wx, wy)
    return (0.9 * np.exp(-0.5 * (d / sigma) ** 2) + 0.1).mean(axis=-1)    # [yaw, x, y]


def refine(grid: MapGrid, scan: Scan, nominal, laser_offset=(0.11, 0.0), window=(0.5, 0.5, math.radians(30)),
           sigma=0.10, inlier_m=0.15, exclusion=(0.30, math.radians(12)), max_beams=360,
           score_min=SCORE_MIN, inlier_min=INLIER_MIN, ambiguity_limit=AMBIGUITY_LIMIT):
    """Cari pose terbaik di sekitar `nominal` = (x, y, yaw).  `laser_offset` = posisi lidar di bingkai badan (yaw lidar dianggap 0)."""
    ranges, angles = usable_beams(scan)
    if len(ranges) < 60:
        return RefineResult(*nominal, 0.0, 0.0, 1.0, math.inf, math.inf, len(ranges), 'berkas-sedikit', ['berkas lidar valid < 60'])
    if len(ranges) > max_beams:                                   # sub-sampel merata agar cepat
        idx = np.linspace(0, len(ranges) - 1, max_beams).astype(int)
        ranges, angles = ranges[idx], angles[idx]
    bx = ranges * np.cos(angles) + laser_offset[0]
    by = ranges * np.sin(angles) + laser_offset[1]
    nx, ny, nyaw = nominal

    # kasar: langkah 5 cm dan 2 derajat
    xs = nx + np.arange(-window[0], window[0] + 1e-9, 0.05)
    ys = ny + np.arange(-window[1], window[1] + 1e-9, 0.05)
    yaws = nyaw + np.radians(np.arange(-math.degrees(window[2]), math.degrees(window[2]) + 1e-9, 2.0))
    coarse = _score_grid(grid, bx, by, xs, ys, yaws, sigma)
    iy, ix, iz = np.unravel_index(np.argmax(coarse), coarse.shape)
    best_coarse = coarse[iy, ix, iz]

    # ambiguitas: puncak LOKAL lain (bukan bahu puncak utama) di luar zona eksklusi, relatif terhadap median skor lanskap
    dxy = np.hypot(xs[None, :, None] - xs[ix], ys[None, None, :] - ys[iz])
    dyaw = np.abs(yaws[:, None, None] - yaws[iy])
    outside = (dxy > exclusion[0]) | (dyaw > exclusion[1])
    local_max = coarse >= ndimage.maximum_filter(coarse, size=3, mode='nearest') - 1e-12     # plateau dihitung sebagai puncak
    candidates = local_max & outside
    floor = float(np.median(coarse))
    second = float(np.max(np.where(candidates, coarse, floor))) if candidates.any() else floor
    ambiguity = float(np.clip((second - floor) / max(best_coarse - floor, 1e-9), 0.0, 1.0))

    # sebaran kandidat yang hampir sama bagusnya (di dalam zona eksklusi) -> ukuran ketidakpastian
    good = (coarse >= best_coarse - 0.02) & ~outside
    gx = np.broadcast_to(xs[None, :, None], coarse.shape)[good]
    gy = np.broadcast_to(ys[None, None, :], coarse.shape)[good]
    gyaw = np.broadcast_to(yaws[:, None, None], coarse.shape)[good]
    sd_xy = float(math.sqrt(max(np.var(gx) + np.var(gy), 0.0))) if len(gx) > 1 else 0.0
    sd_yaw = float(math.degrees(np.std(gyaw))) if len(gyaw) > 1 else 0.0

    # halus: langkah 1 cm dan 0,5 derajat di sekitar puncak kasar
    fxs = xs[ix] + np.arange(-0.06, 0.06 + 1e-9, 0.01)
    fys = ys[iz] + np.arange(-0.06, 0.06 + 1e-9, 0.01)
    fyaws = yaws[iy] + np.radians(np.arange(-2.0, 2.0 + 1e-9, 0.5))
    fine = _score_grid(grid, bx, by, fxs, fys, fyaws, sigma)
    fy, fx, fz = np.unravel_index(np.argmax(fine), fine.shape)
    best = (float(fxs[fx]), float(fys[fz]), float(fyaws[fy]))

    cos, sin = math.cos(best[2]), math.sin(best[2])
    wx = best[0] + cos * bx - sin * by
    wy = best[1] + sin * bx + cos * by
    inlier = float(np.mean(grid.distance_at(wx, wy) <= inlier_m))
    score = float(fine[fy, fx, fz])

    reasons, verdict = [], 'ok'
    if score < score_min or inlier < inlier_min:
        verdict = 'cocok-buruk'
        reasons.append('kecocokan lidar-peta kurang (skor %.2f < %.2f atau %.0f%% berkas dekat dinding < %.0f%%)'
                       % (score, score_min, 100 * inlier, 100 * inlier_min))
    if ambiguity > ambiguity_limit:
        verdict = 'ambigu' if verdict == 'ok' else verdict
        reasons.append('ada puncak lain yang hampir sama bagusnya (ambiguitas %.2f)' % ambiguity)
    return RefineResult(best[0], best[1], best[2], score, inlier, float(ambiguity), sd_xy, sd_yaw, len(ranges), verdict, reasons)


def median_scan(scans):
    """Gabungkan beberapa pemindaian (daftar Scan identik geometrinya) dengan median per berkas; berkas tak valid diabaikan."""
    stack = np.array([np.where(np.isfinite(s.ranges), s.ranges, np.nan) for s in scans], dtype=float)
    import warnings
    with warnings.catch_warnings():
        warnings.simplefilter('ignore', category=RuntimeWarning)     # berkas yang tak valid di semua pemindaian -> NaN -> inf, memang diharapkan
        merged = np.nanmedian(stack, axis=0)
    merged = np.where(np.isfinite(merged), merged, np.inf)
    first = scans[0]
    return Scan(merged, first.angle_min, first.angle_increment, first.range_min, first.range_max)
