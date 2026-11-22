"""pose_refine: pencocokan lidar ke peta untuk pose awal.  Peta dan pemindaian sintetis (ray casting) dengan kebenaran dasar yang diketahui."""
import math

import numpy as np
import pytest

from mrm1_mobile.pose_refine import MapGrid, Scan, median_scan, refine

RES = 0.05
LASER = (0.11, 0.0)


def _grid(width_m, height_m, origin, boxes=()):
    w, h = int(width_m / RES), int(height_m / RES)
    occ = np.zeros((h, w), dtype=bool)
    occ[:2, :] = occ[-2:, :] = occ[:, :2] = occ[:, -2:] = True          # dinding tebal 10 cm

    def add(x0, y0, x1, y1):                                            # kotak di koordinat dunia
        c0, c1 = int((x0 - origin[0]) / RES), int((x1 - origin[0]) / RES)
        r1, r0 = h - 1 - int((y0 - origin[1]) / RES), h - 1 - int((y1 - origin[1]) / RES)
        occ[r0:r1 + 1, c0:c1 + 1] = True
    for box in boxes:
        add(*box)
    return MapGrid.from_occupied(occ, RES, origin)


def _scan(grid, pose, n=540, fov=math.radians(270), rmax=12.0, noise=0.01, seed=0):
    rng = np.random.default_rng(seed)
    x, y, yaw = pose
    angles = -fov / 2 + np.arange(n) * fov / (n - 1)
    ox, oy = x + math.cos(yaw) * LASER[0], y + math.sin(yaw) * LASER[0]
    ranges = np.full(n, np.inf)
    steps = np.arange(0.12, rmax, 0.02)
    for i, a in enumerate(angles):
        px, py = ox + steps * math.cos(yaw + a), oy + steps * math.sin(yaw + a)
        col = ((px - grid.origin[0]) / RES).astype(int)
        row = (grid.occupied.shape[0] - 1 - ((py - grid.origin[1]) / RES)).astype(int)
        inside = (col >= 0) & (col < grid.occupied.shape[1]) & (row >= 0) & (row < grid.occupied.shape[0])
        hit = np.where(inside, grid.occupied[np.clip(row, 0, grid.occupied.shape[0] - 1), np.clip(col, 0, grid.occupied.shape[1] - 1)], False)
        if hit.any():
            ranges[i] = steps[np.argmax(hit)] + rng.normal(0, noise)
    return Scan(ranges, angles[0], angles[1] - angles[0], 0.12, rmax)


ROOM = dict(width_m=10.0, height_m=8.0, origin=(-5.0, -4.0), boxes=[(1.5, 1.0, 2.5, 1.6), (-3.2, -1.2, -2.8, -0.8), (0.0, -3.2, 0.5, -2.4)])


def test_recovers_pose_in_asymmetric_room():
    grid = _grid(**ROOM)
    truth = (0.4, -0.5, math.radians(20))
    result = refine(grid, _scan(grid, truth), (truth[0] + 0.30, truth[1] - 0.25, truth[2] + math.radians(12)), laser_offset=LASER)
    assert result.verdict == 'ok', result.reasons
    assert math.hypot(result.x - truth[0], result.y - truth[1]) < 0.05
    assert abs(math.degrees(result.yaw - truth[2])) < 1.5
    assert result.inlier_fraction > 0.9 and result.ambiguity < 0.9


def test_long_uniform_corridor_is_flagged_ambiguous():
    grid = _grid(width_m=24.0, height_m=1.4, origin=(-12.0, -0.7))
    truth = (0.0, 0.0, 0.0)
    result = refine(grid, _scan(grid, truth), (0.4, 0.05, math.radians(3)), laser_offset=LASER, window=(0.8, 0.3, math.radians(15)))
    assert result.verdict == 'ambigu', (result.verdict, result.ambiguity)
    assert abs(result.y - truth[1]) < 0.06          # arah melintang tetap terukur baik; hanya arah sepanjang lorong yang ambigu


def test_scan_from_other_place_gives_poor_match():
    room = _grid(**ROOM)
    other = _grid(width_m=10.0, height_m=8.0, origin=(-5.0, -4.0), boxes=[(-4.0, 2.0, -1.0, 3.0), (3.0, -3.0, 3.5, 3.0), (-2.0, -3.0, 2.0, -2.8)])
    result = refine(room, _scan(other, (0.0, 0.0, 0.0)), (0.0, 0.0, 0.0), laser_offset=LASER)
    assert result.verdict != 'ok'


def test_too_few_beams():
    grid = _grid(**ROOM)
    scan = _scan(grid, (0.0, 0.0, 0.0))
    scan.ranges[:] = np.inf
    scan.ranges[:20] = 2.0
    assert refine(grid, scan, (0.0, 0.0, 0.0), laser_offset=LASER).verdict == 'berkas-sedikit'


def test_median_scan_rejects_outlier_scan():
    grid = _grid(**ROOM)
    a, b, c = (_scan(grid, (0.0, 0.0, 0.0), seed=s) for s in (1, 2, 3))
    c.ranges[100:140] = 0.5                         # satu pemindaian dengan orang lewat
    merged = median_scan([a, b, c])
    assert np.nanmax(np.abs(merged.ranges[100:140] - a.ranges[100:140])) < 0.2


def test_works_with_a_different_lidar_fov_and_count():
    grid = _grid(**ROOM)
    truth = (-0.8, 0.6, math.radians(-35))
    scan = _scan(grid, truth, n=360, fov=math.radians(180), noise=0.02, seed=4)
    result = refine(grid, scan, (truth[0] - 0.2, truth[1] + 0.2, truth[2] - math.radians(8)), laser_offset=LASER)
    assert result.verdict == 'ok', result.reasons
    assert math.hypot(result.x - truth[0], result.y - truth[1]) < 0.08


def test_distance_at_accepts_scalars_and_arrays():
    grid = _grid(**ROOM)
    assert isinstance(grid.distance_at(0.0, 0.0), float)
    assert grid.distance_at(np.zeros((2, 3)), np.zeros((2, 3))).shape == (2, 3)
    assert grid.distance_at(-4.95, 0.0) < 0.2           # dekat dinding kiri
    assert grid.distance_at(0.0, 0.0) > 0.5


def test_unknown_cells_are_not_free_and_known_free_detects_them(tmp_path):
    from PIL import Image
    pixels = np.full((40, 40), 205, dtype=np.uint8)               # semua tidak dikenal (abu-abu)
    pixels[10:30, 10:30] = 254                                    # persegi bebas
    pixels[10:30, 10] = 0                                         # dinding kiri
    Image.fromarray(pixels).save(tmp_path / 'm.pgm')
    (tmp_path / 'm.yaml').write_text('image: m.pgm\nmode: trinary\nresolution: 0.05\norigin: [0.0, 0.0, 0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.15\n')
    grid = MapGrid.load(str(tmp_path / 'm.yaml'))
    assert grid.is_known_free(1.2, 1.0)                           # di dalam persegi bebas
    assert not grid.is_known_free(0.1, 1.0)                       # area tidak dikenal
    assert not grid.is_known_free(0.5, 1.0)                       # dinding
    assert not grid.is_known_free(-5.0, 1.0) and not grid.is_known_free(1.0, 50.0)   # di luar peta
    assert MapGrid.from_occupied(np.zeros((5, 5), bool), 0.05, (0, 0)).is_known_free(0.1, 0.1)   # peta sintetis tanpa info dikenal
