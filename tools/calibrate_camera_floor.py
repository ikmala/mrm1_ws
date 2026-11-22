#!/usr/bin/env python3
"""Kalibrasi ekstrinsik kamera ZED2i -> mast_link (Pers. 3.6) dari bidang lantai.

Lantai terlihat di depth -> RANSAC bidang (fungsi yang sama dengan
plant_density_offline) -> vektor "atas" dan tinggi kamera di atas lantai.
Karena kerangka {0} (mast_link, atas base) diketahui 9 cm di atas lantai,
diperoleh:
  * sudut tilt kamera (pitch ke bawah) pada sudut servo saat itu,
  * roll pemasangan,
  * tinggi kamera di atas {0}.
Sudut dicari secara numerik terhadap rantai rotasi URDF yang sama
(camera_pan_joint rpy(roll,0,0) -> camera_tilt_joint sumbu +Y -> optik
rpy(-pi/2,0,-pi/2)), jadi tanda dan konvensinya otomatis cocok dengan TF.
mount_x (jarak mendatar kamera dari sumbu tiang) TIDAK teramati dari lantai:
ukur dengan meteran dan isi --mount-x.

Robot harus berdiri di lantai datar saat frame diambil.

  python3 tools/calibrate_camera_floor.py captures/gh_20261020 --servo 55
  python3 tools/calibrate_camera_floor.py captures/gh_20261020 --servo 55 --write
"""
import argparse
import json
import math
import os
from pathlib import Path

import numpy as np
import yaml
from mrm1_semantic_mapping.plant_density_offline import fit_ground_plane

MAST_LINK_HEIGHT = 0.09     # atas base dari tanah (ukur 2026-10-21)
DEFAULT_YAML = Path(__file__).resolve().parents[1] / 'src/mrm1_description/config/camera_extrinsic.yaml'


def _rx(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def _ry(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def _rz(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


# camera_link -> camera_color_optical_frame, rpy(-pi/2, 0, -pi/2) di URDF.
R_OPTICAL = _rz(-math.pi / 2) @ _ry(0.0) @ _rx(-math.pi / 2)


def up_in_optical(pitch, roll):
    """Vektor atas mast_link dinyatakan di frame optik untuk tilt=pitch, roll pemasangan."""
    rotation = _rx(roll) @ _ry(pitch) @ R_OPTICAL           # mast -> optik
    return rotation.T @ np.array([0.0, 0.0, 1.0])


def solve_angles(normal):
    """Cari (pitch, roll) sehingga up_in_optical = normal lantai terukur."""
    best = None
    for pitch in np.radians(np.arange(0.0, 90.01, 0.5)):
        for roll in np.radians(np.arange(-10.0, 10.01, 0.5)):
            err = np.linalg.norm(up_in_optical(pitch, roll) - normal)
            if best is None or err < best[0]:
                best = (err, pitch, roll)
    _, pitch, roll = best
    step = math.radians(0.5)
    for _ in range(4):                                       # perhalus grid lokal
        step /= 10
        grid = [(np.linalg.norm(up_in_optical(p, r) - normal), p, r)
                for p in np.arange(pitch - 10 * step, pitch + 10.5 * step, step)
                for r in np.arange(roll - 10 * step, roll + 10.5 * step, step)]
        _, pitch, roll = min(grid)
    return float(pitch), float(roll), float(min(grid)[0])


def frames(root):
    for depth in sorted(Path(root).rglob('depth_m.npy')):
        info = depth.with_name('camera_info.json')
        if info.exists():
            yield depth.parent, np.load(depth), json.loads(info.read_text())['depth_and_rgb']['k']


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('captures', help='folder snapshot (dicari rekursif depth_m.npy)')
    parser.add_argument('--servo', type=float, required=True, help='sudut servo DS3218 saat frame diambil (deg)')
    parser.add_argument('--mount-x', type=float, default=None, help='ukur meteran: kamera di depan sumbu tiang (m)')
    parser.add_argument('--yaml', default=str(DEFAULT_YAML))
    parser.add_argument('--write', action='store_true', help='tulis hasil ke camera_extrinsic.yaml')
    parser.add_argument('--no-height', action='store_true',
                        help='simpan tilt & roll saja; mount_z tetap ukuran meteran (lantai tidak datar)')
    args = parser.parse_args()

    rows = []
    for folder, depth, k in frames(args.captures):
        plane = fit_ground_plane(depth, k, max_tilt_deg=80.0, seed=0)
        if plane is None:
            continue
        normal, d, fraction = plane
        pitch, roll, residual = solve_angles(np.asarray(normal))
        rows.append((folder, pitch, roll, d, fraction, residual))
        print(f'{folder.relative_to(args.captures)}: tilt {math.degrees(pitch):6.2f} deg, '
              f'roll {math.degrees(roll):5.2f} deg, kamera {d:.3f} m di atas lantai '
              f'(inlier {fraction:.0%}, residu {residual:.1e})')
    if len(rows) < 3:
        raise SystemExit(f'Hanya {len(rows)} frame dengan lantai terdeteksi; butuh >= 3.')

    pitch = np.array([r[1] for r in rows])
    roll = np.array([r[2] for r in rows])
    height = np.array([r[3] for r in rows])
    with open(args.yaml) as handle:
        doc = yaml.safe_load(handle)
    cam = doc['camera_extrinsic']
    result = {
        'tilt_ref_rad': round(float(np.median(pitch)), 4),
        'roll': round(float(np.median(roll)), 4),
        'mount_z': round(float(np.median(height)) - MAST_LINK_HEIGHT - cam['tilt_link_z'], 4),
    }
    print(f'\n{len(rows)} frame. Median +- std:')
    print(f'  tilt  = {math.degrees(np.median(pitch)):.2f} +- {math.degrees(pitch.std()):.2f} deg '
          f'pada servo {args.servo:.0f} deg (asumsi lama {math.degrees(cam["tilt_ref_rad"]):.1f} deg '
          f'pada servo {cam["tilt_servo_ref_deg"]:.0f})')
    print(f'  roll  = {math.degrees(np.median(roll)):.2f} +- {math.degrees(roll.std()):.2f} deg')
    print(f'  kamera di atas lantai = {np.median(height):.3f} +- {height.std():.3f} m '
          f'-> di atas mast_link {np.median(height) - MAST_LINK_HEIGHT:.3f} m '
          f'(ukuran meteran: 0.71 m)')
    if not args.write:
        print('\n(dry-run; tambahkan --write untuk menyimpan)')
        return
    if args.no_height:
        del result['mount_z']
    cam.update(result)
    cam['tilt_servo_ref_deg'] = float(args.servo)
    cam['calibrated'] = 'tilt_roll' if args.no_height else True
    if args.mount_x is not None:
        cam['mount_x'] = float(args.mount_x)
    header = ''.join(line for line in Path(args.yaml).read_text().splitlines(keepends=True)
                     if line.startswith('#'))
    with open(args.yaml, 'w') as handle:
        handle.write(header + f'# Kalibrasi lantai {len(rows)} frame dari {os.path.abspath(args.captures)}\n')
        yaml.safe_dump(doc, handle, sort_keys=False)
    print(f'\nDitulis ke {args.yaml}: {result}. Bangun ulang mrm1_description bila bukan symlink-install, '
          'lalu restart robot_visualization.')


if __name__ == '__main__':
    main()
