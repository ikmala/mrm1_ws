"""Penyimpan capture RGB-D LOKAL di Jetson, format IDENTIK dengan `plant_scan` (rgbd_snapshot.py) supaya analisis di laptop tidak berubah.  Modul murni (cv2, numpy).

Tata letak:   <root>/<mission>/<plant_id>/<YYYYmmdd_HHMMSS_mmm>/
    rgb_full.png      RGB resolusi penuh (BGR8)
    rgb.png           RGB di-resize ke ukuran depth (cv2.INTER_AREA), selaras piksel dengan depth
    depth_mm.png      depth uint16 milimeter (0 = tidak valid), didesimasi dengan stride `depth_factor`
    depth_m.npy       depth float32 meter (NaN = tidak valid)
    camera_info.json  intrinsik depth/rgb (k dibagi depth_factor) dan rgb_full (asli), stamp, frame_id, rentang depth
    scan.json         mission, plant_id, frame_index, stasiun, tilt, pose robot (AMCL), catatan
    MANIFEST.json     ukuran dan sha256 tiap berkas (verifikasi transfer)
`cloud.ply` TIDAK ditulis di Jetson (besar, hemat disk dan transfer); dibuat di laptop oleh tools/pull_captures.py dengan algoritme yang sama (`make_cloud`).

Penulisan ATOMIK: ke folder `.<nama>.tmp` lalu di-rename; frame setengah jadi tidak pernah muncul sebagai frame sah.
"""
from __future__ import annotations

import hashlib
import json
import os
import re
import shutil
import time
from datetime import datetime

import cv2
import numpy as np

SAFE = re.compile(r'^[A-Za-z0-9][A-Za-z0-9_.-]{0,63}$')
MIN_DEPTH_M, MAX_DEPTH_M = 0.2, 6.0       # sama dengan bawaan plant_scan (min_depth_m / max_depth_m)
DEFAULT_DEPTH_FACTOR = 4                  # frame nyata lama = depth 552x311 (2208x1242 / 4); pipeline analisis disetel pada ukuran itu (simulasi pun 552x311)


def safe_name(value: str) -> str:
    if not SAFE.match(value or ''):
        raise ValueError('nama tidak valid: %r' % (value,))
    return value


def info_dict(width, height, k, distortion_model='plumb_bob', d=()):
    return {'width': int(width), 'height': int(height), 'k': [float(v) for v in k], 'distortion_model': distortion_model, 'd': [float(v) for v in d]}


def scale_k(k, factor):
    """Desimasi stride = skala 1/factor pada fx, fy, cx, cy (sama dengan _scaled_camera_info di penerbit ZED)."""
    k = [float(v) for v in k]
    return [k[0] / factor, 0.0, k[2] / factor, 0.0, k[4] / factor, k[5] / factor, 0.0, 0.0, 1.0]


def build_arrays(rgb_full, depth_m, depth_factor=4, lo=MIN_DEPTH_M, hi=MAX_DEPTH_M):
    """Dari RGB penuh + depth penuh (meter, float) hasilkan array yang disimpan.  Mengembalikan dict array dan jumlah piksel depth valid."""
    if depth_factor < 1:
        raise ValueError('depth_factor harus >= 1')
    depth = np.asarray(depth_m, dtype=np.float32)[::depth_factor, ::depth_factor]
    valid = np.isfinite(depth) & (depth > lo) & (depth < hi)
    rgb = cv2.resize(rgb_full, (depth.shape[1], depth.shape[0]), interpolation=cv2.INTER_AREA)
    depth_mm = np.where(valid, np.clip(depth * 1000.0, 0, 65535), 0).astype(np.uint16)
    return dict(rgb_full=rgb_full, rgb=rgb, depth_mm=depth_mm, depth_m=np.where(valid, depth, np.nan).astype(np.float32)), int(valid.sum())


def sha256_file(path, chunk=1 << 20):
    digest = hashlib.sha256()
    with open(path, 'rb') as handle:
        for block in iter(lambda: handle.read(chunk), b''):
            digest.update(block)
    return digest.hexdigest()


def write_manifest(directory):
    files = {}
    for name in sorted(os.listdir(directory)):
        if name == 'MANIFEST.json' or name.startswith('.'):
            continue
        path = os.path.join(directory, name)
        files[name] = {'size': os.path.getsize(path), 'sha256': sha256_file(path)}
    with open(os.path.join(directory, 'MANIFEST.json'), 'w') as handle:
        json.dump({'created': time.time(), 'files': files}, handle, indent=1)
    return files


def verify_manifest(directory):
    """Kembalikan daftar masalah (kosong = utuh): berkas hilang, ukuran beda, atau sha256 beda."""
    path = os.path.join(directory, 'MANIFEST.json')
    if not os.path.isfile(path):
        return ['MANIFEST.json tidak ada']
    try:
        files = json.load(open(path))['files']
    except (ValueError, KeyError):
        return ['MANIFEST.json rusak']
    problems = []
    for name, meta in files.items():
        target = os.path.join(directory, name)
        if not os.path.isfile(target):
            problems.append('%s hilang' % name)
        elif os.path.getsize(target) != meta['size']:
            problems.append('%s ukuran berbeda' % name)
        elif sha256_file(target) != meta['sha256']:
            problems.append('%s sha256 berbeda' % name)
    return problems


def write_frame(root, mission, plant_id, rgb_full, depth_m, info_full, stamp, frame_id, scan_meta=None, depth_factor=4, now=None):
    """Simpan satu frame set secara atomik.  Kembalikan (jalur_folder, jumlah_depth_valid, total_byte)."""
    safe_name(mission)
    safe_name(plant_id)
    arrays, valid = build_arrays(rgb_full, depth_m, depth_factor)
    stamp_name = (now or datetime.now()).strftime('%Y%m%d_%H%M%S_%f')[:-3]
    parent = os.path.join(root, mission, plant_id)
    final = os.path.join(parent, stamp_name)
    tmp = os.path.join(parent, '.%s.tmp' % stamp_name)
    if os.path.exists(final):
        raise FileExistsError(final)
    os.makedirs(tmp, exist_ok=True)
    try:
        ok = (cv2.imwrite(os.path.join(tmp, 'rgb_full.png'), arrays['rgb_full']) and cv2.imwrite(os.path.join(tmp, 'rgb.png'), arrays['rgb'])
              and cv2.imwrite(os.path.join(tmp, 'depth_mm.png'), arrays['depth_mm']))
        if not ok:
            raise OSError('cv2.imwrite gagal (disk penuh?)')
        np.save(os.path.join(tmp, 'depth_m.npy'), arrays['depth_m'])
        k_full = list(info_full['k'])
        depth_info = info_dict(arrays['depth_mm'].shape[1], arrays['depth_mm'].shape[0], scale_k(k_full, depth_factor),
                               info_full.get('distortion_model', 'plumb_bob'), info_full.get('d', ()))
        with open(os.path.join(tmp, 'camera_info.json'), 'w') as handle:
            json.dump({'stamp': {'sec': int(stamp[0]), 'nanosec': int(stamp[1])}, 'frame_id': frame_id, 'depth_and_rgb': depth_info, 'rgb_full': info_full,
                       'depth_valid_range_m': [MIN_DEPTH_M, MAX_DEPTH_M], 'points': valid, 'depth_factor': depth_factor}, handle, indent=2)
        with open(os.path.join(tmp, 'scan.json'), 'w') as handle:
            json.dump(dict(scan_meta or {}, mission=mission, plant_id=plant_id), handle, indent=2)
        write_manifest(tmp)
        os.rename(tmp, final)                                   # atomik di filesystem yang sama
    except BaseException:
        shutil.rmtree(tmp, ignore_errors=True)
        raise
    total = sum(os.path.getsize(os.path.join(final, n)) for n in os.listdir(final))
    return final, valid, total


def list_frames(root, mission):
    """Semua folder frame SAH (bukan .tmp) milik misi: [(plant_id, folder)]."""
    out = []
    base = os.path.join(root, mission)
    for plant in sorted(os.listdir(base)) if os.path.isdir(base) else []:
        pdir = os.path.join(base, plant)
        if not os.path.isdir(pdir) or plant.startswith('.'):
            continue
        for frame in sorted(os.listdir(pdir)):
            if not frame.startswith('.') and os.path.isdir(os.path.join(pdir, frame)):
                out.append((plant, os.path.join(pdir, frame)))
    return out


def cleanup_stale_tmp(root, mission):
    """Hapus sisa `.tmp` (frame setengah jadi dari proses yang mati).  Kembalikan jumlah yang dihapus."""
    removed = 0
    base = os.path.join(root, mission)
    for plant in sorted(os.listdir(base)) if os.path.isdir(base) else []:
        pdir = os.path.join(base, plant)
        for entry in sorted(os.listdir(pdir)) if os.path.isdir(pdir) else []:
            if entry.startswith('.') and entry.endswith('.tmp'):
                shutil.rmtree(os.path.join(pdir, entry), ignore_errors=True)
                removed += 1
    return removed


# ----------------------------------------------------------------------------- sisi laptop: awan titik dan PLY (sama dengan plant_scan)
def write_ply(path, points, colours_bgr):
    vertex = np.empty(len(points), dtype=[('x', '<f4'), ('y', '<f4'), ('z', '<f4'), ('red', 'u1'), ('green', 'u1'), ('blue', 'u1')])
    vertex['x'], vertex['y'], vertex['z'] = points[:, 0], points[:, 1], points[:, 2]
    vertex['red'], vertex['green'], vertex['blue'] = colours_bgr[:, 2], colours_bgr[:, 1], colours_bgr[:, 0]
    header = ('ply\nformat binary_little_endian 1.0\n' f'element vertex {len(points)}\n'
              'property float x\nproperty float y\nproperty float z\n'
              'property uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n')
    with open(path, 'wb') as handle:
        handle.write(header.encode('ascii'))
        handle.write(vertex.tobytes())


def make_cloud(directory):
    """Buat cloud.ply untuk satu folder frame dari depth_m.npy, rgb.png dan camera_info.json (rumus sama dengan plant_scan).  Kembalikan jumlah titik."""
    depth = np.load(os.path.join(directory, 'depth_m.npy'))
    rgb = cv2.imread(os.path.join(directory, 'rgb.png'))
    info = json.load(open(os.path.join(directory, 'camera_info.json')))['depth_and_rgb']
    fx, fy, cx, cy = info['k'][0], info['k'][4], info['k'][2], info['k'][5]
    valid = np.isfinite(depth)
    v, u = np.nonzero(valid)
    z = depth[v, u]
    points = np.stack([(u - cx) * z / fx, (v - cy) * z / fy, z], axis=1)
    write_ply(os.path.join(directory, 'cloud.ply'), points, rgb[v, u])
    return int(len(points))
