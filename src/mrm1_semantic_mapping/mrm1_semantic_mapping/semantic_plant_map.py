#!/usr/bin/env python3
"""Gabungkan scan per tanaman (plant_scan + plant_density_offline) ke peta 2D -> semantic map.

  ros2 run mrm1_semantic_mapping semantic_plant_map ~/mrm1_ws/captures/<misi> \\
      --registry ~/mrm1_ws/maps/greenhouse_plants.json

Pose robot TIDAK dipakai (robot boleh diangkat antar tanaman): tiap model 3-D
tanaman diletakkan lewat ID-nya.  Di frame kamera, bidang lantai (RANSAC dari
depth) memberi arah atas dan tinggi, polybag target memberi jangkar; jangkar
itu digeser ke posisi polybag di registry dan diputar ke view_yaw-nya.

Keluaran di <misi>/semantic_map/:
  plants.csv          objek per tanaman: jumlah daun/buah (median frame) + titik 3-D per kelas
  semantic_map.json   posisi, metrik, dan graf DBL-GNG per tanaman (frame map)
  semantic_map.ply    point cloud berwarna KELAS (daun hijau, buah oranye, polybag ungu, tanah cokelat) + rintangan peta
  semantic_map_rgb.ply  titik yang sama dengan warna asli kamera
  map_annotated.png   peta 2D dengan ID tanaman + tabel objek semantik
"""
import argparse
import csv
import json
from collections import defaultdict
from pathlib import Path

import cv2
import numpy as np
import yaml

from .dbl_gng import BRIDGE, connect_components, fit_dense
from .soil_geometry import SOIL_VALIDATION
from .soil_map_target import summarise_soil
from .plant_density_offline import COLOURS_BGR, SOIL_BGR, voxel_downsample, write_ply
from .registration import apply as apply_transform, register_stations

STATION_BGR = {'depan': (255, 190, 60), 'seberang': (200, 60, 230)}   # biru muda / magenta (ply per stasiun)
_FLIP = np.diag([-1.0, -1.0, 1.0])    # frame lokal seberang -> frame lokal depan: putar pi terhadap sumbu tegak

# Lapisan semantik 3-D: nama file plant<N>_<kelas>.ply -> warna kelas (BGR, sama dengan overlay 2D).
CLASS_LAYERS = (('leaf', COLOURS_BGR[0]), ('fruit', COLOURS_BGR[1]), ('polybag', COLOURS_BGR[2]),
                ('soil', SOIL_BGR))

METRIC_KEYS = ['leaf_boxes', 'fruit_boxes', 'leaf_area_m2', 'canopy_silhouette_m2', 'leaf_cover_ratio',
               'canopy_volume_m3', 'gng_nodes', 'gng_edges', 'gng_mean_degree', 'gng_nodes_per_m3']


def read_ply(path):
    data = Path(path).read_bytes()
    end = data.index(b'end_header\n') + len(b'end_header\n')
    count = int(next(line.split()[2] for line in data[:end].decode().splitlines()
                     if line.startswith('element vertex')))
    vertex = np.frombuffer(data[end:], count=count, dtype=[('x', '<f4'), ('y', '<f4'), ('z', '<f4'),
                                                          ('red', 'u1'), ('green', 'u1'), ('blue', 'u1')])
    points = np.column_stack((vertex['x'], vertex['y'], vertex['z'])).astype(np.float64)
    colours_bgr = np.column_stack((vertex['blue'], vertex['green'], vertex['red']))
    return points, colours_bgr


class PlantFrame:
    """Frame optik kamera -> frame tegak lokal tanaman (x maju dari kamera, y kiri, z = tinggi dari lantai)."""

    def __init__(self, ground, bag_cam, bag_radius):
        if ground:
            self.up = np.asarray(ground['normal_up_cam'], dtype=np.float64)
            self.d = float(ground['d'])
        else:
            # Tanpa lantai: anggap kamera datar dan median polybag ~ setengah tinggi polybag (0.15 m).
            self.up, self.d = np.array([0.0, -1.0, 0.0]), float(bag_cam[1]) + 0.15
        forward = np.array([0.0, 0.0, 1.0]) - self.up[2] * self.up
        self.fwd = forward / np.linalg.norm(forward)
        self.left = np.cross(self.up, self.fwd)
        bag = np.asarray(bag_cam, dtype=np.float64)
        self.origin = bag - (self.up @ bag + self.d) * self.up + bag_radius * self.fwd

    def local(self, points):
        rel = points - self.origin
        return np.column_stack((rel @ self.fwd, rel @ self.left, points @ self.up + self.d))


ANCHOR = 'polybag'      # default; hasil nyata GHB-R2-01 (2026-11-21): registry+AMCL gagal (3 buah), polybag benar (1). 'polybag' (jangkar polybag + lantai, perilaku lama) | 'registry' (posisi registry + pose peta/AMCL)


def _quat_matrix(q):
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def load_camera_to_map(snapshot_dir):
    """T (4x4) frame optik kamera -> frame peta dari robot_transforms.json (pose AMCL), atau None."""
    path = Path(snapshot_dir) / 'robot_transforms.json'
    if not path.is_file():
        return None
    try:
        t = json.loads(path.read_text())['camera_to_map']['transform']
        T = np.eye(4)
        T[:3, :3] = _quat_matrix([t['rotation'][k] for k in 'xyzw'])
        T[:3, 3] = [t['translation'][k] for k in 'xyz']
        return T
    except (KeyError, ValueError):
        return None


class RegistryFrame:
    """Kerangka lokal tanaman dari POSISI REGISTRY + pose kamera di peta (AMCL). Tanpa deteksi polybag dan tanpa bidang lantai.

    Titik di frame optik kamera -> peta (camera_to_map) -> frame lokal tanaman: (x maju searah view_yaw dari titik registry,
    y kiri, z = tinggi di peta).  Kebalikan persis dari to_map(), jadi seluruh hilir tidak berubah.  Kedua stasiun (depan dan
    seberang) berbagi kerangka peta yang sama, jadi tidak perlu pemutaran 180 derajat maupun ICP; galat jangkar = galat pose AMCL."""

    def __init__(self, T_map_cam, plant):
        self.T, self.x, self.y = T_map_cam, float(plant['x']), float(plant['y'])
        self.c, self.s = np.cos(plant['view_yaw']), np.sin(plant['view_yaw'])

    def local(self, points):
        pm = np.asarray(points, dtype=np.float64) @ self.T[:3, :3].T + self.T[:3, 3]
        dx, dy = pm[:, 0] - self.x, pm[:, 1] - self.y
        return np.column_stack((self.c * dx + self.s * dy, -self.s * dx + self.c * dy, pm[:, 2]))


def frame_for(v_dir, v_metrics, v_row, plant, bag_radius):
    """Kerangka lokal sesuai mode jangkar; None bila pose peta tidak ada (mode registry)."""
    if ANCHOR == 'registry':
        T = load_camera_to_map(Path(v_dir).parent)
        return None if T is None else RegistryFrame(T, plant)
    return PlantFrame(v_metrics.get('ground_plane'), v_row['polybag_cam_xyz'], bag_radius)


def to_map(local, plant):
    c, s = np.cos(plant['view_yaw']), np.sin(plant['view_yaw'])
    return np.column_stack((plant['x'] + c * local[:, 0] - s * local[:, 1],
                            plant['y'] + s * local[:, 0] + c * local[:, 1], local[:, 2]))


def collect(mission, analysis_name, station='depan'):
    """plant_id -> daftar (snapshot_dir, metrics.json, baris target) untuk satu stasiun.

    Frame tanpa kolom `station` (misi lama) dianggap stasiun depan. Frame stasiun seberang
    diambil dengan station='seberang' (dipakai fusi dua stasiun); jalur utama tidak mencampurnya.
    """
    frames = defaultdict(list)
    for metrics_file in sorted(mission.rglob(f'{analysis_name}/metrics.json')):
        metrics = json.loads(metrics_file.read_text())
        scan, target = metrics.get('scan'), metrics.get('target_plant')
        if not scan or (scan.get('station') or 'depan') != station:
            continue
        row = next((r for r in metrics['plants'] if r['plant'] == target), None)
        frames[scan['plant_id']].append((metrics_file.parent, metrics, row))
    return frames


def summarise(plant_id, frames):
    good = [(d, m, r) for d, m, r in frames if r and (r.get('polybag_cam_xyz') or ANCHOR == 'registry') and r.get('leaf_voxels')]
    summary = {'id': plant_id, 'frames': len(frames), 'frames_valid': len(good)}
    if not good:
        return summary, None
    for key in METRIC_KEYS:
        values = [r[key] for _, _, r in good if r.get(key) is not None]
        if values:
            summary[key] = round(float(np.median(values)), 4)
    votes = [r['rimbun_provisional'] for _, _, r in good if r.get('rimbun_provisional') is not None]
    summary['rimbun_provisional'] = None if not votes else sum(votes) > len(votes) / 2
    summary['ground_plane_frames'] = sum(1 for _, m, _ in good if m.get('ground_plane'))
    # Model 3-D dari frame dengan titik daun terbanyak (paling lengkap).
    return summary, max(good, key=lambda item: item[2]['leaf_voxels'])


def compose_views(frames, best):
    """Frame yang membangun model 3-D satu tanaman.

    Tanpa sapuan tilt: frame terbaik saja.  Dengan sapuan: semua sudut (bawah/tengah/atas) dari
    sapuan frame terbaik, per sudut frame dengan titik daun terbanyak; tiap frame membawa jangkar
    polybag + lantai sendiri (frame non-acuan = hasil rotasi dari acuan) jadi bisa ditempatkan sendiri.
    """
    sweep = best[1].get('scan', {}).get('sweep_id')
    if not sweep:
        return [best]
    per_view = {}
    for item in frames:
        _, metrics, row = item
        scan = metrics.get('scan') or {}
        if scan.get('sweep_id') != sweep or not row or not (row.get('polybag_cam_xyz') or ANCHOR == 'registry'):
            continue
        view = scan.get('view', '')
        if view not in per_view or row.get('leaf_voxels', 0) > per_view[view][2].get('leaf_voxels', 0):
            per_view[view] = item
    return list(per_view.values()) or [best]


def align_translation(moving, fixed, max_shift=0.3, iterations=15):
    """Geser `moving` (titik daun satu sudut, frame lokal tanaman) agar berimpit dengan `fixed` (sudut lain).

    Hanya translasi: rotasi sudah dari lantai/servo; sisa galat terutama perpindahan lensa karena
    poros servo tidak tepat di lensa.  Memakai 50% pasangan titik terdekat (bagian yang tumpang tindih).
    Kembali vektor geser (3,) atau nol bila tumpang tindih terlalu sedikit / geser tidak masuk akal.
    """
    from scipy.spatial import cKDTree
    if len(moving) < 50 or len(fixed) < 50:
        return np.zeros(3)
    tree, shift = cKDTree(fixed), np.zeros(3)
    for _ in range(iterations):
        dist, idx = tree.query(moving + shift)
        near = dist < np.percentile(dist, 50)
        if near.sum() < 30:
            return np.zeros(3)
        step = np.median(fixed[idx[near]] - (moving[near] + shift), axis=0)
        shift += step
        if np.linalg.norm(step) < 0.002:
            break
    return shift if np.linalg.norm(shift) <= max_shift else np.zeros(3)


# Dua melon berbeda tidak mungkin berpusat lebih dekat dari ~2 x radius (2 x 0,085 = 0,17 m); pusat buah (plant_density_offline.
# fruit_centre) dari sudut depan/seberang/tilt berbeda terpencar 0,10-0,16 m pada simulasi, jadi batas gabung 0,15 m.
FRUIT_MERGE_M = 0.15


def _cluster_fruit(fruit, radius):
    """Buah dari semua sudut -> objek unik dengan klaster single-linkage (jarak pusat < radius).

    Penggabungan serakah dengan rata-rata berjalan membuat hasil bergantung urutan pandangan: rata-rata pusat bergeser
    sehingga pengamatan berikutnya yang dekat dengan tetangganya tetap terlepas.  Single-linkage hanya melihat jarak
    ke pengamatan terdekat, jadi deretan pengamatan yang rapat (depan, seberang, tilt berbeda) menyatu."""
    n = len(fruit)
    parent = list(range(n))

    def find(i):
        while parent[i] != i:
            parent[i] = parent[parent[i]]
            i = parent[i]
        return i

    pts = [np.asarray(o[1], dtype=np.float64) for o in fruit]
    for i in range(n):
        for j in range(i + 1, n):
            if np.linalg.norm(pts[i] - pts[j]) < radius:
                parent[find(i)] = find(j)
    groups = {}
    for i in range(n):
        groups.setdefault(find(i), []).append(i)
    return [{'class': 'buah', 'xyz': list(np.mean([pts[i] for i in idx], axis=0)), 'n': len(idx),
             'views': sorted({fruit[i][2] for i in idx})} for idx in groups.values()]


def merge_objects(objects, radius={'daun': 0.10, 'buah': FRUIT_MERGE_M}):
    """Objek daun/buah dari beberapa sudut/frame -> objek unik (pusat 3-D frame map).

    Box yang pusat 3-D-nya berdekatan (< radius kelas) dianggap objek yang sama dilihat dari SUDUT LAIN.
    Box dari sudut yang sama tidak pernah digabung (daun bertetangga di satu frame = objek berbeda).
    """
    merged = _cluster_fruit([o for o in objects if o[0] == 'buah'], radius.get('buah', FRUIT_MERGE_M))
    objects = [o for o in objects if o[0] != 'buah']
    for cls, xyz, view in objects:
        r = radius.get(cls, 0.08)
        for obj in merged:
            if obj['class'] == cls and view not in obj['views'] and np.linalg.norm(np.asarray(obj['xyz']) - xyz) < r:
                obj['n'] += 1
                obj['xyz'] = list((np.asarray(obj['xyz']) * (obj['n'] - 1) + xyz) / obj['n'])
                obj['views'] = sorted(set(obj['views']) | {view})
                break
        else:
            merged.append({'class': cls, 'xyz': list(xyz), 'n': 1, 'views': [view]})
    for obj in merged:
        obj['xyz'] = [round(float(v), 3) for v in obj['xyz']]
    return merged


def plant_density(local_leaf, args):
    """DBL-GNG rapat pada gabungan titik daun satu tanaman (semua frame/sudut) + metrik kerapatan.

    local_leaf: titik daun frame lokal tanaman (x maju, y kiri, z tinggi dari lantai), sudah
    diselaraskan antar sudut.  Voxel 1 cm ulang agar daun yang terlihat dari dua sudut tidak
    terhitung dua kali.  Kembali (graf, metrik).
    """
    leaf, _ = voxel_downsample(local_leaf, np.zeros((len(local_leaf), 3), np.uint8), 0.01)
    if len(leaf) < 10:
        return None, {}
    graph, target = fit_dense(leaf, args.voxels_per_node, args.gng_min_nodes, args.gng_max_nodes)
    # Satu tanaman = satu graf: potongan (daun yang terpisah celah batang) disambung jembatan terpendek.
    graph, pieces = connect_components(graph)
    lo, hi = np.percentile(leaf, 2, axis=0), np.percentile(leaf, 98, axis=0)
    volume = float(np.prod(np.maximum(hi - lo, 0.01)))
    degree = {n: 0 for n in graph.positions}
    lengths, bridges = [], []
    for edge, age in graph.edges.items():
        a, b = tuple(edge)
        length = float(np.linalg.norm(graph.positions[a] - graph.positions[b]))
        if age == BRIDGE:
            bridges.append(length)
            continue
        degree[a] += 1
        degree[b] += 1
        lengths.append(length)
    return graph, {
        'leaf_voxels_merged': int(len(leaf)), 'gng_target_nodes': target,
        'gng_nodes': len(graph.positions), 'gng_edges': len(lengths),
        'gng_pieces_before_bridge': pieces, 'gng_bridges': len(bridges),
        'gng_bridge_mean_m': round(float(np.mean(bridges)), 3) if bridges else 0.0,
        'gng_mean_degree': round(float(np.mean(list(degree.values()))), 3) if degree else 0.0,
        # Jarak antar node bertetangga: makin pendek = daun makin rapat.
        'gng_mean_edge_m': round(float(np.mean(lengths)), 4) if lengths else None,
        'canopy_volume_m3': round(volume, 4),
        'gng_nodes_per_m3': round(len(graph.positions) / volume, 1),
    }


def map_obstacles(map_yaml):
    meta = yaml.safe_load(map_yaml.read_text())
    img = cv2.imread(str(map_yaml.parent / meta['image']), cv2.IMREAD_GRAYSCALE)
    occ = (255 - img.astype(np.float64)) / 255.0 if not meta.get('negate', 0) else img / 255.0
    v, u = np.nonzero(occ > meta.get('occupied_thresh', 0.65))
    res, (ox, oy, _) = meta['resolution'], meta['origin']
    pts = np.column_stack((ox + (u + 0.5) * res, oy + (img.shape[0] - v - 0.5) * res, np.zeros(len(u))))
    return meta, img, pts


def draw_map(meta, img, registry, results, scale):
    """Peta 2D + ID tanaman + tabel objek semantik per tanaman (fokus semantic map, bukan kerimbunan)."""
    vis = cv2.resize(cv2.cvtColor(img, cv2.COLOR_GRAY2BGR), None, fx=scale, fy=scale,
                     interpolation=cv2.INTER_NEAREST)
    res, (ox, oy, _) = meta['resolution'], meta['origin']
    font = cv2.FONT_HERSHEY_SIMPLEX
    scanned_bgr, fruit_bgr = COLOURS_BGR[0], COLOURS_BGR[1]
    for k, plant in enumerate(sorted(registry, key=lambda p: p['id'])):
        u = int(((plant['x'] - ox) / res) * scale)
        v = int((img.shape[0] - (plant['y'] - oy) / res) * scale)
        radius = max(6, int(0.15 / res * scale))
        r = results.get(plant['id'])
        tail = (int(u - np.cos(plant['view_yaw']) * radius * 2.5), int(v + np.sin(plant['view_yaw']) * radius * 2.5))
        cv2.line(vis, (u, v), tail, (0, 140, 255), 2)
        if r is None:
            cv2.circle(vis, (u, v), radius, (150, 150, 150), 2)
        else:
            # Hijau = tanaman masuk semantic map; cincin oranye = ada buah terdeteksi.
            cv2.circle(vis, (u, v), radius, scanned_bgr, -1)
            cv2.circle(vis, (u, v), radius, fruit_bgr if r.get('fruit_points') else (30, 30, 30), 2)
        # ID saja di peta, selang-seling atas/bawah agar tanaman bertetangga tidak bertumpuk.
        (tw, th), _ = cv2.getTextSize(plant['id'], font, 0.4, 1)
        org = (u - tw // 2, v - radius - 4 if k % 2 == 0 else v + radius + th + 4)
        cv2.putText(vis, plant['id'], org, font, 0.4, (255, 255, 255), 3)
        cv2.putText(vis, plant['id'], org, font, 0.4, (0, 0, 0), 1)

    # Tabel objek per tanaman di sisi kanan.
    rows = sorted(registry, key=lambda p: p['id'])
    line_h, width = 18, 360
    panel = np.full((max(vis.shape[0], (len(rows) + 4) * line_h), width, 3), 245, np.uint8)
    cv2.putText(panel, 'ID          daun buah  titik: daun buah tanah', (8, line_h), font, 0.4, (0, 0, 0), 1)
    for k, plant in enumerate(rows, start=2):
        r = results.get(plant['id'])
        y = k * line_h
        if r is not None:
            cv2.circle(panel, (12, y - 5), 6, scanned_bgr, -1)
            text = (f"{plant['id']:<11} {int(r.get('leaf_objects', 0)):>3} {int(r.get('fruit_objects', 0)):>4}"
                    f"   {r.get('leaf_points', 0):>6} {r.get('fruit_points', 0):>5} {r.get('soil_points', 0):>5}")
        else:
            cv2.circle(panel, (12, y - 5), 6, (150, 150, 150), 1)
            text = f"{plant['id']:<11} belum discan / tidak valid"
        cv2.putText(panel, text, (24, y), font, 0.4, (0, 0, 0), 1)
    cv2.putText(panel, 'daun/buah = objek unik 3-D (gabungan sudut); titik = voxel 1 cm', (8, (len(rows) + 3) * line_h),
                font, 0.36, (80, 80, 80), 1)
    if panel.shape[0] > vis.shape[0]:
        vis = cv2.copyMakeBorder(vis, 0, panel.shape[0] - vis.shape[0], 0, 0, cv2.BORDER_CONSTANT, value=(205, 205, 205))
    return np.hstack((vis, panel))


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('mission')
    parser.add_argument('--registry', required=True)
    parser.add_argument('--analysis', default='analysis_pred', help='nama folder keluaran plant_density_offline')
    parser.add_argument('--out-name', default='semantic_map', help='nama folder peta hasil; gunakan terpisah untuk uji')
    parser.add_argument('--bag-radius', type=float, default=0.15, help='m; permukaan depan -> pusat polybag')
    parser.add_argument('--anchor', choices=['polybag', 'registry'], default='polybag',
                        help='jangkar kerangka lokal tanaman: polybag+lantai (lama) atau posisi registry + pose peta (AMCL)')
    parser.add_argument('--scale', type=int, default=4, help='pembesaran map_annotated.png')
    parser.add_argument('--voxels-per-node', type=float, default=10.0, help='DBL-GNG per tanaman: 1 node per N voxel daun')
    parser.add_argument('--gng-min-nodes', type=int, default=8)
    parser.add_argument('--gng-max-nodes', type=int, default=300)
    args = parser.parse_args()
    global ANCHOR
    ANCHOR = args.anchor

    mission = Path(args.mission).expanduser()
    registry_doc = json.loads(Path(args.registry).expanduser().read_text())
    registry = {p['id']: p for p in registry_doc['plants']}
    out = mission / args.out_name
    out.mkdir(exist_ok=True)

    results, clouds, colours, class_colours, doc = {}, [], [], [], []
    station_front, station_back = [], []
    back_all = collect(mission, args.analysis, 'seberang')
    for plant_id, frames in sorted(collect(mission, args.analysis).items()):
        if plant_id not in registry:
            print(f'{plant_id}: tidak ada di registry, dilewati')
            continue
        plant = registry[plant_id]
        summary, best = summarise(plant_id, frames)
        if best is None:
            print(f'{plant_id}: {len(frames)} frame tapi target/polybag/daun tidak ditemukan, dilewati')
            continue
        frame_dir, metrics, row = best
        target = metrics['target_plant']
        views = compose_views(frames, best)
        local_leaf, objects, shifts = [], [], {}
        soil_map_points = []
        # Urut dari sudut acuan (bawah) ke atas: tiap sudut berikutnya diselaraskan ke gabungan sebelumnya.
        views.sort(key=lambda item: (item[1].get('scan') or {}).get('tilt_deg', 0))
        for v_dir, v_metrics, v_row in views:
            v_pf = frame_for(v_dir, v_metrics, v_row, plant, args.bag_radius)
            if v_pf is None:
                continue
            v_target = v_metrics['target_plant']
            leaf_file = v_dir / f'plant{v_target}_leaf.ply'
            shift = np.zeros(3)
            if ANCHOR != 'registry' and local_leaf and leaf_file.is_file() and (v_metrics.get('scan') or {}).get('sweep_id'):
                shift = align_translation(v_pf.local(read_ply(leaf_file)[0]), np.concatenate(local_leaf))
            shifts[(v_metrics.get('scan') or {}).get('view', '')] = [round(float(c), 3) for c in shift]
            for layer, layer_bgr in CLASS_LAYERS:
                if layer == 'soil':
                    check = v_row.get('soil_validation') or {}
                    if check.get('validation') != SOIL_VALIDATION or check.get('reason') != 'accepted':
                        continue  # legacy/unvalidated soil is never rendered as growing medium
                layer_file = v_dir / f'plant{v_target}_{layer}.ply' 
                if not layer_file.is_file():
                    continue
                points, cols = read_ply(layer_file)
                layer_local = v_pf.local(points) + (np.zeros(3) if layer == 'soil' else shift)
                if layer == 'leaf':
                    local_leaf.append(layer_local)
                summary[f'{layer}_points'] = summary.get(f'{layer}_points', 0) + int(len(points))
                mapped = to_map(layer_local, plant)
                if layer == 'soil': soil_map_points.append(mapped)
                clouds.append(mapped)
                station_front.append(mapped)
                colours.append(cols)
                class_colours.append(np.tile(np.array(layer_bgr, dtype=np.uint8), (len(points), 1)))
            for obj in v_row.get('objects', []):
                xyz = to_map(v_pf.local(np.array([obj[1:]], dtype=np.float64)) + shift, plant)[0]
                objects.append((obj[0], xyz, v_metrics.get('scan', {}).get('view', '')))
        # ---- stasiun seberang: sisi belakang tanaman, digabung dengan ICP multi-skala (lihat registration.py) ----
        opposite_summary = None
        back_frames = back_all.get(plant_id, [])
        b_summary, b_best = summarise(plant_id, back_frames) if back_frames else ({}, None)
        if b_best is not None:
            b_views = compose_views(back_frames, b_best)
            b_views.sort(key=lambda item: (item[1].get('scan') or {}).get('tilt_deg', 0))
            b_layers, b_objects, b_leaf = [], [], []
            for v_dir, v_metrics, v_row in b_views:
                v_pf = frame_for(v_dir, v_metrics, v_row, plant, args.bag_radius)
                if v_pf is None:
                    continue
                v_target = v_metrics['target_plant']
                v_name = (v_metrics.get('scan') or {}).get('view', '')
                for layer, layer_bgr in CLASS_LAYERS:
                    if layer == 'soil':
                        continue          # tanah tervalidasi hanya dari stasiun depan (target penancapan)
                    layer_file = v_dir / f'plant{v_target}_{layer}.ply'
                    if not layer_file.is_file():
                        continue
                    points, cols = read_ply(layer_file)
                    loc = v_pf.local(points) if ANCHOR == 'registry' else v_pf.local(points) @ _FLIP.T
                    b_layers.append((layer, loc, cols, layer_bgr))
                    if layer == 'leaf':
                        b_leaf.append(loc)
                for obj in v_row.get('objects', []):
                    loc_obj = v_pf.local(np.array([obj[1:]], dtype=np.float64))[0]
                    b_objects.append((obj[0], loc_obj if ANCHOR == 'registry' else loc_obj @ _FLIP.T, f'seberang-{v_name}'))
            front_leaf = np.concatenate(local_leaf) if local_leaf else np.zeros((0, 3))
            if ANCHOR == 'registry':      # kedua stasiun sudah di kerangka peta yang sama: tanpa putar 180 derajat dan tanpa ICP
                transform, icp = np.eye(4), {'accepted': False, 'reason': 'jangkar registry: tidak perlu ICP'}
            else:
                transform, icp = register_stations(front_leaf, np.concatenate(b_leaf) if b_leaf else np.zeros((0, 3)))
            opposite_summary = {'frames': len(back_frames), 'views': '+'.join(sorted({m.get('scan', {}).get('view') or 'tunggal' for _, m, _ in b_views})),
                                'icp': icp, 'points': {}}
            for layer, loc, cols, layer_bgr in b_layers:
                aligned = apply_transform(transform, loc)
                mapped = to_map(aligned, plant)
                clouds.append(mapped)
                station_back.append(mapped)
                colours.append(cols)
                class_colours.append(np.tile(np.array(layer_bgr, dtype=np.uint8), (len(mapped), 1)))
                opposite_summary['points'][layer] = opposite_summary['points'].get(layer, 0) + int(len(mapped))
                if layer == 'leaf':
                    local_leaf.append(aligned)
            for cls, xyz, view_label in b_objects:
                objects.append((cls, to_map(apply_transform(transform, xyz[None, :]), plant)[0], view_label))
        local = np.concatenate(local_leaf) if local_leaf else np.zeros((1, 3))
        merged = merge_objects(objects)
        summary.update(x=plant['x'], y=plant['y'], model_frame=str(frame_dir.parent.relative_to(mission)),
                       ground='registry' if ANCHOR == 'registry' else ('ransac' if metrics.get('ground_plane') else 'fallback'),
                       canopy_height_m=round(float(np.percentile(local[:, 2], 98)), 3),
                       views='+'.join(sorted({m.get('scan', {}).get('view') or 'tunggal' for _, m, _ in views})),
                       leaf_objects=sum(1 for o in merged if o['class'] == 'daun'),
                       fruit_objects=sum(1 for o in merged if o['class'] == 'buah'))
        summary['soil_target'] = summarise_soil(np.concatenate(soil_map_points)) if soil_map_points else None
        summary['objects'] = merged
        if opposite_summary:
            summary['opposite'] = opposite_summary
            summary['stations'] = 'depan+seberang'
            for layer_name, count in opposite_summary['points'].items():
                summary[f'opp_{layer_name}_points'] = count
            summary['icp_accepted'] = opposite_summary['icp']['accepted']
            summary['icp_fitness'] = opposite_summary['icp'].get('fitness')
            summary['icp_rmse_m'] = opposite_summary['icp'].get('rmse_m')
        else:
            summary['stations'] = 'depan'
        if len(views) > 1:
            summary['view_shift_m'] = shifts
        # DBL-GNG per tanaman (ID) dari gabungan semua frame/sudut -> kerapatan/kerimbunan tanaman.
        graph, density = plant_density(local, args) if local_leaf else (None, {})
        summary.update(density)
        ids = sorted(graph.positions) if graph else []
        node_xyz = to_map(np.array([graph.positions[i] for i in ids]), plant) if ids else np.zeros((0, 3))
        results[plant_id] = summary
        doc.append({**summary, 'gng': {
            'nodes': {str(i): [round(float(v), 3) for v in p] for i, p in zip(ids, node_xyz)},
            'edges': [sorted(int(v) for v in e) for e, age in graph.edges.items() if age != BRIDGE] if graph else [],
            'bridges': [sorted(int(v) for v in e) for e, age in graph.edges.items() if age == BRIDGE] if graph else []}})
        print(f"{plant_id}: {summary['frames_valid']}/{summary['frames']} frame [{summary['views']}], "
              f"objek daun={summary['leaf_objects']} buah={summary['fruit_objects']} titik daun/buah/polybag/tanah="
              f"{summary.get('leaf_points', 0)}/{summary.get('fruit_points', 0)}/"
              f"{summary.get('polybag_points', 0)}/{summary.get('soil_points', 0)} lantai={summary['ground']}")

    map_yaml = Path(registry_doc['map_yaml']).expanduser()
    if not map_yaml.is_file():
        # Registry dibuat di mesin lain (path absolut lama): pakai peta bernama sama di samping registry.
        beside = Path(args.registry).expanduser().resolve().parent / map_yaml.name
        if beside.is_file():
            map_yaml = beside
    meta, img, obstacles = map_obstacles(map_yaml)
    grey = np.full((len(obstacles), 3), 110, dtype=np.uint8)
    all_points = np.concatenate(clouds + [obstacles]).astype(np.float32)
    write_ply(out / 'semantic_map.ply', all_points, np.concatenate(class_colours + [grey]).astype(np.uint8))
    write_ply(out / 'semantic_map_rgb.ply', all_points, np.concatenate(colours + [grey]).astype(np.uint8))
    # Titik berwarna menurut stasiun (biru muda = depan, magenta = seberang) untuk memeriksa hasil fusi dua sisi.
    st_clouds = station_front + station_back
    if st_clouds:
        st_colours = [np.tile(np.array(STATION_BGR['depan'], dtype=np.uint8), (len(c), 1)) for c in station_front] + \
                     [np.tile(np.array(STATION_BGR['seberang'], dtype=np.uint8), (len(c), 1)) for c in station_back]
        write_ply(out / 'semantic_map_stations.ply', np.concatenate(st_clouds + [obstacles]).astype(np.float32),
                  np.concatenate(st_colours + [grey]).astype(np.uint8))
    (out / 'semantic_map.json').write_text(json.dumps({
        'format': 'mrm1_semantic_plant_map/v1', 'frame_id': 'map', 'map_yaml': str(map_yaml),
        'registry': str(Path(args.registry).expanduser()),
        'unscanned': sorted(set(registry) - set(results)), 'plants': doc}, indent=2))
    # Fokus semantic map: jumlah objek & titik per kelas.  Metrik kanopi lama tetap di semantic_map.json.
    keys = ['id', 'x', 'y', 'frames', 'frames_valid', 'views', 'ground', 'leaf_objects', 'fruit_objects',
            'gng_nodes', 'gng_edges', 'gng_bridges', 'gng_pieces_before_bridge', 'gng_mean_degree', 'gng_mean_edge_m',
            'canopy_volume_m3', 'gng_nodes_per_m3',
            'leaf_voxels_merged', 'leaf_boxes', 'fruit_boxes',
            'leaf_points', 'fruit_points', 'polybag_points', 'soil_points', 'canopy_height_m', 'model_frame',
            'stations', 'opp_leaf_points', 'opp_fruit_points', 'opp_polybag_points', 'icp_accepted', 'icp_fitness', 'icp_rmse_m']
    with open(out / 'plants.csv', 'w', newline='') as handle:
        writer = csv.DictWriter(handle, fieldnames=keys, extrasaction='ignore')
        writer.writeheader()
        writer.writerows(results[k] for k in sorted(results))
    cv2.imwrite(str(out / 'map_annotated.png'), draw_map(meta, img, registry_doc['plants'], results, args.scale))
    missing = sorted(set(registry) - set(results))
    print(f'{len(results)}/{len(registry)} tanaman masuk peta; belum: {", ".join(missing) if missing else "-"}')
    print(f'Keluaran: {out}')


if __name__ == '__main__':
    main()
