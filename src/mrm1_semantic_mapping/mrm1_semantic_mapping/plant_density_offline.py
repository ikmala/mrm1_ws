#!/usr/bin/env python3
"""Uji offline kerimbunan tanaman: box (daun/buah/polybag) -> SAM box-prompt -> 3-D -> DBL-GNG.

  ros2 run mrm1_semantic_mapping plant_density_offline [~/mrm1_ws/captures | <snapshot>]

Tanpa ROS, robot, maupun kamera: membaca snapshot dari rgbd_snapshot
(rgb_full.png, depth_m.npy, camera_info.json) dan box dari labels_yolo.txt
(labeler manual), atau dari YOLO dengan --model <best.pt> (box prediksi
disimpan ke labels_pred.txt, keluaran ke analysis_pred/).

SAM hanya dipakai DI DALAM box untuk membuang background, tidak pernah
otomatis pada seluruh gambar.  Satu polybag = satu tanaman; daun dan buah
dikelompokkan ke polybag dengan pusat horizontal terdekat.

Keluaran per snapshot di <snapshot>/analysis/ (overlay, ply, graph, metrics)
dan ringkasan semua snapshot di <captures>/analysis_summary.csv.

Daun/buah dibagi ke polybag terdekat secara horizontal di 3-D (depth + bidang lantai),
bukan per kolom gambar, agar polybag baris belakang tidak "mencuri" daun tanaman depan.

Folder misi plant_scan (<misi>/<plant_id>/<stamp>/ + scan.json) dicari rekursif.
Untuk scan seperti itu, tanaman target = polybag utuh paling dekat ke tengah
gambar; metrics.json juga menyimpan posisi 3-D polybag dan bidang lantai yang
dipakai semantic_plant_map untuk menaruh tanaman di peta 2D.
"""
import argparse
import csv
import json
import os
from pathlib import Path

import cv2
import numpy as np

from .dbl_gng import BRIDGE, connect_components, fit_dense
from .soil_geometry import soil_inside_bag, SOIL_VALIDATION

# Urutan kelas = model YOLO 4 kelas (runs/melon_4cls); model 3 kelas lama tetap terbaca (tanpa kelas 3).
CLASSES = ['daun', 'buah', 'polybag', 'tanah']
LEAF, FRUIT, POLYBAG, SOIL = 0, 1, 2, 3
# Tanah wajib dideteksi dan diverifikasi di bukaan polybag yang terlihat langsung.
SOIL_BGR = (19, 69, 139)
COLOURS_BGR = [(80, 175, 76), (0, 152, 255), (203, 134, 121), SOIL_BGR]


def load_boxes(path, width, height):
    boxes = []
    if not path.is_file():
        return boxes
    for line in path.read_text().split('\n'):
        parts = line.split()
        if len(parts) != 5:
            continue
        c, cx, cy, w, h = int(parts[0]), *map(float, parts[1:])
        boxes.append((c, (cx - w / 2) * width, (cy - h / 2) * height,
                      (cx + w / 2) * width, (cy + h / 2) * height))
    return boxes


def segmentation_masks(result, shape):
    """Return instance masks in the same order as Ultralytics result boxes."""
    if result.masks is None:
        if len(result.boxes):
            raise ValueError('Model segmentasi mengembalikan box tanpa mask.')
        return []
    data = result.masks.data.cpu().numpy()
    if len(data) != len(result.boxes):
        raise ValueError('Jumlah mask dan box segmentasi tidak cocok.')
    h, w = shape
    # Ultralytics normal inference keeps masks at letterboxed inference resolution.
    # Decode one instance at a time: full-resolution retina masks can exhaust 4 GB GPU
    # and hundreds of MB RAM for a frame containing many leaves.
    import torch
    from ultralytics.utils.ops import scale_masks
    input_shape = result.orig_img.shape[:2]
    scaled = []
    for mask, conf in zip(data, result.boxes.conf.cpu().numpy()):
        full = scale_masks(torch.from_numpy(mask[None, None]).float(), input_shape,
                           padding=True)[0, 0].numpy()
        if (h, w) != input_shape:
            full = cv2.resize(full, (w, h), interpolation=cv2.INTER_NEAREST)
        scaled.append((full > 0.5, float(conf)))
    return scaled


class BoxSam:
    def __init__(self, checkpoint, model_type='vit_b', device='cuda'):
        import torch
        from segment_anything import SamPredictor, sam_model_registry
        if device == 'cuda' and not torch.cuda.is_available():
            device = 'cpu'
        model = sam_model_registry[model_type](checkpoint=str(checkpoint))
        model.to(device=device)
        self.predictor = SamPredictor(model)

    def masks(self, rgb, boxes):
        self.predictor.set_image(rgb)
        out = []
        for _c, x0, y0, x1, y1 in boxes:
            masks, scores, _ = self.predictor.predict(
                box=np.array([x0, y0, x1, y1], dtype=np.float32), multimask_output=True)
            mask = masks[int(np.argmax(scores))].copy()
            # SAM kadang melebar ke daun tetangga; potong tegas di batas box.
            clip = np.zeros_like(mask)
            clip[int(max(0, y0)):int(np.ceil(y1)), int(max(0, x0)):int(np.ceil(x1))] = True
            out.append((mask & clip, float(scores.max())))
        return out


class MobileBoxSam:
    """MobileSAM (ultralytics SAMPredictor + mobile_sam.pt), mengikuti plant-recon-viewpoints (YoloPromptSam):
    kotak deteksi YOLO melon menjadi prompt, MobileSAM membuat mask per kotak.  Seperti repo, mask DAUN
    disaring warna hijau (HSV H 30..90, S>=50, V>=25) karena SAM bocor ke latar di sela daun tipis.  Buah melon
    juga hijau, jadi saringan merah apel di repo tidak dipakai; mask buah, polybag, tanah murni MobileSAM.
    Antarmuka sama dengan BoxSam: masks(rgb, boxes) -> [(mask bool HxW, skor)]."""

    def __init__(self, checkpoint, device='cuda', imgsz=1024, gate_leaf=True):
        import torch
        from ultralytics.models.sam import Predictor as SAMPredictor
        if device == 'cuda' and not torch.cuda.is_available():
            device = 'cpu'
        self.pred = SAMPredictor(overrides=dict(conf=0.25, task='segment', mode='predict', imgsz=int(imgsz),
                                                model=str(checkpoint), save=False, verbose=False,
                                                device=0 if device == 'cuda' else 'cpu'))
        self.gate_leaf = gate_leaf
        self.batch = max(1, int(os.environ.get('MRM1_MOBILESAM_BATCH', '8')))

    @staticmethod
    def green(rgb):
        hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
        h, s, v = (hsv[..., i].astype(np.int16) for i in range(3))
        return (h >= 30) & (h <= 90) & (s >= 50) & (v >= 25)

    def masks(self, rgb, boxes):
        if not boxes:
            return []
        hgt, wid = rgb.shape[:2]
        import torch
        self.pred.set_image(cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))     # fitur gambar dihitung SEKALI
        prompts = [[x0, y0, x1, y1] for _c, x0, y0, x1, y1 in boxes]
        data, conf = [], []
        # Prompt diproses per kelompok kecil: GPU 4 GB kehabisan memori bila puluhan kotak daun didekode sekaligus.
        for i in range(0, len(prompts), self.batch):
            chunk = prompts[i:i + self.batch]
            with torch.inference_mode():
                res = self.pred(bboxes=chunk)
            if res and res[0].masks is not None and len(res[0].masks.data) == len(chunk):
                data.extend(m > 0.5 for m in res[0].masks.data.cpu().numpy())
                c = res[0].boxes.conf.cpu().numpy() if res[0].boxes is not None and len(res[0].boxes) == len(chunk) else np.ones(len(chunk))
                conf.extend(float(x) for x in c)
            else:
                data.extend(np.zeros((hgt, wid), bool) for _ in chunk)
                conf.extend(0.0 for _ in chunk)
            del res
            if torch.cuda.is_available():
                torch.cuda.empty_cache()
        self.pred.reset_image()
        green = self.green(rgb) if self.gate_leaf else None
        out = []
        for i, (c, x0, y0, x1, y1) in enumerate(boxes):
            if i >= len(data):
                out.append((np.zeros((hgt, wid), bool), 0.0))
                continue
            mask = np.asarray(data[i], bool)
            if mask.shape != (hgt, wid):
                mask = cv2.resize(mask.astype(np.uint8), (wid, hgt), interpolation=cv2.INTER_NEAREST) > 0
            clip = np.zeros_like(mask)                       # potong tegas di batas kotak (seperti BoxSam / repo _clip)
            clip[int(max(0, y0)):int(np.ceil(y1)) + 1, int(max(0, x0)):int(np.ceil(x1)) + 1] = True
            mask &= clip
            if green is not None and CLASSES[c] == 'daun':
                mask &= green
            out.append((mask, float(conf[i])))
        return out


def assign_plants(boxes):
    """Indeks tanaman tiap box: polybag terdekat secara horizontal (atau 0 bila tanpa polybag)."""
    bags = [(i, (b[1] + b[3]) / 2) for i, b in enumerate(boxes) if b[0] == POLYBAG]
    if not bags:
        return [0] * len(boxes), 1
    bags.sort(key=lambda item: item[1])
    plant_of_box = {}
    for plant, (i, _) in enumerate(bags):
        plant_of_box[i] = plant
    centres = np.array([cx for _, cx in bags])
    assignment = []
    for i, b in enumerate(boxes):
        if i in plant_of_box:
            assignment.append(plant_of_box[i])
        else:
            assignment.append(int(np.argmin(np.abs(centres - (b[1] + b[3]) / 2))))
    return assignment, len(bags)


def assign_plants_3d(boxes, plants, item_xyz, bag_xyz, up, max_dist=None):
    """Pindahkan daun/buah ke polybag terdekat secara HORIZONTAL di ruang 3-D (bidang lantai).

    Pembagian per gambar (assign_plants) memasukkan daun tanaman depan ke polybag baris
    belakang yang kebetulan sejajar di gambar.  Di 3-D keduanya terpisah >1 m.  Nomor
    tanaman tetap dari assign_plants; box tanpa depth valid memakai hasil per gambar.
    Daun/buah > max_dist m dari polybag mana pun (mis. tanaman di luar kaca) diberi -1
    dan tidak dihitung ke tanaman mana pun.
    """
    if not bag_xyz:
        return plants
    up = np.asarray(up, dtype=np.float64)
    bag_ids = list(bag_xyz)
    bags = np.array([bag_xyz[i] for i in bag_ids], dtype=np.float64)
    out = list(plants)
    for i, xyz in item_xyz.items():
        diff = np.asarray(xyz, dtype=np.float64) - bags
        horizontal = diff - np.outer(diff @ up, up)
        dist = np.linalg.norm(horizontal, axis=1)
        nearest = int(np.argmin(dist))
        out[i] = -1 if max_dist is not None and dist[nearest] > max_dist else plants[bag_ids[nearest]]
    return out


def project(mask_full, depth, k_depth, factor, rgb_full, depth_band):
    """Mask resolusi penuh -> titik 3-D pada resolusi depth (desimasi stride sama dengan Jetson).

    Hanya piksel dalam +-depth_band dari median depth mask yang dipakai: tepi
    mask SAM dan lubang di antara daun membawa depth latar belakang (meter di
    belakang objek) yang akan menggelembungkan siluet kanopi.
    """
    mask = mask_full[::factor, ::factor][:depth.shape[0], :depth.shape[1]]
    valid = mask & np.isfinite(depth)
    if valid.any():
        median = float(np.median(depth[valid]))
        valid &= np.abs(depth - median) <= depth_band
    v, u = np.nonzero(valid)
    z = depth[v, u]
    fx, fy, cx, cy = k_depth[0], k_depth[4], k_depth[2], k_depth[5]
    points = np.column_stack(((u - cx) * z / fx, (v - cy) * z / fy, z)).astype(np.float32)
    colours = rgb_full[v * factor, u * factor]
    # Luas permukaan nyata satu piksel depth pada jarak z (bidang menghadap kamera).
    pixel_area = (z / fx) * (z / fy)
    return points, colours, float(pixel_area.sum()), int(mask.sum()), int(valid.sum())


def fit_ground_plane(depth, k_depth, max_tilt_deg, bag_points=(), bag_height=(0.0, 0.45),
                     min_inlier_fraction=0.12, iterations=400, inlier_m=0.02, seed=0, max_points=None):
    """RANSAC bidang lantai di frame optik (x kanan, y bawah, z depan).

    Normal dibatasi <= max_tilt_deg dari arah atas kamera datar (0,-1,0) supaya
    dinding/kaca di depan kamera tidak terpilih, dan (bila ada) median tiap
    polybag harus berada bag_height m di atas bidang -- lantai di luar kaca atau
    bidang lain tidak lolos.  Kembali (normal ke atas, d, fraksi inlier) dengan
    tinggi titik di atas lantai = normal.p + d, atau None (lantai tidak terlihat).
    """
    bag_points = np.asarray(bag_points, dtype=np.float64).reshape(-1, 3)
    v, u = np.nonzero(np.isfinite(depth[::2, ::2]) & (depth[::2, ::2] < 4.0))
    if len(v) < 500:
        return None
    z = depth[::2, ::2][v, u]
    fx, fy, cx, cy = k_depth[0], k_depth[4], k_depth[2], k_depth[5]
    pts = np.column_stack(((u * 2 - cx) * z / fx, (v * 2 - cy) * z / fy, z))
    rng = np.random.default_rng(seed)
    if max_points and len(pts) > max_points:
        # Sampel acak: cukup untuk "ada lantai atau tidak" secara realtime (pemandu plant_scan).
        pts = pts[rng.choice(len(pts), max_points, replace=False)]
    cos_max = np.cos(np.radians(max_tilt_deg))
    best = (0, None)
    for _ in range(iterations):
        a, b, c = pts[rng.choice(len(pts), 3, replace=False)]
        normal = np.cross(b - a, c - a)
        norm = np.linalg.norm(normal)
        if norm < 1e-9:
            continue
        normal /= norm
        if normal[1] > 0:
            normal = -normal
        if -normal[1] < cos_max:
            continue
        d = -float(normal @ a)
        heights = bag_points @ normal + d
        if len(heights) and not ((heights >= bag_height[0]) & (heights <= bag_height[1])).all():
            continue
        inliers = int((np.abs(pts @ normal + d) < inlier_m).sum())
        if inliers > best[0]:
            best = (inliers, (normal, d))
    # Lantai yang benar-benar terlihat mengisi >=12% titik; bidang kecil = tebakan, lebih baik fallback.
    if best[1] is None or best[0] < min_inlier_fraction * len(pts):
        return None
    normal, d = best[1]
    # Perhalus dengan least squares pada inlier.
    inl = pts[np.abs(pts @ normal + d) < inlier_m]
    centre = inl.mean(axis=0)
    normal = np.linalg.svd(inl - centre, full_matrices=False)[2][2]
    if normal[1] > 0:
        normal = -normal
    d = -float(normal @ centre)
    heights = bag_points @ normal + d
    if len(heights) and not ((heights >= bag_height[0]) & (heights <= bag_height[1])).all():
        normal, d = best[1]
    return normal, d, best[0] / len(pts)


def pick_target(boxes, plants, width, truncated, bag_depth):
    """Tanaman target scan = polybag utuh di barisan terdepan yang pusatnya paling dekat tengah gambar.

    Barisan terdepan = median depth polybag <= 0.3 m di belakang polybag terdekat, supaya
    polybag baris belakang yang kebetulan di tengah gambar tidak terpilih (bag_depth: plant -> m).
    """
    cands = [(plants[i], b) for i, b in enumerate(boxes)
             if b[0] == POLYBAG and not truncated[plants[i]] and plants[i] in bag_depth]
    if not cands:
        return None
    nearest = min(bag_depth[p] for p, _ in cands)
    front = [(p, b) for p, b in cands if bag_depth[p] <= nearest + 0.3]
    return min(front, key=lambda item: abs((item[1][1] + item[1][3]) / 2 - width / 2))[0]


def add_virtual_polybag(boxes, masks, bag_xyz, width, height):
    """Polybag target tertutup daun/lengan: sisipkan polybag virtual di tengah dua tetangga.

    Hanya bila polybag barisan terdepan yang paling tengah jauh dari tengah gambar (>20% lebar)
    dan ada tetangga barisan terdepan di kiri DAN kanan.  Posisi 3-D = rata-rata kedua tetangga
    (tanaman sebaris berjarak rata).  Kembali indeks box virtual atau None.
    """
    if not bag_xyz:
        return None
    nearest = min(xyz[2] for xyz in bag_xyz.values())
    front = [i for i, xyz in bag_xyz.items() if xyz[2] <= nearest + 0.3]
    centre = lambda i: (boxes[i][1] + boxes[i][3]) / 2
    if min(abs(centre(i) - width / 2) for i in front) <= 0.2 * width:
        return None
    left = [i for i in front if centre(i) < width / 2]
    right = [i for i in front if centre(i) > width / 2]
    if not left or not right:
        return None
    lft, rgt = max(left, key=centre), min(right, key=centre)
    x0, x1 = boxes[lft][3], boxes[rgt][1]
    if x1 - x0 < 0.1 * width:
        mid = (centre(lft) + centre(rgt)) / 2
        x0, x1 = mid - 0.05 * width, mid + 0.05 * width
    boxes.append((POLYBAG, x0, min(boxes[lft][2], boxes[rgt][2]), x1, height - 1))
    masks.append((np.zeros_like(masks[lft][0]), 0.0))
    index = len(boxes) - 1
    bag_xyz[index] = [(a + b) / 2 for a, b in zip(bag_xyz[lft], bag_xyz[rgt])]
    return index


def sweep_reference(snapshot, scan, out_name):
    """Untuk frame non-acuan dari sapuan tilt: metrics.json frame acuan (sudut paling bawah) sapuan yang sama."""
    if not scan or not scan.get('sweep_id') or scan.get('reference'):
        return None
    for other in snapshot.parent.glob('*/scan.json'):
        try:
            ref = json.loads(other.read_text())
        except (OSError, ValueError):
            continue
        if ref.get('sweep_id') == scan['sweep_id'] and ref.get('reference'):
            metrics = other.parent / out_name / 'metrics.json'
            if metrics.is_file():
                return {'scan': ref, 'metrics': json.loads(metrics.read_text()), 'dir': other.parent.name}
    return None


def rot_x(a):
    return np.array([[1.0, 0.0, 0.0], [0.0, np.cos(a), -np.sin(a)], [0.0, np.sin(a), np.cos(a)]])


def pitch_of(normal_up_cam):
    """Sudut menunduk kamera (rad) dari normal lantai frame optik: n = (0, -cos a, -sin a)."""
    return float(np.arctan2(-normal_up_cam[2], -normal_up_cam[1]))


def tilt_rotation(ref_tilt_deg, tilt_deg, scale=1.0):
    """Rotasi frame optik acuan -> frame optik sudut lain (robot diam, hanya servo tilt berubah).

    Menunduk alpha turun saat sudut servo naik: p_i = Rx(alpha_i - alpha_ref) p_ref dengan
    alpha_i - alpha_ref = scale * (servo_ref - servo_i).  scale < 1 bila kamera berputar lebih sedikit
    dari perintah servo (uji 2026-10-20: servo 45->55 = 8,5 derajat terukur -> 0,85).  Offset poros
    servo terhadap lensa (beberapa cm) diabaikan.
    """
    return rot_x(np.radians(scale * (ref_tilt_deg - tilt_deg)))


def voxel_downsample(points, colours, size):
    if len(points) == 0:
        return points, colours
    _, first = np.unique(np.floor(points / size).astype(np.int32), axis=0, return_index=True)
    first.sort()
    return points[first], colours[first]


def write_ply(path, points, colours_bgr):
    vertex = np.empty(len(points), dtype=[('x', '<f4'), ('y', '<f4'), ('z', '<f4'),
                                          ('red', 'u1'), ('green', 'u1'), ('blue', 'u1')])
    vertex['x'], vertex['y'], vertex['z'] = points[:, 0], points[:, 1], points[:, 2]
    vertex['red'], vertex['green'], vertex['blue'] = colours_bgr[:, 2], colours_bgr[:, 1], colours_bgr[:, 0]
    header = ('ply\nformat binary_little_endian 1.0\n'
              f'element vertex {len(points)}\n'
              'property float x\nproperty float y\nproperty float z\n'
              'property uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n')
    with open(path, 'wb') as handle:
        handle.write(header.encode('ascii'))
        handle.write(vertex.tobytes())


def canopy_metrics(points, leaf_area_m2, graph, voxel_size):
    """Metrik kerimbunan dari titik daun (frame kamera: x kanan, y bawah, z depan)."""
    if len(points) < 3:
        return {}
    lo, hi = np.percentile(points, 2, axis=0), np.percentile(points, 98, axis=0)
    extent = np.maximum(hi - lo, voxel_size)
    # Siluet kanopi = convex hull proyeksi x-y (bidang menghadap kamera).
    hull = cv2.convexHull((points[:, :2] * 1000.0).astype(np.float32))
    silhouette_m2 = float(cv2.contourArea(hull)) / 1e6
    volume = float(np.prod(extent))
    nodes, edges = graph.positions, graph.edges
    degree = np.zeros(max(nodes) + 1 if nodes else 1)
    lengths = []
    for edge, age in edges.items():
        if age == BRIDGE:
            continue  # jembatan antar potongan graf bukan jarak daun sebenarnya
        a, b = tuple(edge)
        degree[a] += 1
        degree[b] += 1
        lengths.append(float(np.linalg.norm(nodes[a] - nodes[b])))
    node_degree = degree[list(nodes)] if nodes else np.zeros(0)
    return {
        'leaf_area_m2': round(leaf_area_m2, 4),
        'canopy_silhouette_m2': round(silhouette_m2, 4),
        # Proporsi siluet kanopi yang tertutup daun (bisa >1 bila daun bertumpuk di depth).
        'leaf_cover_ratio': round(leaf_area_m2 / silhouette_m2, 4) if silhouette_m2 > 0 else None,
        'canopy_extent_m': [round(float(e), 3) for e in extent],
        'canopy_volume_m3': round(volume, 5),
        'leaf_voxels': int(len(points)),
        'voxel_fill_ratio': round(len(points) * voxel_size ** 3 / volume, 5),
        'gng_nodes': len(nodes),
        'gng_edges': len(lengths),
        'gng_bridges': sum(1 for age in edges.values() if age == BRIDGE),
        'gng_mean_degree': round(float(node_degree.mean()), 3) if len(node_degree) else 0.0,
        'gng_mean_edge_m': round(float(np.mean(lengths)), 4) if lengths else None,
        'gng_nodes_per_m3': round(len(nodes) / volume, 2),
    }


def draw(rgb_full, boxes, masks, plants, graphs, k_full):
    vis = rgb_full.copy()
    for (c, x0, y0, x1, y1), (mask, _), plant in zip(boxes, masks, plants):
        if c == SOIL and not mask.any():
            continue
        colour = np.array(COLOURS_BGR[c], dtype=np.float32)
        vis[mask] = (0.45 * vis[mask] + 0.55 * colour).astype(np.uint8)
        cv2.rectangle(vis, (int(x0), int(y0)), (int(x1), int(y1)), COLOURS_BGR[c], 3)
        cv2.putText(vis, f'{CLASSES[c]} {"luar" if plant < 0 else f"P{plant}"}', (int(x0) + 4, int(y0) + 28),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.9, COLOURS_BGR[c], 2)
    fx, fy, cx, cy = k_full[0], k_full[4], k_full[2], k_full[5]
    for graph in graphs.values():
        pix = {n: (int(fx * p[0] / p[2] + cx), int(fy * p[1] / p[2] + cy))
               for n, p in graph.positions.items() if p[2] > 0}
        for edge, age in graph.edges.items():
            a, b = tuple(edge)
            if a in pix and b in pix:
                # Oranye = edge DBL-GNG; biru muda tipis = jembatan antar potongan satu tanaman.
                cv2.line(vis, pix[a], pix[b], (255, 200, 80) if age == BRIDGE else (0, 140, 255),
                         2 if age == BRIDGE else 3)
        for p in pix.values():
            cv2.circle(vis, p, 7, (0, 255, 255), -1)
    return vis


def class_map(yolo):
    """id kelas model -> id kelas pipeline (CLASSES), berdasarkan NAMA kelas (tidak peka huruf besar).
    Model yang dilatih dengan urutan kelas lain (mis. 0 Buah, 1 Daun) tetap benar; tanpa nama = identitas."""
    names = getattr(yolo, 'names', None) or {}
    out = {}
    for model_id, name in dict(names).items():
        key = str(name).strip().lower()
        if key in CLASSES:
            out[int(model_id)] = CLASSES.index(key)
    return out if len(out) == len(CLASSES) else {i: i for i in range(len(CLASSES))}


def predict_primary(yolo, image, imgsz, conf):
    # Ultralytics retains the previous predict() classes filter on the same model.
    return yolo.predict(image, imgsz=imgsz, conf=conf, classes=None,
                        device=0, verbose=False)[0]


FRUIT_R_PRIOR, FRUIT_R_MIN, FRUIT_R_MAX = 0.085, 0.06, 0.12      # m; melon radius prior and plausible range


def fruit_centre(surface_xyz, mask, fx_full):
    """Pusat buah dari titik permukaan yang terlihat (median depth mask).

    Median titik mask ada di PERMUKAAN depan buah, bias ~satu radius ke arah kamera; dari stasiun seberang biasnya
    berlawanan, sehingga satu melon terhitung dua objek.  Pusat = permukaan + R sepanjang sinar kamera, R dari ukuran
    mask (R = z * r_px / fx, r_px dari luas mask).  Mask yang tertutup daun mengecil: R di luar rentang wajar diganti
    prior (0,085 m).  Hanya untuk kelas buah."""
    surface = np.asarray(surface_xyz, dtype=np.float64)
    z = float(surface[2])
    if z <= 0.1:
        return surface
    r_est = z * np.sqrt(float(np.count_nonzero(mask)) / np.pi) / float(fx_full)
    radius = r_est if FRUIT_R_MIN <= r_est <= FRUIT_R_MAX else FRUIT_R_PRIOR
    return surface + radius * surface / np.linalg.norm(surface)


def analyse(snapshot, sam, args):
    rgb_full = cv2.imread(str(snapshot / 'rgb_full.png'))
    depth = np.load(snapshot / 'depth_m.npy')
    info = json.loads((snapshot / 'camera_info.json').read_text())
    k_depth, k_full = info['depth_and_rgb']['k'], info['rgb_full']['k']
    factor = round(rgb_full.shape[1] / depth.shape[1])
    seg_masks = None
    if args.yolo is not None:
        res = predict_primary(args.yolo, rgb_full, args.imgsz, args.conf)
        h, w = rgb_full.shape[:2]
        if args.segment:
            seg_masks = segmentation_masks(res, (h, w))
        cmap = class_map(args.yolo)
        lines = [f'{cmap.get(int(c), int(c))} {(x0 + x1) / 2 / w:.6f} {(y0 + y1) / 2 / h:.6f} {(x1 - x0) / w:.6f} {(y1 - y0) / h:.6f}'
                 for (x0, y0, x1, y1), c in zip(res.boxes.xyxy.cpu().numpy(), res.boxes.cls.cpu().numpy())]
        # Keep trained-scale bag anchors. A second, finer pass may propose
        # small soil patches; it must not replace bag detection or bypass geometry.
        soil_imgsz = getattr(args, 'soil_imgsz', 0)
        if soil_imgsz and soil_imgsz != args.imgsz:
            fine = args.yolo.predict(rgb_full, imgsz=soil_imgsz, conf=args.conf,
                                     classes=[next(m for m, p in cmap.items() if p == SOIL)], device=0, verbose=False)[0]
            lines.extend(f'{SOIL} {(x0+x1)/2/w:.6f} {(y0+y1)/2/h:.6f} '
                         f'{(x1-x0)/w:.6f} {(y1-y0)/h:.6f}'
                         for x0,y0,x1,y1 in fine.boxes.xyxy.cpu().numpy())
            if args.segment:
                seg_masks.extend(segmentation_masks(fine, (h, w)))
        (snapshot / args.labels).write_text(
            '\n'.join(lines) + ('\n' if lines else ''))
    boxes = load_boxes(snapshot / args.labels, rgb_full.shape[1], rgb_full.shape[0])
    scan_file = snapshot / 'scan.json'
    scan = json.loads(scan_file.read_text()) if scan_file.is_file() else None
    ref = sweep_reference(snapshot, scan, args.out_name)
    if ref is not None:
        # Sudut tengah/atas: polybag & lantai diambil dari frame acuan (diputar), bukan deteksi di sini.
        keep = [i for i, b in enumerate(boxes) if b[0] != POLYBAG]
        boxes = [boxes[i] for i in keep]
        if seg_masks is not None:
            seg_masks = [seg_masks[i] for i in keep]
    if not boxes:
        return None
    masks = seg_masks if seg_masks is not None else sam.masks(cv2.cvtColor(rgb_full, cv2.COLOR_BGR2RGB), boxes)
    # Median titik permukaan depan tiap polybag (frame optik), jangkar posisi tanaman di peta.
    bag_xyz = {}
    for i, b in enumerate(boxes):
        if b[0] == POLYBAG:
            pts = project(masks[i][0], depth, k_depth, factor, rgb_full, args.depth_band)[0]
            if len(pts):
                bag_xyz[i] = [float(v) for v in np.median(pts, axis=0)]
    # Satu polybag fisik kadang terdeteksi sebagai beberapa box (model 4 kelas): box polybag yang
    # pusat 3-D-nya < bag_merge_m (bidang x-z kamera) digabung ke box terbesar (mask di-OR).
    keep, drop = [], set()
    for i in sorted(bag_xyz, key=lambda j: -(boxes[j][3] - boxes[j][1]) * (boxes[j][4] - boxes[j][2])):
        twin = next((k for k in keep if np.hypot(bag_xyz[k][0] - bag_xyz[i][0],
                                                 bag_xyz[k][2] - bag_xyz[i][2]) < args.bag_merge_m), None)
        if twin is None:
            keep.append(i)
            continue
        drop.add(i)
        b0, b1 = boxes[twin], boxes[i]
        boxes[twin] = (POLYBAG, min(b0[1], b1[1]), min(b0[2], b1[2]), max(b0[3], b1[3]), max(b0[4], b1[4]))
        masks[twin] = (masks[twin][0] | masks[i][0], max(masks[twin][1], masks[i][1]))
    if drop:
        old_xyz = bag_xyz
        index = [i for i in range(len(boxes)) if i not in drop]
        boxes, masks = [boxes[i] for i in index], [masks[i] for i in index]
        bag_xyz = {new: old_xyz[old] for new, old in enumerate(index) if old in old_xyz}
    virtual_set, ref_target_box, ground, rotation_source = set(), None, None, None
    if ref is not None:
        rm, height, width = ref['metrics'], rgb_full.shape[0], rgb_full.shape[1]
        rot, rotation_source = tilt_rotation(ref['scan']['tilt_deg'], scan['tilt_deg'], args.tilt_scale), 'servo'
        own = fit_ground_plane(depth, k_depth, 75.0)
        if own is not None and rm.get('ground_plane'):
            # Lantai juga terlihat di sudut ini: ukur rotasi sebenarnya (lebih akurat dari perintah servo).
            delta = pitch_of(own[0]) - pitch_of(rm['ground_plane']['normal_up_cam'])
            servo = np.radians(args.tilt_scale * (ref['scan']['tilt_deg'] - scan['tilt_deg']))
            if abs(delta - servo) < np.radians(15):
                rot, rotation_source = rot_x(delta), 'lantai'
        fx, fy, cx, cy = k_full[0], k_full[4], k_full[2], k_full[5]
        for row in rm['plants']:
            if not row.get('polybag_cam_xyz'):
                continue
            xyz = rot @ np.asarray(row['polybag_cam_xyz'], dtype=np.float64)
            # Box gambar hanya untuk pengelompokan per kolom & overlay; dijepit di dalam gambar.
            u = fx * xyz[0] / xyz[2] + cx if xyz[2] > 0.1 else (0 if xyz[0] < 0 else width)
            v = fy * xyz[1] / xyz[2] + cy if xyz[2] > 0.1 else height
            u = float(np.clip(u, 80, width - 80))
            v = float(np.clip(v, 40, height - 1))
            boxes.append((POLYBAG, u - 60, max(0.0, v - 80), u + 60, v))
            masks.append((np.zeros(rgb_full.shape[:2], dtype=bool), 0.0))
            index = len(boxes) - 1
            bag_xyz[index] = [float(c) for c in xyz]
            virtual_set.add(index)
            if row['plant'] == rm.get('target_plant'):
                ref_target_box = index
        if rm.get('ground_plane'):
            g = rm['ground_plane']
            ground = (rot @ np.asarray(g['normal_up_cam']), float(g['d']), float(g['inlier_fraction']))
    else:
        virtual = add_virtual_polybag(boxes, masks, bag_xyz, rgb_full.shape[1], rgb_full.shape[0]) if scan else None
        if virtual is not None:
            virtual_set.add(virtual)
        ground = fit_ground_plane(depth, k_depth, args.max_tilt_deg, list(bag_xyz.values()))
    plants, n_plants = assign_plants(boxes)
    item_xyz = {}
    for i, b in enumerate(boxes):
        if b[0] != POLYBAG:
            pts = project(masks[i][0], depth, k_depth, factor, rgb_full, args.depth_band)[0]
            if len(pts):
                item_xyz[i] = np.median(pts, axis=0)
                if b[0] == FRUIT:
                    item_xyz[i] = fruit_centre(item_xyz[i], masks[i][0], k_full[0])
    plants = assign_plants_3d(boxes, plants, item_xyz, bag_xyz,
                              ground[0] if ground is not None else (0.0, -1.0, 0.0), args.max_leaf_dist)
    # Polybag menyentuh tepi gambar = tanaman hanya terlihat sebagian; metriknya tidak valid.
    edge = args.edge_margin_px
    truncated = [any(b[1] <= edge or b[3] >= rgb_full.shape[1] - edge
                     for i, b in enumerate(boxes) if plants[i] == plant and b[0] == POLYBAG)
                 for plant in range(n_plants)]
    bag_depth = {}
    for i, xyz in bag_xyz.items():
        bag_depth.setdefault(plants[i], xyz[2])
    if ref is not None:
        target_plant = plants[ref_target_box] if ref_target_box is not None else None
    else:
        target_plant = pick_target(boxes, plants, rgb_full.shape[1], truncated, bag_depth) \
            if scan or getattr(args, 'select_target', False) else None

    out = snapshot / args.out_name
    out.mkdir(exist_ok=True)
    graphs, rows = {}, []
    for plant in range(n_plants):
        leaf_idx = [i for i, b in enumerate(boxes) if plants[i] == plant and b[0] == LEAF]
        fruit_n = sum(1 for i, b in enumerate(boxes) if plants[i] == plant and b[0] == FRUIT)
        bag_idx = [i for i, b in enumerate(boxes) if plants[i] == plant and b[0] == POLYBAG]
        row = {'snapshot': snapshot.name, 'plant': plant, 'leaf_boxes': len(leaf_idx), 'fruit_boxes': fruit_n,
               'truncated': truncated[plant]}
        row['target'] = plant == target_plant
        if scan:
            row.update(plant_id=scan.get('plant_id'))
        if bag_idx and bag_idx[0] in bag_xyz:
            row['polybag_cam_xyz'] = [round(v, 4) for v in bag_xyz[bag_idx[0]]]
            if bag_idx[0] in virtual_set:
                row['virtual_polybag'] = True
        # Objek semantik (median 3-D tiap box daun/buah, frame optik) untuk dedup lintas sudut di peta.
        row['objects'] = [[CLASSES[boxes[i][0]]] + [round(float(c), 4) for c in item_xyz[i]]
                          for i in leaf_idx + [j for j, b in enumerate(boxes) if plants[j] == plant and b[0] == FRUIT]
                          if i in item_xyz]
        if leaf_idx:
            # Per box: tiap daun punya median depth sendiri sebelum digabung per tanaman.
            parts = [project(masks[i][0], depth, k_depth, factor, rgb_full, args.depth_band)
                     for i in leaf_idx]
            points = np.concatenate([p[0] for p in parts])
            colours = np.concatenate([p[1] for p in parts])
            area = sum(p[2] for p in parts)
            mask_px, valid_px = sum(p[3] for p in parts), sum(p[4] for p in parts)
            points, colours = voxel_downsample(points, colours, args.voxel)
            # DBL-GNG rapat (dbl_gng.fit_dense): node sebanding voxel daun -> kerapatan per tanaman.
            graph, _ = fit_dense(points, args.voxels_per_node, args.gng_min_nodes, args.gng_max_nodes,
                                 args.gng_max_points)
            graph, _ = connect_components(graph)  # satu tanaman = satu graf (jembatan antar potongan)
            graphs[plant] = graph
            write_ply(out / f'plant{plant}_leaf.ply', points, colours)
            (out / f'plant{plant}_gng.json').write_text(json.dumps({
                'nodes': {str(n): [round(float(v), 4) for v in p] for n, p in graph.positions.items()},
                'edges': [sorted(int(v) for v in e) for e in graph.edges]}))
            metrics = canopy_metrics(points, area, graph, args.voxel)
            metrics['leaf_depth_valid_fraction'] = round(valid_px / mask_px, 3) if mask_px else 0.0
            ratio = metrics.get('leaf_cover_ratio')
            metrics['rimbun_provisional'] = (
                None if ratio is None or truncated[plant] or len(leaf_idx) < args.min_leaves
                else bool(ratio >= args.rimbun_threshold))
            row.update(metrics)
        # Buah & polybag juga disimpan sebagai point cloud (untuk semantic map 3-D berwarna kelas);
        # metrik kerimbunan tetap hanya dari daun.  Polybag virtual tidak punya titik.
        # Soil needs an observed bag, a floor plane and support inside its opening.
        # A virtual anchor from another tilt cannot establish a visible opening.
        soil_idx = [i for i, b in enumerate(boxes) if plants[i] == plant and b[0] == SOIL]
        observed_bags = [i for i in bag_idx if i not in virtual_set]
        soil_mask = np.zeros(rgb_full.shape[:2], dtype=bool)
        for i in soil_idx:
            soil_mask |= masks[i][0]
        for i, box in enumerate(boxes):
            if box[0] in (LEAF, FRUIT):
                soil_mask &= ~masks[i][0]
        parts = [project(masks[i][0], depth, k_depth, factor, rgb_full, args.depth_band)[0]
                 for i in observed_bags]
        bag_points = np.concatenate(parts) if parts else np.empty((0, 3))
        pts, cols, *_ = project(soil_mask, depth, k_depth, factor, rgb_full, args.depth_band)
        keep, validation = soil_inside_bag(pts, bag_points, ground, observed=bool(observed_bags))
        accepted_pts, accepted_cols = pts[keep], cols[keep]
        soil_mask[:] = False
        if len(accepted_pts):
            u = np.rint(accepted_pts[:, 0] / accepted_pts[:, 2] * k_depth[0] + k_depth[2]).astype(int)
            v = np.rint(accepted_pts[:, 1] / accepted_pts[:, 2] * k_depth[4] + k_depth[5]).astype(int)
            soil_mask[v * factor, u * factor] = True
        accepted_pts, accepted_cols = voxel_downsample(accepted_pts, accepted_cols, args.voxel)
        # Always overwrite the layer, including an empty layer, to remove stale output.
        write_ply(out / f'plant{plant}_soil.ply', accepted_pts, accepted_cols)
        row.update(soil_boxes=len(soil_idx), soil_voxels=int(len(accepted_pts)),
                   soil_source='yolo_validated' if len(accepted_pts) else 'none',
                   soil_validation=validation)
        for i in soil_idx:
            masks[i] = (masks[i][0] & cv2.dilate(soil_mask.astype(np.uint8),
                         np.ones((factor, factor), np.uint8)).astype(bool), masks[i][1])
        for name, idxs in (('fruit', [i for i, b in enumerate(boxes) if plants[i] == plant and b[0] == FRUIT]),
                           ('polybag', [i for i in bag_idx if i not in virtual_set])):
            parts = [project(masks[i][0] & ~soil_mask, depth, k_depth, factor, rgb_full, args.depth_band)[:2]
                     for i in idxs]
            parts = [part for part in parts if len(part[0])]
            if parts:
                pts, cols = voxel_downsample(np.concatenate([q[0] for q in parts]),
                                             np.concatenate([q[1] for q in parts]), args.voxel)
                write_ply(out / f'plant{plant}_{name}.ply', pts, cols)
                row[f'{name}_voxels'] = int(len(pts))
        rows.append(row)
    cv2.imwrite(str(out / 'overlay.jpg'), draw(rgb_full, boxes, masks, plants, graphs, k_full),
                [cv2.IMWRITE_JPEG_QUALITY, 90])
    (out / 'metrics.json').write_text(json.dumps({
        'format': 'mrm1_plant_density_offline/v1',
        'scan': scan,
        'target_plant': target_plant,
        'sweep_reference': ref['dir'] if ref is not None else None,
        'sweep_rotation': rotation_source if ref is not None else None,
        'ground_plane': None if ground is None else {
            'normal_up_cam': [round(float(v), 5) for v in ground[0]], 'd': round(ground[1], 4),
            'camera_height_m': round(ground[1], 3), 'inlier_fraction': round(ground[2], 3)},
        'rimbun_threshold_leaf_cover_ratio': args.rimbun_threshold,
        'note': 'Ambang rimbun belum dikalibrasi; bandingkan metrik antar tanaman/hari.',
        'mask_source': 'yolo_seg' if args.segment else 'sam',
        'sam_scores' if not args.segment else 'seg_confidences': [round(s, 3) for _, s in masks],
        'plants': rows}, indent=2))
    return rows


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('path', nargs='?', default=str(Path.home() / 'mrm1_ws' / 'captures'))
    parser.add_argument('--labels', default='labels_yolo.txt')
    parser.add_argument('--model', default='', help='YOLO best.pt; bila diisi, box dari YOLO bukan label manual')
    parser.add_argument('--segment', action='store_true', help='pakai mask YOLO-seg langsung tanpa SAM (wajib --model)')
    parser.add_argument('--soil-imgsz', type=int, default=0,
                        help='optional finer soil-only detection; keeps primary bag anchors')
    parser.add_argument('--select-target', action='store_true',
                        help='pilih polybag target untuk snapshot biasa (scan tanah arm)')
    parser.add_argument('--imgsz', type=int, default=640)
    parser.add_argument('--conf', type=float, default=0.25)
    parser.add_argument('--sam-checkpoint', default=str(Path.home() / 'models' / 'sam_vit_b_01ec64.pth'))
    parser.add_argument('--device', default='cuda')
    parser.add_argument('--segmenter', choices=['yolo', 'mobilesam', 'sam'], default='',
                        help='yolo = mask YOLO-seg langsung; mobilesam = kotak YOLO -> MobileSAM (plant-recon-viewpoints); '
                             'sam = kotak -> SAM ViT-B (lama). Kosong = ikuti --segment.')
    parser.add_argument('--mobilesam-checkpoint', default=os.environ.get(
        'MRM1_MOBILESAM', str(Path.home() / 'plant_ws' / 'models' / 'mobile_sam.pt')))
    parser.add_argument('--sam-imgsz', type=int, default=1024)
    parser.add_argument('--voxel', type=float, default=0.01)
    parser.add_argument('--depth-band', type=float, default=0.3,
                        help='meter; titik di luar median+-band per box dibuang')
    parser.add_argument('--gng-min-nodes', type=int, default=8)
    parser.add_argument('--gng-max-nodes', type=int, default=300)
    parser.add_argument('--voxels-per-node', type=float, default=10.0,
                        help='1 node DBL-GNG per N voxel daun (1 cm); 10 ~ satu node tiap +-3 cm daun')
    parser.add_argument('--gng-max-points', type=int, default=6000)
    parser.add_argument('--rimbun-threshold', type=float, default=0.5)
    parser.add_argument('--min-leaves', type=int, default=3,
                        help='tanaman dengan daun lebih sedikit tidak dinilai rimbun')
    parser.add_argument('--edge-margin-px', type=float, default=8.0)
    parser.add_argument('--bag-merge-m', type=float, default=0.18,
                        help='box polybag dengan pusat 3-D lebih dekat dari ini = satu polybag (digabung)')
    parser.add_argument('--tilt-scale', type=float, default=0.85,
                        help='rotasi kamera / perintah servo tilt (kalibrasi 2026-10-20) untuk sudut tanpa lantai')
    parser.add_argument('--max-leaf-dist', type=float, default=0.6,
                        help='m; daun/buah lebih jauh (horizontal) dari semua polybag tidak dihitung')
    parser.add_argument('--max-tilt-deg', type=float, default=50.0,
                        help='batas kemiringan kamera ke bawah saat mencari bidang lantai')
    args = parser.parse_args()
    if args.segmenter == 'yolo':
        args.segment = True
    elif args.segmenter in ('mobilesam', 'sam'):
        args.segment = False
    if args.segmenter == 'mobilesam' and not args.model:
        parser.error('--segmenter mobilesam memerlukan --model (kotak prompt dari YOLO melon)')
    if args.segment and not args.model:
        parser.error('--segment memerlukan --model checkpoint YOLOv8m-seg')

    path = Path(args.path).expanduser()
    snapshots = [path] if (path / 'rgb_full.png').is_file() else \
        sorted(p.parent for p in path.rglob('rgb_full.png'))
    args.yolo, args.out_name = None, 'analysis'
    if args.model:
        from ultralytics import YOLO
        args.yolo = YOLO(args.model)
        if args.segment and args.yolo.task != 'segment':
            parser.error('--segment memerlukan checkpoint YOLO bertipe segmentasi')
        args.labels, args.out_name = ('labels_seg.txt', 'analysis_seg') if args.segment else ('labels_pred.txt', 'analysis_pred')
        if args.segmenter == 'mobilesam':
            args.labels, args.out_name = 'labels_mobilesam.txt', 'analysis_mobilesam'
    if args.segment:
        sam = None
    elif args.segmenter == 'mobilesam':
        sam = MobileBoxSam(args.mobilesam_checkpoint, device=args.device, imgsz=args.sam_imgsz)
    else:
        sam = BoxSam(args.sam_checkpoint, device=args.device)
    all_rows = []
    for snapshot in snapshots:
        rows = analyse(snapshot, sam, args)
        if rows is None:
            print(f'{snapshot.name}: belum ada {args.labels}, dilewati')
            continue
        for row in rows:
            tag = f" [{row['plant_id']}{' TARGET' if row['target'] else ''}]" if 'plant_id' in row else ''
            print(f"{snapshot.name} P{row['plant']}{tag}{' (terpotong)' if row['truncated'] else ''}: "
                  f"daun={row['leaf_boxes']} buah={row['fruit_boxes']} "
                  f"luas_daun={row.get('leaf_area_m2')} m2 tutupan={row.get('leaf_cover_ratio')} "
                  f"gng={row.get('gng_nodes')}n/{row.get('gng_edges')}e rimbun?={row.get('rimbun_provisional')}")
        all_rows.extend(rows)
    if all_rows:
        summary = (path if path.is_dir() and not (path / 'rgb_full.png').is_file() else path.parent) \
            / f'{args.out_name}_summary.csv'
        keys = sorted({k for row in all_rows for k in row}, key=lambda k: (k not in ('snapshot', 'plant'), k))
        with open(summary, 'w', newline='') as handle:
            writer = csv.DictWriter(handle, fieldnames=keys)
            writer.writeheader()
            writer.writerows(all_rows)
        print(f'Ringkasan: {summary}')


if __name__ == '__main__':
    main()
