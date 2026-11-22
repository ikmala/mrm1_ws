"""ICP multi-skala untuk menggabungkan dua stasiun (depan dan seberang) pada model 3-D satu tanaman.

Kedua sisi sudah dalam frame lokal tanaman yang berjangkar pada sumbu polybag dan bidang lantai (roll/pitch terkunci oleh lantai),
jadi koreksi yang wajar hanya yaw dan geser. ICP point-to-point kasar-ke-halus (voxel, jarak korespondensi maksimum):
(0,04 m; 0,10 m) -> (0,02 m; 0,05 m) -> (0,01 m; 0,025 m). Hasil hanya diterima bila lolos semua gerbang; bila tidak, kembali ke
penempatan jangkar (identitas).
"""
from __future__ import annotations

import math

import numpy as np

SCALES = ((0.04, 0.10), (0.02, 0.05), (0.01, 0.025))


def _pcd(points):
    import open3d as o3d
    cloud = o3d.geometry.PointCloud()
    cloud.points = o3d.utility.Vector3dVector(np.ascontiguousarray(points, dtype=np.float64))
    return cloud


def icp_multiscale(src, dst, scales=SCALES, iters=30):
    """Kembalikan (T 4x4 yang memetakan src ke dst, fitness, inlier_rmse) dari tingkat terhalus."""
    import open3d as o3d
    transform = np.eye(4)
    fitness = rmse = 0.0
    for voxel, max_dist in scales:
        a = _pcd(src).voxel_down_sample(voxel)
        b = _pcd(dst).voxel_down_sample(voxel)
        if len(a.points) < 20 or len(b.points) < 20:
            continue
        result = o3d.pipelines.registration.registration_icp(
            a, b, max_dist, transform, o3d.pipelines.registration.TransformationEstimationPointToPoint(),
            o3d.pipelines.registration.ICPConvergenceCriteria(relative_fitness=1e-6, relative_rmse=1e-6, max_iteration=iters))
        transform, fitness, rmse = np.asarray(result.transformation), float(result.fitness), float(result.inlier_rmse)
    return transform, fitness, rmse


def yaw_translation_only(transform):
    """Proyeksikan transformasi ke yaw + translasi. Kembali (T', yaw_deg, roll_deg, pitch_deg)."""
    rot = transform[:3, :3]
    yaw = math.atan2(rot[1, 0], rot[0, 0])
    pitch = math.asin(max(-1.0, min(1.0, -rot[2, 0])))
    roll = math.atan2(rot[2, 1], rot[2, 2])
    out = np.eye(4)
    out[:2, :2] = [[math.cos(yaw), -math.sin(yaw)], [math.sin(yaw), math.cos(yaw)]]
    out[:3, 3] = transform[:3, 3]
    return out, math.degrees(yaw), math.degrees(roll), math.degrees(pitch)


def register_stations(front, back, min_points=300, min_fitness=0.30, max_rmse=0.02, max_shift=0.15,
                      max_yaw_deg=10.0, max_tilt_deg=4.0):
    """Selaraskan titik daun stasiun seberang (`back`) ke stasiun depan (`front`); keduanya (N, 3) di frame lokal depan.

    Kembali (T, info). info['accepted'] False bila ditolak (T = identitas) dengan info['reason']."""
    info = {'accepted': False, 'reason': '', 'front_points': int(len(front)), 'back_points': int(len(back))}
    if len(front) < min_points or len(back) < min_points:
        info['reason'] = 'titik terlalu sedikit'
        return np.eye(4), info
    raw, fitness, rmse = icp_multiscale(back, front)
    constrained, yaw, roll, pitch = yaw_translation_only(raw)
    shift = float(np.linalg.norm(raw[:3, 3]))
    info.update(fitness=round(fitness, 3), rmse_m=round(rmse, 4), shift_m=round(shift, 3), yaw_deg=round(yaw, 2),
                roll_deg=round(roll, 2), pitch_deg=round(pitch, 2))
    if fitness < min_fitness:
        info['reason'] = f'fitness {fitness:.2f} < {min_fitness}'
    elif rmse > max_rmse:
        info['reason'] = f'rmse {rmse * 100:.1f} cm > {max_rmse * 100:.0f} cm'
    elif shift > max_shift:
        info['reason'] = f'geser {shift:.2f} m > {max_shift} m'
    elif abs(yaw) > max_yaw_deg:
        info['reason'] = f'yaw {yaw:.1f} deg > {max_yaw_deg}'
    elif max(abs(roll), abs(pitch)) > max_tilt_deg:
        info['reason'] = f'kemiringan {max(abs(roll), abs(pitch)):.1f} deg > {max_tilt_deg} (lantai seharusnya mengunci)'
    else:
        info['accepted'] = True
        return constrained, info
    return np.eye(4), info


def apply(transform, points):
    points = np.asarray(points, dtype=np.float64)
    if not len(points):
        return points
    return points @ transform[:3, :3].T + transform[:3, 3]
