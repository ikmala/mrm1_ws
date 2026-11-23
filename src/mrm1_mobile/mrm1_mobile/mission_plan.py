"""Rencana misi stasiun untuk mesin misi di Jetson (docs/mesin_misi_jetson.md).  Modul MURNI (tanpa ROS, tanpa I/O).

`aisle_plan` adalah PORT IDENTIK dari mrm1_dashboard/features/plants/stations.py (laptop) supaya urutan kunjungan sama; tes membandingkan keluarannya
dengan yang asli pada registry nyata.  Ditambah `split_goal` (batas goal terjaga 6 m) dan konfigurasi tilt sapuan yang sama dengan laptop.
"""
from __future__ import annotations

import math
import re

STATION_DISTANCE = 0.72      # 0,70 jarak pandang + 0,02 MAST_X (sama dengan laptop)
MAX_LEG_M = 5.0              # goal terjaga dibatasi 6 m dari pose robot; sisakan margin

# (nama sudut, servo DS3218 derajat): sama dengan sapuan laptop 45/85/115 -> bawah/tengah/atas; servo kembali ke AIM_TILT sesudahnya
VIEWS = (('bawah', 45), ('tengah', 85), ('atas', 115))
AIM_TILT = 55


def front_station(plant, distance=STATION_DISTANCE):
    yaw = float(plant['view_yaw'])
    return dict(x=plant['x'] - distance * math.cos(yaw), y=plant['y'] - distance * math.sin(yaw), yaw=yaw)


def opposite_station(plant, distance=STATION_DISTANCE):
    yaw = float(plant['view_yaw'])
    return dict(x=plant['x'] + distance * math.cos(yaw), y=plant['y'] + distance * math.sin(yaw),
                yaw=math.atan2(math.sin(yaw + math.pi), math.cos(yaw + math.pi)))


def _index(plant_id):
    match = re.search(r'(\d+)$', plant_id)
    return int(match.group(1)) if match else 0


def aisle_plan(doc, plant_ids, with_opposite=True, aisle_gap=0.8):
    """Urutan kunjungan per lorong (berangkat nomor kecil->besar, pulang besar->kecil).  Daftar stop:
    {plant, station: 'depan'|'seberang', x, y, yaw, aisle, leg}."""
    plants = {p['id']: p for p in doc['plants']}
    unknown = [pid for pid in plant_ids if pid not in plants]
    if unknown:
        raise ValueError(f'ID tidak dikenal: {", ".join(unknown)}')
    stops = []
    for pid in plant_ids:
        plant = plants[pid]
        stops.append(dict(plant=pid, station='depan', **front_station(plant)))
        opposite = plant.get('opposite')
        if with_opposite and opposite and opposite.get('ok') and opposite.get('use', True):
            stops.append(dict(plant=pid, station='seberang', x=opposite['x'], y=opposite['y'], yaw=opposite['yaw']))
    if not stops:
        return []
    ref = stops[0]['yaw']
    nx, ny = math.cos(ref), math.sin(ref)
    for stop in stops:
        stop['_v'] = stop['x'] * nx + stop['y'] * ny
        stop['leg'] = 'berangkat' if math.cos(stop['yaw'] - ref) >= 0 else 'pulang'
    ordered = sorted(stops, key=lambda s: -s['_v'])
    aisles, current = [], [ordered[0]]
    for stop in ordered[1:]:
        if abs(current[-1]['_v'] - stop['_v']) > aisle_gap:
            aisles.append(current)
            current = []
        current.append(stop)
    aisles.append(current)
    plan = []
    for number, group in enumerate(aisles, 1):
        out = sorted((s for s in group if s['leg'] == 'berangkat'), key=lambda s: _index(s['plant']))
        back = sorted((s for s in group if s['leg'] == 'pulang'), key=lambda s: -_index(s['plant']))
        for stop in out + back:
            stop = {k: v for k, v in stop.items() if k != '_v'}
            stop['aisle'] = number
            plan.append(stop)
    for stop in plan:
        for key in ('x', 'y', 'yaw'):
            stop[key] = round(float(stop[key]), 4)
    return plan


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def split_goal(current, goal, max_leg=MAX_LEG_M):
    """Pecah perjalanan lurus current->goal menjadi sub-goal <= max_leg.  Sub-goal antara menghadap arah jalan; yang terakhir memakai yaw stasiun.
    Garis lurus TIDAK dijamin bebas rintangan: tiap sub-goal tetap divalidasi geofence/known-free oleh penjaga saat dikirim (ditolak = stasiun dilewati)."""
    cx, cy = float(current[0]), float(current[1])
    gx, gy, gyaw = (float(v) for v in goal)
    dist = math.hypot(gx - cx, gy - cy)
    if dist <= max_leg:
        return [(gx, gy, gyaw)]
    count = int(math.ceil(dist / max_leg))
    heading = math.atan2(gy - cy, gx - cx)
    legs = [(cx + (gx - cx) * i / count, cy + (gy - cy) * i / count, heading) for i in range(1, count)]
    legs.append((gx, gy, gyaw))
    return legs
