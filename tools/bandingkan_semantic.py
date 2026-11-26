#!/usr/bin/env python3
"""Bandingkan YOLOv8-seg vs MobileSAM pada FOTO SESI YANG SAMA (adil: gambar identik, hanya segmentasi berbeda).

Pakai:  python3 tools/bandingkan_semantic.py <id_sesi | folder captures/<id>> [--registry nama.json] [--lewati-proses]
Hasil:  captures/<id>/semantic_map_yolo/, captures/<id>/semantic_map_mobilesam/ (peta utama semantic_map/ TIDAK disentuh),
        captures/<id>/banding_segmentasi.csv + tabel di layar.  Waktu proses per mode ikut dicatat.
"""
import argparse
import csv
import json
import os
import subprocess
import time
from pathlib import Path

WS = Path.home() / 'mrm1_ws'
MODEL = os.environ.get('MRM1_MODEL_PATH', str(next((p for p in (
    Path.home() / 'models' / 'melon_4cls' / 'best.pt',
    Path.home() / 'grasp_ws' / 'runs' / 'melon_4cls' / 'seg_yolov8m2' / 'weights' / 'best.pt') if p.is_file()), '')))
MODES = {'yolo': 'analysis_seg', 'mobilesam': 'analysis_mobilesam'}
METRICS = ('leaf_objects', 'fruit_objects', 'leaf_points', 'fruit_points', 'polybag_points', 'soil_points',
           'leaf_area_m2', 'leaf_cover_ratio', 'canopy_height_m', 'canopy_volume_m3', 'gng_nodes', 'gng_edges',
           'icp_accepted', 'icp_fitness', 'icp_rmse_m')
SETUP = 'source /opt/ros/humble/setup.bash && source ' + str(WS / 'install' / 'setup.bash') + ' && '


def sh(cmd):
    t0 = time.time()
    subprocess.run(['bash', '-c', SETUP + cmd], check=True)
    return time.time() - t0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('session')
    ap.add_argument('--registry', default='')
    ap.add_argument('--lewati-proses', action='store_true', help='hanya buat tabel dari hasil yang sudah ada')
    a = ap.parse_args()
    root = Path(a.session) if Path(a.session).is_dir() else WS / 'captures' / a.session
    info = json.loads((root / 'mission_info.json').read_text()) if (root / 'mission_info.json').is_file() else {}
    registry = a.registry or info.get('registry') or ''
    if not registry:
        ap.error('registry tidak diketahui; isi --registry')
    if not Path(registry).is_file() and (WS / 'maps' / Path(registry).name).is_file():
        registry = str(WS / 'maps' / Path(registry).name)
    durations = {}
    for mode, analysis in MODES.items():
        if not a.lewati_proses:
            print(f'== {mode}: segmentasi + semantic map')
            d1 = sh(f'ros2 run mrm1_semantic_mapping plant_density_offline {root} --model {MODEL} --segmenter {mode} '
                    f'--imgsz 640 --soil-imgsz 1280 > {root}/banding_{mode}.log 2>&1')
            d2 = sh(f'ros2 run mrm1_semantic_mapping semantic_plant_map {root} --registry {registry} '
                    f'--analysis {analysis} --out-name semantic_map_{mode} >> {root}/banding_{mode}.log 2>&1')
            durations[mode] = round(d1 + d2, 1)
    docs = {m: json.loads((root / f'semantic_map_{m}' / 'semantic_map.json').read_text()) for m in MODES}
    plants = sorted({p['id'] for d in docs.values() for p in d['plants']})
    rows = []
    for pid in plants:
        per = {m: next((p for p in docs[m]['plants'] if p['id'] == pid), {}) for m in MODES}
        for k in METRICS:
            rows.append(dict(plant=pid, metrik=k, yolo=per['yolo'].get(k, ''), mobilesam=per['mobilesam'].get(k, '')))
    if durations:
        rows.append(dict(plant='(semua)', metrik='waktu_proses_s', yolo=durations.get('yolo', ''),
                         mobilesam=durations.get('mobilesam', '')))
    out = root / 'banding_segmentasi.csv'
    with open(out, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=['plant', 'metrik', 'yolo', 'mobilesam'])
        w.writeheader()
        w.writerows(rows)
    print(f"\n{'tanaman':<14}{'metrik':<20}{'YOLOv8-seg':>14}{'MobileSAM':>14}")
    for r in rows:
        print(f"{r['plant']:<14}{r['metrik']:<20}{str(r.get('yolo', '')):>14}{str(r.get('mobilesam', '')):>14}")
    print(f'\nTersimpan: {out}')


if __name__ == '__main__':
    main()
