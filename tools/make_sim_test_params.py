#!/usr/bin/env python3
"""Buat copy nav2_params.yaml khusus simulasi ringan: tambah set_initial_pose
supaya AMCL langsung tahu posisi awal tanpa perlu publish /initialpose manual.
Config asli (src/mrm1_mobile/config/nav2_params.yaml) TIDAK diubah."""
import yaml

SRC = '/home/ais/mrm1_ws/src/mrm1_mobile/config/nav2_params.yaml'
DST = '/home/ais/mrm1_ws/tools/nav2_params_sim_test.yaml'

with open(SRC) as f:
    params = yaml.safe_load(f)

params['amcl']['ros__parameters']['set_initial_pose'] = True
params['amcl']['ros__parameters']['initial_pose'] = {
    'x': 0.0, 'y': 0.0, 'z': 0.0, 'yaw': 0.0,
}

with open(DST, 'w') as f:
    yaml.safe_dump(params, f)

print(f'OK: {DST} dibuat (set_initial_pose=true, initial_pose=0,0,0)')
