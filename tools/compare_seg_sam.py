#!/usr/bin/env python3
"""Compare YOLO-seg mission outputs with existing YOLO+SAM outputs, by plant ID."""
import argparse
import csv
import json
from pathlib import Path
from statistics import median


def read_rows(path):
    with path.open(newline='') as handle:
        return {row['id']: row for row in csv.DictReader(handle)}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mission', type=Path)
    args = parser.parse_args()
    old = read_rows(args.mission / 'semantic_map' / 'plants.csv')
    new = read_rows(args.mission / 'semantic_map_seg' / 'plants.csv')
    cols = ('frames_valid', 'leaf_objects', 'fruit_objects', 'leaf_points', 'fruit_points',
            'polybag_points', 'soil_points', 'gng_nodes', 'gng_edges')
    rows = []
    for plant in sorted(old.keys() | new.keys()):
        a, b = old.get(plant, {}), new.get(plant, {})
        row = {'plant_id': plant, 'sam_in_map': bool(a), 'seg_in_map': bool(b)}
        for col in cols:
            row[f'sam_{col}'] = int(a.get(col) or 0)
            row[f'seg_{col}'] = int(b.get(col) or 0)
        rows.append(row)
    output = args.mission / 'semantic_map_seg' / 'comparison_vs_sam.csv'
    with output.open('w', newline='') as handle:
        writer = csv.DictWriter(handle, fieldnames=rows[0].keys())
        writer.writeheader()
        writer.writerows(rows)
    summary = {
        'baseline': 'existing mission semantic_map (YOLO detection + SAM)',
        'experiment': 'new YOLOv8m-seg, same mission frames',
        'caveat': 'baseline model/parameters and segmenter differ; without hand-labeled ZED masks this is not an accuracy measurement',
        'plants': {'sam': len(old), 'seg': len(new)},
        'totals': {col: {'sam': sum(r[f'sam_{col}'] for r in rows),
                         'seg': sum(r[f'seg_{col}'] for r in rows)} for col in cols},
        'median_per_plant': {col: {'sam': median(r[f'sam_{col}'] for r in rows),
                                   'seg': median(r[f'seg_{col}'] for r in rows)} for col in cols},
    }
    target = output.with_suffix('.json')
    target.write_text(json.dumps(summary, indent=2) + '\n')
    print(json.dumps(summary, indent=2))
    print(f'Detail: {output}')


if __name__ == '__main__':
    main()
