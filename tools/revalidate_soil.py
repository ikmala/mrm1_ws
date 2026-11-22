#!/usr/bin/env python3
"""Revalidate saved soil clouds without repeating YOLO/SAM or changing raw scans.

Run with --apply to back up analysis/map output and update the soil layers.
Regenerate semantic_plant_map afterwards. Other semantic point clouds and GNG
remain intact; overlays are redrawn from the saved, validated 3-D evidence.
"""
import argparse
import csv
import json
import shutil
from collections import Counter
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np
from mrm1_semantic_mapping.soil_geometry import soil_inside_bag
from mrm1_semantic_mapping.semantic_plant_map import read_ply
from mrm1_semantic_mapping.plant_density_offline import write_ply, COLOURS_BGR


def redraw_overlay(snapshot, folder, metrics):
    image = cv2.imread(str(snapshot / 'rgb_full.png'))
    k = json.loads((snapshot / 'camera_info.json').read_text())['rgb_full']['k']
    for row in metrics['plants']:
        for layer, cls in [('polybag',2), ('leaf',0), ('fruit',1), ('soil',3)]:
            f = folder / f"plant{row['plant']}_{layer}.ply"
            if not f.exists():
                continue
            p, _ = read_ply(f)
            p = p[np.isfinite(p).all(axis=1) & (p[:,2] > .01)]
            u = np.rint(p[:,0]/p[:,2]*k[0]+k[2]).astype(int)
            v = np.rint(p[:,1]/p[:,2]*k[4]+k[5]).astype(int)
            good = (u>=0)&(u<image.shape[1])&(v>=0)&(v<image.shape[0])
            for x,y in zip(u[good],v[good]):
                cv2.circle(image,(int(x),int(y)),2,COLOURS_BGR[cls],-1)
        f=folder/f"plant{row['plant']}_gng.json"
        if f.exists():
            g=json.loads(f.read_text()); pixels={}
            for key,point in g['nodes'].items():
                x,y,z=point
                if z>.01:
                    pixels[int(key)]=(int(k[0]*x/z+k[2]),int(k[4]*y/z+k[5]))
            for a,b in g['edges']:
                if a in pixels and b in pixels:
                    cv2.line(image,pixels[a],pixels[b],(0,140,255),2)
    cv2.putText(image,'Validated 3D points + DBL-GNG', (16,32), cv2.FONT_HERSHEY_SIMPLEX,.8,(255,255,255),2)
    cv2.imwrite(str(folder/'overlay.jpg'),image,[cv2.IMWRITE_JPEG_QUALITY,90])


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mission',type=Path)
    parser.add_argument('--apply',action='store_true')
    args=parser.parse_args(); root=args.mission.resolve()
    files=sorted(root.glob('GHB-*/*/analysis_pred/metrics.json'))
    backup=root.parent/(root.name+'_before_soil_'+datetime.now().strftime('%Y%m%d_%H%M%S'))
    if args.apply:
        for f in files:
            shutil.copytree(f.parent,backup/f.parent.relative_to(root))
        for name in ('semantic_map','analysis_pred_summary.csv'):
            p=root/name
            if p.is_dir():shutil.copytree(p,backup/name)
            elif p.exists():shutil.copy2(p,backup/name)
    reasons=Counter(); before=after=0; rows=[]
    for f in files:
        m=json.loads(f.read_text()); g=m.get('ground_plane')
        ground=(g['normal_up_cam'],g['d'],g.get('inlier_fraction',0)) if g else None
        for row in m['plants']:
            plant=row['plant']; soil=f.parent/f'plant{plant}_soil.ply'
            bag=f.parent/f'plant{plant}_polybag.ply'
            points,cols=read_ply(soil) if soil.exists() else (np.empty((0,3)),np.empty((0,3),dtype=np.uint8))
            bag_points=read_ply(bag)[0] if bag.exists() else np.empty((0,3))
            # Non-reference sweep rows have projected virtual bags, not observed sidewalls.
            observed=not m.get('sweep_reference') and bag.exists() and not row.get('virtual_polybag',False)
            keep,report=soil_inside_bag(points,bag_points,ground,observed=observed)
            if row.get('soil_source') not in ('yolo','yolo_validated'):
                keep[:]=False;report.update(reason='no_yolo_soil_evidence',accepted_points=0)
            reasons[report['reason']]+=1; before+=len(points);after+=int(keep.sum())
            row.update(soil_voxels=int(keep.sum()),soil_source='yolo_validated' if keep.any() else 'none',soil_validation=report)
            if args.apply:write_ply(soil,points[keep],cols[keep])
        if args.apply:
            f.write_text(json.dumps(m,indent=2));redraw_overlay(f.parent.parent,f.parent,m)
        rows.extend(m['plants'])
    if args.apply and rows:
        keys=sorted({k for r in rows for k in r},key=lambda k:(k not in ('snapshot','plant'),k))
        with (root/'analysis_pred_summary.csv').open('w',newline='') as h:
            writer=csv.DictWriter(h,fieldnames=keys);writer.writeheader();writer.writerows(rows)
    print(json.dumps(dict(applied=args.apply,frames=len(files),soil_before=before,soil_after=after,reasons=reasons,backup=str(backup) if args.apply else None),indent=2))

if __name__=='__main__':main()
