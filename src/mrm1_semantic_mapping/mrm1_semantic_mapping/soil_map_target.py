"""Validated semantic soil targets and local depth confirmation, without robot commands."""
import json
from pathlib import Path
import numpy as np
from scipy.spatial import cKDTree
from .soil_geometry import SOIL_VALIDATION, soil_inside_bag


def summarise_soil(points):
    points = np.asarray(points, dtype=float).reshape(-1,3)
    points = points[np.isfinite(points).all(axis=1)]
    if len(points)<30: return None
    if np.any((points[:,2]<.06)|(points[:,2]>.515)): return None
    return dict(xyz_map=np.median(points,axis=0).tolist(), points=len(points),
                validation=SOIL_VALIDATION, frame_id='map')


def load_target(path, plant_id):
    path=Path(path).expanduser().resolve()
    doc=json.loads(path.read_text())
    if doc.get('frame_id')!='map': raise ValueError('Semantic map harus dalam frame map.')
    row=next((p for p in doc['plants'] if p['id']==plant_id),None)
    target=(row or {}).get('soil_target')
    if not target or target.get('validation')!=SOIL_VALIDATION or target.get('points',0)<30:
        raise ValueError(f'{plant_id}: semantic map tidak memiliki target tanah tervalidasi.')
    xyz=np.asarray(target.get('xyz_map'),dtype=float)
    if xyz.shape!=(3,) or not np.isfinite(xyz).all():raise ValueError('Koordinat target semantic tidak valid.')
    return xyz,doc


def export_existing(path):
    # Reconstruct each plant's soil layer using exactly the map builder's transforms.
    from .semantic_plant_map import collect,summarise,compose_views,PlantFrame,to_map,read_ply
    path=Path(path);doc=json.loads(path.read_text()); mission=path.parent.parent
    frames=collect(mission,'analysis_pred');targets={}
    for pid,items in frames.items():
        _,best=summarise(pid,items)
        if best is None:continue
        plant=next((p for p in doc['plants'] if p['id']==pid),None)
        if plant is None:continue
        registry=json.loads(Path(doc['registry']).read_text())
        address=next(p for p in registry['plants'] if p['id']==pid)
        clouds=[]
        for folder,m,row in compose_views(items,best):
            check=row.get('soil_validation') or {}
            if check.get('reason')!='accepted' or check.get('validation')!=SOIL_VALIDATION:continue
            f=folder/f"plant{m['target_plant']}_soil.ply"
            if f.exists():
                pf=PlantFrame(m.get('ground_plane'),row['polybag_cam_xyz'],.15)
                clouds.append(to_map(pf.local(read_ply(f)[0]),address))
        target=summarise_soil(np.concatenate(clouds)) if clouds else None
        plant['soil_target']=target
        if target:targets[pid]=target
    path.write_text(json.dumps(doc,indent=2))
    return targets


def confirm_local(prior_camera, soil_height, metrics, depth, k, read_layer):
    """Match the requested map target to one observed bag, then confirm its interior depth.

    No dependency on a fresh YOLO soil classification. Class evidence comes from
    the selected semantic map; current bag, floor and depth geometry must agree.
    """
    g=metrics.get('ground_plane')
    if not g:raise ValueError('Tidak ada bidang lantai untuk konfirmasi lokal.')
    normal=np.asarray(g['normal_up_cam'],dtype=float);normal/=np.linalg.norm(normal)
    ground=(normal,float(g['d']),g.get('inlier_fraction',0))
    v,u=np.nonzero(np.isfinite(depth)&(depth>.2)&(depth<10))
    z=depth[v,u];all_points=np.column_stack(((u-k[2])*z/k[0],(v-k[5])*z/k[4],z))
    candidates=[]
    for row in metrics['plants']:
        if row.get('virtual_polybag') or row.get('truncated') or not row.get('polybag_cam_xyz'):continue
        bag_anchor=np.asarray(row['polybag_cam_xyz']);diff=bag_anchor-prior_camera
        horizontal=diff-normal*np.dot(diff,normal)
        candidates.append((float(np.linalg.norm(horizontal)),row))
    candidates.sort(key=lambda x:x[0])
    if candidates and candidates[0][0]<=.30:
        if len(candidates)>1 and candidates[1][0]-candidates[0][0]<.08:
            raise ValueError('Pencocokan semantic ambigu antara dua polybag.')
        distance,row=candidates[0];bag=read_layer(row['plant'],'polybag')
        evidence='observed_segmentation'
    else:
        # The map identifies the object even when YOLO misses its black fabric.
        # Confirm the measured sidewall against the calibrated grow-bag radius.
        bag,distance=fit_bag_depth(all_points,normal,ground[1],prior_camera,soil_height)
        row={'plant':None};evidence='observed_depth_sidewall'
    points=all_points
    # Semantic ground-referenced height constrains the current observed surface.
    mask=np.abs(points@normal+ground[1]-soil_height)<=.04
    points=points[mask]
    # Current leaf/fruit evidence must not become soil, even near the opening.
    obstacles=[read_layer(r['plant'],layer) for r in metrics['plants'] for layer in ('leaf','fruit')]
    obstacles=[p for p in obstacles if len(p)]
    if obstacles and len(points):
        dist,_=cKDTree(np.concatenate(obstacles)).query(points)
        points=points[dist>.015]
    keep,report=soil_inside_bag(points,bag,ground,observed=len(bag)>0)
    accepted=points[keep]
    if len(accepted)<30 and evidence == 'observed_segmentation':
        bag,distance=fit_bag_depth(all_points,normal,ground[1],prior_camera,soil_height)
        keep,report=soil_inside_bag(points,bag,ground,observed=True)
        accepted=points[keep]
        evidence='observed_depth_sidewall'
    if len(accepted)<30:
        raise ValueError('Target semantic ada, tetapi depth dalam bukaan belum terkonfirmasi: '+report['reason'])
    return accepted,dict(report,matched_plant=row['plant'],map_bag_distance_m=distance,
                         bag_evidence=evidence, source='semantic_map+local_depth')


def fit_bag_depth(points,normal,offset,prior,soil_height,radius=.1525):
    """Fit a known-radius grow-bag wall near the named map target, not a soil class.

    Radius 15.25 cm and rim 25.5 cm are measured dimensions for this robot's bags.
    Missing/ambiguous geometry fails closed rather than using the map blindly.
    """
    from scipy.optimize import least_squares
    forward=np.array([0.,0.,1.])-normal[2]*normal;forward/=np.linalg.norm(forward)
    lateral=np.cross(normal,forward)
    xy=np.column_stack((points@lateral,points@forward));prior_xy=np.array([prior@lateral,prior@forward])
    height=points@normal+offset
    region=np.linalg.norm(xy-prior_xy,axis=1)<.30
    low=region&(height>.035)&(height<min(.13,soil_height-.04))
    wall=xy[low]
    if len(wall)<60:raise ValueError('Target semantic ada; sidewall polybag belum terlihat dalam depth.')
    sample=wall[::max(1,len(wall)//1500)]
    fits=[]
    for delta in ([0,0],[.10,0],[-.10,0],[0,.10],[0,-.10]):
        fit=least_squares(lambda c:np.linalg.norm(sample-c,axis=1)-radius,prior_xy+delta,
                          bounds=(prior_xy-.25,prior_xy+.25),loss='soft_l1',f_scale=.01)
        residual=np.abs(np.linalg.norm(wall-fit.x,axis=1)-radius)
        score=float((residual<.02).mean())
        fits.append((score,fit))
    fits.sort(key=lambda x:x[0],reverse=True)
    score,fit=fits[0]
    if np.linalg.norm(fit.x-prior_xy)>.30:raise ValueError('Koreksi polybag melebihi 30 cm dari semantic map.')
    if any(other_score>=score-.05 and np.linalg.norm(other_fit.x-fit.x)>.08
           for other_score,other_fit in fits[1:]):
        raise ValueError('Bentuk polybag dalam depth ambigu.')
    radial=np.abs(np.linalg.norm(xy-fit.x,axis=1)-radius)
    support=low&(radial<.02)
    if support.sum()<60 or support.sum()/low.sum()<.55:
        raise ValueError('Depth dekat target semantic tidak membentuk polybag berukuran sesuai.')
    angles=np.sort(np.mod(np.arctan2(xy[support,1]-fit.x[1],xy[support,0]-fit.x[0]),2*np.pi))
    coverage=2*np.pi-np.max(np.diff(np.r_[angles,angles[0]+2*np.pi]))
    if coverage<np.radians(60) or np.ptp(height[support])<.03:
        raise ValueError('Sidewall belum cukup lengkap untuk memastikan bentuk polybag.')
    if np.ptp((xy[support])[:,0])<.08:
        raise ValueError('Sidewall terlalu sempit untuk memastikan polybag.')
    observed=points[region&(radial<.02)&(height>.02)&(height<.255)]
    return observed,float(np.linalg.norm(fit.x-prior_xy))
