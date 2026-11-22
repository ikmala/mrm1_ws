import json
import numpy as np
import pytest
from mrm1_semantic_mapping.soil_map_target import load_target,summarise_soil,fit_bag_depth,confirm_local


def test_map_target_needs_named_validated_soil(tmp_path):
    p=tmp_path/'map.json'
    doc=dict(frame_id='map',plants=[dict(id='P1',soil_target=dict(xyz_map=[1,2,.17],points=100,validation='observed_bag_opening_v1'))])
    p.write_text(json.dumps(doc))
    np.testing.assert_allclose(load_target(p,'P1')[0],[1,2,.17])
    with pytest.raises(ValueError):load_target(p,'P2')
    doc['plants'][0]['soil_target']['points']=0;p.write_text(json.dumps(doc))
    with pytest.raises(ValueError):load_target(p,'P1')


def test_export_does_not_create_target_from_high_or_missing_soil():
    assert summarise_soil([]) is None
    assert summarise_soil(np.tile([0,0,1.],(100,1))) is None
    assert summarise_soil(np.tile([0,0,.17],(100,1)))['points']==100


def test_depth_sidewall_can_confirm_map_object_without_yolo():
    n=np.array([0.,-.8,-.6]);fw=np.array([0.,-.6,.8]);lat=np.cross(n,fw)
    theta,h=np.meshgrid(np.linspace(-np.pi,0,150),np.linspace(.04,.25,40))
    # Optical depth coordinates from a measured cylindrical bag in floor frame.
    xy=np.column_stack((.1525*np.cos(theta.ravel()),1+.1525*np.sin(theta.ravel())))
    p=xy[:,0,None]*lat+xy[:,1,None]*fw+(h.ravel()[:,None]-.8)*n
    prior=.05*lat+1.*fw+(.17-.8)*n
    wall,distance=fit_bag_depth(p,n,.8,prior,.17)
    assert len(wall)>60 and distance<.1
    with pytest.raises(ValueError):fit_bag_depth(p,n,.8,prior+2*lat,.17)


def test_missing_floor_does_not_allow_blind_map_insertion():
    with pytest.raises(ValueError):confirm_local(np.zeros(3),.17,{'plants':[]},np.zeros((4,4)),[1,0,0,0,1,0,0,0,1],lambda *_:np.empty((0,3)))
