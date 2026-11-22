import numpy as np
from mrm1_semantic_mapping.soil_geometry import soil_inside_bag


def scene():
    normal = np.array([0., -0.8, -0.6])
    forward = np.array([0., -0.6, 0.8])
    lateral = np.cross(normal, forward)
    def camera(x, y, h):
        x, y, h = np.broadcast_arrays(x, y, h)
        return (x.ravel()[:, None] * lateral + y.ravel()[:, None] * forward +
                (h.ravel()[:, None] - 0.8) * normal)
    theta, height = np.meshgrid(np.linspace(0, 2*np.pi, 120), np.linspace(.02, .28, 30))
    bag = camera(.14*np.cos(theta), 1+.14*np.sin(theta), height)
    x, y = np.meshgrid(np.linspace(-.05,.05,12), np.linspace(.95,1.05,12))
    return camera, bag, (normal, .8, .8), x, y


def test_only_medium_inside_opening_is_accepted():
    cam, bag, ground, x, y = scene()
    valid = cam(x,y,.24)
    wrong = [cam(x,y,0), cam(x,y,.9), cam(x,y+1,.24), cam(x+.4,y,.24)]
    p=np.concatenate([valid]+wrong)
    keep, info=soil_inside_bag(p,bag,ground)
    assert keep[:len(valid)].all()
    assert not keep[len(valid):].any()
    assert info['reason']=='accepted'


def test_no_guess_when_bag_or_ground_is_missing():
    cam, bag, ground, x, y=scene()
    points=cam(x,y,.24)
    assert not soil_inside_bag(points,bag,ground,observed=False)[0].any()
    assert not soil_inside_bag(points,[],ground)[0].any()
    assert not soil_inside_bag(points,bag,None)[0].any()


def test_fabric_and_upward_camera_are_rejected():
    cam, bag, ground, x, y=scene()
    keep,_=soil_inside_bag(bag,bag,ground)
    assert not keep.any()
    assert not soil_inside_bag(cam(x,y,.24),bag,([0,-1,0],.8,.8))[0].any()


def test_empty_or_nonfinite_depth_cannot_create_soil():
    _,bag,ground,_,_=scene()
    assert not soil_inside_bag([],bag,ground)[0].any()
    assert not soil_inside_bag([[np.nan,0,0]],bag,ground)[0].any()
