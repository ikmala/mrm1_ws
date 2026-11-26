"""Single-pass orchestration and probe sample attribution, without robot motion."""
import json
from types import SimpleNamespace

import pytest
from mrm1_arm import arm_plant_mission as mission
from mrm1_arm import session_measurements as samples


def runner(tmp_path, monkeypatch, dry=False, fail_scan=False, fail_insert=False):
    events = []
    params = dict(plants=['A', 'B'], csv_path=str(tmp_path/'results.csv'), dry_run=dry,
                  integrated=True, session_dir=str(tmp_path), semantic_map_path='', decision_path='', sensor_required=True,
                  plan='', plan_file='', route_only=False, return_home=False, camera_duty=False)
    node = SimpleNamespace(get_parameter=lambda k: SimpleNamespace(value=params[k]),
                           registry={'A': {}, 'B': {}}, log=lambda *a, **k: None,
                           status=lambda phase, *a, **k: events.append(phase),
                           approach_goal=lambda _, station='depan': (0, 0, 0),
                           navigate=lambda _, via=False: (True, 'arrived'),
                           set_tilt=lambda angle=None: (True, 'tilt'), scan='scan', insert='insert',
                           backoff=lambda: events.append('reverse'), pose=lambda: None, camera_power=lambda on: True, nav_fail_streak=0, write_diag=lambda *a, **k: None)
    def capture(pid, station='depan'):
        events.append('capture_'+pid)
        node.scan_frame = tmp_path/pid/'fresh_frame'
        return True, 'captured'
    node.capture_plant = capture
    def context(pid):
        assert node.scan_frame.parent.name == pid
        events.append('context_'+pid)
        return True, 'fresh context'
    node.set_soil_context = context
    node.call = lambda client, **kw: (events.append(client) or
                                      (not (fail_scan if client == 'scan' else fail_insert), client))
    node.generate_session_map = lambda ids: events.append('generate_'+','.join(ids))
    node.check_semantic_sources = lambda ids: None
    node.visit = lambda pid, dry_, integrated, prev='', station='depan': mission.ArmPlantMission.visit(node, pid, dry_, integrated, prev, station)
    monkeypatch.setattr(mission.time, 'sleep', lambda _: None)
    return node, events


def test_each_plant_scanned_then_inserted_before_final_generation(tmp_path, monkeypatch):
    node, events = runner(tmp_path, monkeypatch)
    mission.ArmPlantMission.run(node)
    assert [e for e in events if e in ('scan', 'insert') or e.startswith(('capture_', 'generate_'))] == [
        'capture_A', 'scan', 'insert', 'capture_B', 'scan', 'insert', 'generate_A,B']
    assert events[-1] == 'done'


@pytest.mark.parametrize('failure', ['scan', 'insert'])
def test_failed_plant_stops_before_next_plant_and_map(tmp_path, monkeypatch, failure):
    node, events = runner(tmp_path, monkeypatch, fail_scan=failure=='scan', fail_insert=failure=='insert')
    mission.ArmPlantMission.run(node)
    assert events[-1] == 'failed'
    assert 'capture_B' not in events
    assert not any(e.startswith('generate_') for e in events)
    if failure == 'scan':
        assert 'insert' not in events


def test_dry_run_generates_map_without_insertion(tmp_path, monkeypatch):
    node, events = runner(tmp_path, monkeypatch, dry=True)
    mission.ArmPlantMission.run(node)
    assert 'insert' not in events
    assert 'reverse' not in events
    assert events[-2:] == ['generate_A,B', 'done']


def test_dwell_only_valid_fresh_samples_saved_with_session_and_plant(tmp_path, monkeypatch):
    monkeypatch.setattr(samples.time, 'time', lambda: 1800000000.)
    collector = samples.DwellSamples()
    good = dict(ok=True, **{k: 12.5 for k in samples.FIELDS})
    collector.record(json.dumps(good))
    collector.begin()
    collector.record(json.dumps(dict(good, ok=False)))
    collector.record(json.dumps(dict(good, ph=float('nan'))))
    collector.record(json.dumps(dict(good, timestamp='2020-01-01T00:00:00+00:00')))
    collector.record(json.dumps(good))
    rows = collector.finish()
    collector.record(json.dumps(good))
    assert len(rows) == 1
    assert samples.save_samples(tmp_path/'session_1', 'A', 'A/frame1', rows) == 1
    doc = json.loads((tmp_path/'session_1/A/soil_measurement.json').read_text())
    assert doc['session_id'] == 'session_1' and doc['plant_id'] == 'A'
    assert doc['sampled_while_inserted'] is True
    assert len((tmp_path/'session_1/soil_measurements.csv').read_text().splitlines()) == 2
    with pytest.raises(ValueError):
        samples.save_samples(tmp_path/'session_1', 'B', 'B/frame', [])


def test_address_check_rejects_neighbor_and_ambiguous_polybag():
    plants = [dict(id='A', x=0, y=0), dict(id='B', x=.5, y=0)]
    samples.validate_address('A', (.02, .01), plants)
    with pytest.raises(ValueError): samples.validate_address('A', (.48, .01), plants)
    with pytest.raises(ValueError): samples.validate_address('A', (.24, 0), plants)


def test_soil_target_reuses_session_frame_and_stamped_transforms(tmp_path, monkeypatch):
    import threading
    import numpy as np
    from geometry_msgs.msg import TransformStamped
    from rclpy.time import Time
    from rosidl_runtime_py.convert import message_to_ordereddict
    from mrm1_arm import soil_target as st
    frame = tmp_path/'session'/'A'/'frame1'
    frame.mkdir(parents=True)
    (frame/'scan.json').write_text(json.dumps(dict(mission='session', plant_id='A')))
    stamp = dict(sec=2, nanosec=3)
    (frame/'camera_info.json').write_text(json.dumps(dict(stamp=stamp, depth_and_rgb={'k':[1]*9})))
    cached = dict(image_stamp=stamp)
    for name, dest, src in [('camera_to_odom','odom','camera_color_optical_frame'),
                            ('camera_to_map','map','camera_color_optical_frame'),
                            ('map_to_camera','camera_color_optical_frame','map')]:
        tf = TransformStamped()
        tf.header.frame_id, tf.child_frame_id = dest, src
        tf.transform.rotation.w = 1.
        cached[name] = message_to_ordereddict(tf)
    (frame/'robot_transforms.json').write_text(json.dumps(cached))
    np.save(frame/'depth_m.npy', np.ones((2,2)))
    out = frame/'analysis_seg'; out.mkdir()
    (out/'metrics.json').write_text('{"plants":[]}')
    registry = tmp_path/'plants.json'
    registry.write_text(json.dumps(dict(plants=[dict(id='A',x=0,y=0)])))
    params = dict(semantic_map_path='',plant_id='A',scan_frame_path=str(frame),session_dir=str(tmp_path/'session'),
                  target_registry=str(registry),soil_below_rim=.11,model='test.pt',imgsz=640,soil_imgsz=1280,
                  insert_offset=.04)
    calls=[]
    def process(cmd, **kw):
        calls.append(cmd)
        assert not (out/'metrics.json').exists()  # hasil lama dibuang sebelum inferensi
        (out/'metrics.json').write_text('{"plants":[]}')
        return SimpleNamespace(returncode=0,stderr='')
    proxy=SimpleNamespace(get_parameter=lambda k:SimpleNamespace(value=params[k]),
        odom_frame='odom',base_frame='mast_link',cancelled=threading.Event(),
        get_logger=lambda:SimpleNamespace(info=lambda _:None),
        _run=process,
        tf_buffer=SimpleNamespace(lookup_transform=lambda *a,**kw:TransformStamped(),transform=lambda pt,*a,**kw:pt),
        pub_target=SimpleNamespace(publish=lambda _:None),get_clock=lambda:SimpleNamespace(now=lambda:Time()))
    monkeypatch.setattr(st,'confirm_local',lambda *a:(np.tile([.01,0,.145],(40,1)),{'reason':'accepted'}))
    ok, message=st.SoilTarget._scan(proxy)
    assert ok, message
    assert proxy.scan_frame==frame and proxy.soil_odom is not None
    assert len(calls)==1 and 'plant_density_offline' in calls[0]
    assert '--segment' in calls[0] and 'test.pt' in calls[0]
    assert 'rgbd_snapshot' not in calls[0]
    assert json.loads((frame/'soil_target.json').read_text())['source']=='session_scan+local_depth'


def test_final_map_links_actual_sensor_and_soil_target_to_same_session(tmp_path, monkeypatch):
    root=tmp_path/'session_1'; root.mkdir()
    (root/'mission_info.json').write_text(json.dumps(dict(started='2026-10-29T13:00:00+07:00')))
    for pid in ('A','B'):
        frame=root/pid/'frame1';frame.mkdir(parents=True)
        (frame/'soil_target.json').write_text(json.dumps(dict(
            session_id=root.name,plant_id=pid,soil_surface_map=[0,0,.145],soil_points=40,frame=str(frame))))
        samples.save_samples(root,pid,str(frame),[dict(received_at='now',source_timestamp='',
                                                     **{k:1 for k in samples.FIELDS})])
    commands=[]
    def process(command,**kw):
        commands.append(command)
        if 'semantic_plant_map' in command:
            out=root/'semantic_map';out.mkdir()
            (out/'semantic_map.json').write_text(json.dumps(dict(plants=[{'id':'A'},{'id':'B'}])))
    monkeypatch.setattr(mission, 'run_clean', process)
    params=dict(session_dir=str(root),dry_run=False,registry='registry.json',model='custom_jetson.pt',semantic_segmenter='yolo')
    node=SimpleNamespace(get_parameter=lambda k:SimpleNamespace(value=params[k]),status=lambda *a,**k:None)
    mission.ArmPlantMission.generate_session_map(node,['A','B'])
    doc=json.loads((root/'semantic_map/semantic_map.json').read_text())
    assert doc['session_id']==root.name
    assert doc['session_started_at']=='2026-10-29T13:00:00+07:00'
    assert all(p['soil_measurement']['session_id']==root.name for p in doc['plants'])
    assert all(p['soil_target']['source']=='session_scan+local_depth' for p in doc['plants'])
    assert len(commands)==2
    # Jalur checkpoint datang dari parameter 'model' (bisa Jetson), bukan lagi dikodekan keras.
    joined = ' '.join(commands[0])
    assert '--segmenter yolo' in joined and '--model custom_jetson.pt' in joined
    assert commands[1][-2:] == ['--analysis', 'analysis_seg']
    assert doc['semantic_segmenter'] == 'yolo'
    # Mode MobileSAM: kotak YOLO -> MobileSAM, folder analisis terpisah.
    params['semantic_segmenter'] = 'mobilesam'
    import shutil; shutil.rmtree(root/'semantic_map'); commands.clear()
    mission.ArmPlantMission.generate_session_map(node,['A','B'])
    assert '--segmenter mobilesam' in ' '.join(commands[0])
    assert commands[1][-2:] == ['--analysis', 'analysis_mobilesam']
    assert json.loads((root/'semantic_map/semantic_map.json').read_text())['semantic_segmenter'] == 'mobilesam'
    commands.clear(); commands.extend([None, None])
    (root/'B/soil_measurement.json').unlink()
    with pytest.raises(ValueError):mission.ArmPlantMission.generate_session_map(node,['A','B'])
    assert len(commands)==2
