"""Misi gabungan: scan 3 sudut + target tanah dari semantic map lama, keputusan operator, sensor opsional."""
import json
import threading
from types import SimpleNamespace

import numpy as np
import pytest
from mrm1_arm import arm_plant_mission as mission
from mrm1_arm import session_measurements as samples


def runner(tmp_path, monkeypatch, plan=None, decisions=(), semantic='', sensor_required=True, dry=False):
    """plan: daftar hasil per kunjungan, dicocokkan urut: 'ok' | 'nav' | 'scan' | 'insert'."""
    events, visits = [], []
    plan = list(plan or [])
    params = dict(plants=['A', 'B'], csv_path=str(tmp_path / 'results.csv'), dry_run=dry, integrated=True,
                  session_dir=str(tmp_path / 'sesi'), semantic_map_path=semantic, decision_path=str(tmp_path / 'decision.json'),
                  sensor_required=sensor_required, plan='', plan_file='', route_only=False, return_home=False, camera_duty=False)
    node = SimpleNamespace(get_parameter=lambda k: SimpleNamespace(value=params[k]), registry={'A': {}, 'B': {}},
                           log=lambda *a, **k: None, status=lambda phase, *a, **k: events.append((phase, a, k)),
                           pose=lambda: None, nav_fail_streak=0, write_diag=lambda *a, **k: None)
    def visit(pid, dry_, integrated, prev='', station='depan'):
        kind = plan.pop(0) if plan else 'ok'
        visits.append((pid, kind))
        goal = (0, 0, 0)
        if kind == 'ok': return True, goal, 'tiba', 'scan ok', 'tancap ok', True, ''
        if kind == 'nav': return False, goal, 'macet', '-', '-', True, 'Navigasi: macet'
        if kind == 'scan': return False, goal, 'tiba', 'tanah tidak ditemukan', '-', True, 'Scan/target tanah: tanah tidak ditemukan'
        return False, goal, 'tiba', 'scan ok', 'sensor gagal naik', False, 'Penancapan: sensor gagal naik'
    node.visit = visit
    node.check_semantic_sources = lambda ids: events.append(('semantic_check', ids, {}))
    node.set_aside = lambda pid, why, attempt, station='depan': events.append(('aside', pid, why))
    node.generate_session_map = lambda ids: events.append(('generate', ids, {}))
    node.ask_operator = lambda pid, message, retryable: (events.append(('ask', pid, retryable)) or decisions.pop(0))
    monkeypatch.setattr(mission.time, 'sleep', lambda _: None)
    return node, events, visits


def names(events): return [e[0] for e in events]


def test_semantic_map_is_allowed_together_with_three_view_scan(tmp_path, monkeypatch):
    node, events, visits = runner(tmp_path, monkeypatch, semantic='/tmp/semantic_map.json')
    mission.ArmPlantMission.run(node)          # dulu: ValueError 'tanpa semantic map lama'
    assert ('semantic_check', ['A', 'B'], {}) in events
    assert names(events)[-2:] == ['generate', 'done']


def test_failure_waits_for_operator_and_retry_repeats_the_same_plant(tmp_path, monkeypatch):
    node, events, visits = runner(tmp_path, monkeypatch, plan=['scan', 'ok', 'ok'], decisions=['retry'])
    mission.ArmPlantMission.run(node)
    assert visits == [('A', 'scan'), ('A', 'ok'), ('B', 'ok')]
    assert ('aside', 'A', 'ulang') in events                      # frame percobaan gagal dipindah keluar sesi
    assert ('generate', ['A', 'B'], {}) in events


def test_skip_excludes_plant_from_final_map_and_is_reported(tmp_path, monkeypatch):
    node, events, visits = runner(tmp_path, monkeypatch, plan=['nav', 'ok'], decisions=['skip'])
    mission.ArmPlantMission.run(node)
    assert visits == [('A', 'nav'), ('B', 'ok')]
    assert ('generate', ['B'], {}) in events
    done = events[-1]
    assert done[0] == 'done' and done[2]['skipped'] == ['A'] and done[2]['completed'] == 1


def test_abort_stops_everything_without_final_map(tmp_path, monkeypatch):
    node, events, visits = runner(tmp_path, monkeypatch, plan=['scan'], decisions=['abort'])
    mission.ArmPlantMission.run(node)
    assert visits == [('A', 'scan')]
    assert names(events)[-1] == 'failed' and 'generate' not in names(events)


def test_insert_failure_is_not_retryable_and_never_moves_on(tmp_path, monkeypatch):
    node, events, visits = runner(tmp_path, monkeypatch, plan=['insert'], decisions=['abort'])
    mission.ArmPlantMission.run(node)
    assert ('ask', 'A', False) in events                           # operator hanya boleh menghentikan
    assert visits == [('A', 'insert')]


def test_all_plants_skipped_is_a_failure_not_an_empty_map(tmp_path, monkeypatch):
    node, events, visits = runner(tmp_path, monkeypatch, plan=['nav', 'nav'], decisions=['skip', 'skip'])
    mission.ArmPlantMission.run(node)
    assert names(events)[-1] == 'failed' and 'generate' not in names(events)


def test_without_decision_path_first_failure_stops_like_before(tmp_path, monkeypatch):
    node, events, visits = runner(tmp_path, monkeypatch, plan=['scan'])
    node.get_parameter = lambda k: SimpleNamespace(value={**dict(plants=['A', 'B'], csv_path=str(tmp_path / 'r.csv'), dry_run=False, integrated=True,
                                                                  session_dir=str(tmp_path / 's'), semantic_map_path='', decision_path='',
                                                                  sensor_required=True, plan='', plan_file='', route_only=False, return_home=False, camera_duty=False)}[k])
    mission.ArmPlantMission.run(node)
    assert names(events)[-1] == 'failed' and len(visits) == 1


def test_ask_operator_reads_decision_file_and_ignores_unsafe_actions(tmp_path, monkeypatch):
    decision = tmp_path / 'decision.json'
    params = dict(decision_path=str(decision))
    node = SimpleNamespace(get_parameter=lambda k: SimpleNamespace(value=params[k]), status=lambda *a, **k: None, log=lambda *a, **k: None)
    answers = iter(['{"action": "retry"}', 'bukan json', '{"action": "skip"}', '{"action": "abort"}'])
    def fake_sleep(_):
        try: decision.write_text(next(answers))
        except StopIteration: pass
    monkeypatch.setattr(mission.time, 'sleep', fake_sleep)
    monkeypatch.setattr(mission.rclpy, 'ok', lambda: True)
    assert mission.ArmPlantMission.ask_operator(node, 'A', 'x', retryable=False) == 'abort'   # retry/skip ditolak
    answers = iter(['{"action": "skip"}'])
    assert mission.ArmPlantMission.ask_operator(node, 'A', 'x', retryable=True) == 'skip'


def test_set_aside_moves_failed_attempt_out_of_the_session(tmp_path, monkeypatch):
    monkeypatch.setattr(mission, 'WS', tmp_path / 'ws')
    session = tmp_path / 'sesi'; (session / 'A' / 'f1').mkdir(parents=True); (session / 'A' / 'f1' / 'rgb_full.png').write_text('x')
    node = SimpleNamespace(get_parameter=lambda k: SimpleNamespace(value=str(session)))
    mission.ArmPlantMission.set_aside(node, 'A', 'lewati', 1)
    assert not (session / 'A').exists()
    assert list((tmp_path / 'ws' / 'hasil' / 'soil_missions' / 'sesi' / 'dilewati').glob('A_lewati1_*/f1/rgb_full.png'))
    assert not list(session.rglob('rgb_full.png'))                # tidak ikut diproses menjadi semantic map


def semantic_file(tmp_path, plants):
    from mrm1_semantic_mapping.soil_geometry import SOIL_VALIDATION
    doc = dict(frame_id='map', plants=[dict(id=pid, x=x, y=y, soil_target=(dict(xyz_map=[x + .1, y, .2], points=40, validation=SOIL_VALIDATION) if ok else None))
                                       for pid, x, y, ok in plants])
    path = tmp_path / 'semantic_map.json'; path.write_text(json.dumps(doc)); return path


def test_semantic_source_check_requires_valid_target_and_unchanged_address(tmp_path):
    path = semantic_file(tmp_path, [('A', 0, 0, True), ('B', 1, 0, False), ('C', 2, 0, True)])
    registry = {'A': dict(x=0, y=0), 'B': dict(x=1, y=0), 'C': dict(x=2.5, y=0)}     # C bergeser 50 cm
    node = SimpleNamespace(get_parameter=lambda k: SimpleNamespace(value=str(path)), registry=registry)
    mission.ArmPlantMission.check_semantic_sources(node, ['A'])                      # lolos
    with pytest.raises(ValueError) as error:
        mission.ArmPlantMission.check_semantic_sources(node, ['A', 'B', 'C'])
    assert 'B:' in str(error.value) and 'C: alamat tanaman berubah' in str(error.value) and 'A:' not in str(error.value)


def test_soil_target_uses_old_semantic_prior_with_session_frame(tmp_path, monkeypatch):
    from geometry_msgs.msg import TransformStamped
    from rclpy.time import Time
    from rosidl_runtime_py.convert import message_to_ordereddict
    from mrm1_arm import soil_target as st
    frame = tmp_path / 'session' / 'A' / 'frame1'; frame.mkdir(parents=True)
    (frame / 'scan.json').write_text(json.dumps(dict(mission='session', plant_id='A')))
    stamp = dict(sec=2, nanosec=3)
    (frame / 'camera_info.json').write_text(json.dumps(dict(stamp=stamp, depth_and_rgb={'k': [1] * 9})))
    cached = dict(image_stamp=stamp)
    for name, dest, src in [('camera_to_odom', 'odom', 'camera_color_optical_frame'), ('camera_to_map', 'map', 'camera_color_optical_frame'),
                            ('map_to_camera', 'camera_color_optical_frame', 'map')]:
        tf = TransformStamped(); tf.header.frame_id, tf.child_frame_id = dest, src; tf.transform.rotation.w = 1.
        cached[name] = message_to_ordereddict(tf)
    (frame / 'robot_transforms.json').write_text(json.dumps(cached))
    np.save(frame / 'depth_m.npy', np.ones((2, 2)))
    out = frame / 'analysis_seg'; out.mkdir(); (out / 'metrics.json').write_text('{"plants":[]}')
    registry = tmp_path / 'plants.json'; registry.write_text(json.dumps(dict(plants=[dict(id='A', x=0, y=0)])))
    sem = semantic_file(tmp_path, [('A', 0, 0, True)])
    def run_with(semantic_path):
        params = dict(semantic_map_path=semantic_path, plant_id='A', scan_frame_path=str(frame), session_dir=str(tmp_path / 'session'),
                      target_registry=str(registry), soil_below_rim=.11, model='test.pt', imgsz=640, soil_imgsz=1280, insert_offset=.04)
        seen = {}
        def process(cmd, **kw):
            (out / 'metrics.json').write_text('{"plants":[]}'); return SimpleNamespace(returncode=0, stderr='')
        proxy = SimpleNamespace(get_parameter=lambda k: SimpleNamespace(value=params[k]), odom_frame='odom', base_frame='mast_link',
                                cancelled=threading.Event(), get_logger=lambda: SimpleNamespace(info=lambda _: None), _run=process,
                                tf_buffer=SimpleNamespace(lookup_transform=lambda *a, **kw: TransformStamped(), transform=lambda pt, *a, **kw: pt),
                                pub_target=SimpleNamespace(publish=lambda _: None), get_clock=lambda: SimpleNamespace(now=lambda: Time()))
        def confirm(prior_camera, prior_z, *a):
            seen['prior'] = list(np.round(prior_camera, 3)); return np.tile([.11, 0, .2], (40, 1)), {'reason': 'accepted'}
        monkeypatch.setattr(st, 'confirm_local', confirm)
        ok, message = st.SoilTarget._scan(proxy)
        assert ok, message
        return seen['prior'], json.loads((frame / 'soil_target.json').read_text())['source']
    assert run_with('') == ([0.0, 0.0, 0.145], 'session_scan+local_depth')              # tanpa semantic: prior = alamat registry (perilaku lama)
    assert run_with(str(sem)) == ([0.1, 0.0, 0.2], 'semantic_map+session_scan')          # dengan semantic: prior = titik tanah lama


def test_optional_sensor_records_no_data_and_final_map_accepts_it(tmp_path, monkeypatch):
    root = tmp_path / 'sesi'; root.mkdir()
    (root / 'mission_info.json').write_text(json.dumps(dict(started='2026-11-03T09:00:00+07:00')))
    frame = root / 'A' / 'f1'; frame.mkdir(parents=True)
    (frame / 'soil_target.json').write_text(json.dumps(dict(session_id='sesi', plant_id='A', soil_surface_map=[0, 0, .1], soil_points=40, frame=str(frame),
                                                            source='semantic_map+session_scan')))
    samples.save_no_sensor(root, 'A', str(frame))
    saved = json.loads((root / 'A' / 'soil_measurement.json').read_text())
    assert saved['sensor_available'] is False and saved['samples'] == [] and not (root / 'soil_measurements.csv').exists()
    def process(command, **kw):
        if 'semantic_plant_map' in command:
            out = root / 'semantic_map'; out.mkdir(); (out / 'semantic_map.json').write_text(json.dumps(dict(plants=[{'id': 'A'}])))
    monkeypatch.setattr(mission, 'run_clean', process)
    def node_for(required):
        params = dict(session_dir=str(root), dry_run=False, registry='r.json', model='m.pt', sensor_required=required, semantic_segmenter='yolo')
        return SimpleNamespace(get_parameter=lambda k: SimpleNamespace(value=params[k]), status=lambda *a, **k: None)
    with pytest.raises(ValueError): mission.ArmPlantMission.generate_session_map(node_for(True), ['A'])     # sensor wajib: tanpa data = tolak
    mission.ArmPlantMission.generate_session_map(node_for(False), ['A'])                                       # sensor opsional: diterima
    doc = json.loads((root / 'semantic_map' / 'semantic_map.json').read_text())
    assert doc['plants'][0]['soil_target']['source'] == 'semantic_map+session_scan'
    assert doc['plants'][0]['soil_measurement']['sensor_available'] is False
