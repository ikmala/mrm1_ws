"""Pengaman lokalisasi usang (map->odom) pada navigate() worker misi."""
import types
from unittest import mock

import rclpy
from tf2_ros import TransformException

from mrm1_arm import arm_plant_mission as m


class _Clock:
    def __init__(self, now): self.now_s = now
    def now(self): return types.SimpleNamespace(nanoseconds=int(self.now_s * 1e9))


class _Buf:
    def __init__(self, stamp): self.stamp = stamp
    def lookup_transform(self, *a, **k):
        if self.stamp is None: raise TransformException('none')
        sec = int(self.stamp)
        return types.SimpleNamespace(header=types.SimpleNamespace(stamp=types.SimpleNamespace(sec=sec, nanosec=int((self.stamp - sec) * 1e9))))


def make(stamp, now=1000.0, limit=2.0):
    node = object.__new__(m.ArmPlantMission)
    node.frame = 'map'
    node.tf_buffer = _Buf(stamp)
    node.get_clock = lambda: _Clock(now)
    params = {'loc_stale_s': limit, 'loc_stale_grace_s': 3.0, 'gateway': 'http://x', 'integrated': True, 'goal_tol_xy': .17, 'goal_tol_yaw_deg': 16.0, 'nav_timeout_s': 30.0}
    node.get_parameter = lambda k: types.SimpleNamespace(value=params[k])
    return node


def test_fresh_and_future_stamps_are_ok():
    assert make(999.5).loc_fresh()
    assert make(1001.0).loc_fresh()          # stempel AMCL di masa depan = segar


def test_old_or_missing_is_stale():
    assert not make(400.0).loc_fresh()
    assert not make(None).loc_fresh()
    assert make(None).loc_age() is None


def test_navigate_refuses_goal_when_localization_stale():
    node = make(400.0)
    with mock.patch.object(m, '_post') as post, mock.patch.object(m.time, 'sleep'), mock.patch.object(m.time, 'time', side_effect=[0.0, 0.0, 9.0, 9.0, 9.0, 9.0]):
        ok, msg = node.navigate((0, 0, 0))
    assert not ok and 'Lokalisasi macet' in msg
    post.assert_not_called()                  # goal TIDAK dikirim


def test_overshoot_guard_cancels_when_robot_moves_away_after_approach():
    node = make(999.9)
    params = {'loc_stale_s': 2.0, 'loc_stale_grace_s': 3.0, 'gateway': 'http://x', 'integrated': False, 'goal_tol_xy': .27, 'goal_tol_yaw_deg': 16.0, 'nav_timeout_s': 30.0, 'overshoot_m': 0.5}
    node.get_parameter = lambda k: types.SimpleNamespace(value=params[k])
    poses = iter([(0.3, 0, 0), (0.6, 0, 0), (1.2, 0, 0)] + [(1.2, 0, 0)] * 5)
    node.pose = lambda: next(poses)
    calls = []
    def fake_post(url, body, timeout=3.0):
        calls.append(url)
        return {'success': True, 'generation': 7}
    with mock.patch.object(m, '_post', side_effect=fake_post), mock.patch.object(m.time, 'sleep'):
        ok, msg = node.navigate((0.0, 0.0, 0.0), via=False)
    assert not ok and 'menjauh' in msg
    assert any(u.endswith('/api/nav2/cancel-goal') for u in calls)


def _rot_node(poses, **extra):
    node = make(999.9)
    params = {'loc_stale_s': 2.0, 'loc_stale_grace_s': 3.0, 'gateway': 'http://x', 'gateway_url': 'http://g', 'integrated': True,
              'goal_tol_xy': .27, 'goal_tol_yaw_deg': 16.0, 'nav_timeout_s': 30.0, 'overshoot_m': 0.5, 'rotate_in_place': True,
              'rotate_trigger_m': 0.22, 'rotate_timeout_s': 5.0}
    params.update(extra)
    node.get_parameter = lambda k: types.SimpleNamespace(value=params[k])
    seq = iter(poses)
    last = [poses[-1]]
    def pose():
        try: last[0] = next(seq)
        except StopIteration: pass
        return last[0]
    node.pose = pose
    node.status = lambda *a, **k: None
    node.log = lambda *a, **k: None
    node.current_pid = 'P'
    return node


def test_rotate_in_place_turns_with_zero_linear_then_stops():
    node = _rot_node([(0, 0, -1.5), (0, 0, -0.8), (0, 0, -0.1), (0, 0, 0.0)] + [(0, 0, 0.0)] * 30)
    sent = []
    with mock.patch.object(m, '_post', side_effect=lambda url, body, timeout=3.0: (sent.append((url, body)) or {'success': True})), \
            mock.patch.object(m.time, 'sleep'):
        ok, msg = node.rotate_to(0.0, 16.0, generation=3)
    assert ok and 'putar di tempat' in msg
    cmds = [b for u, b in sent if u.endswith('/api/cmd_vel')]
    assert all(c['linear'] == 0.0 for c in cmds)
    assert any(c['angular'] > 0 for c in cmds) and cmds[-1] == {'linear': 0.0, 'angular': 0.0}
    assert any(u.endswith('/api/nav2/cancel-goal') for u, _ in sent)


def test_rotate_in_place_aborts_if_robot_drifts():
    node = _rot_node([(0, 0, -1.5), (0.6, 0, -1.4)] + [(0.6, 0, -1.4)] * 10)
    with mock.patch.object(m, '_post', return_value={'success': True}), mock.patch.object(m.time, 'sleep'):
        ok, msg = node.rotate_to(0.0, 16.0)
    assert not ok and 'bergeser' in msg


class _Sim:
    """Robot tiruan: tiap perintah cmd_vel memajukan keadaan 0,1 detik (respon 50%)."""
    def __init__(self, x, y, yaw, lin_sign=1.0):
        self.x, self.y, self.yaw, self.lin_sign = x, y, yaw, lin_sign
        self.sent = []
    def post(self, url, body, timeout=3.0):
        self.sent.append((url, body))
        if url.endswith('/api/cmd_vel'):
            v, w = body['linear'] * 0.5 * self.lin_sign, body['angular'] * 0.5
            self.yaw += w * 0.1
            self.x += v * 0.1 * __import__('math').cos(self.yaw)
            self.y += v * 0.1 * __import__('math').sin(self.yaw)
        return {'success': True}
    def pose(self):
        return (self.x, self.y, self.yaw)


def _sim_node(sim):
    node = _rot_node([(0, 0, 0)], goal_tol_xy=0.27, rotate_timeout_s=60.0)
    node.pose = sim.pose
    return node


def test_final_approach_faces_drives_straight_then_rotates():
    sim = _Sim(0.0, 0.0, -1.57)
    node = _sim_node(sim)
    with mock.patch.object(m, '_post', side_effect=sim.post), mock.patch.object(m.time, 'sleep'), \
            mock.patch.object(m.time, 'time', side_effect=(i * 0.02 for i in __import__("itertools").count())):
        ok, msg = node.final_approach(0.5, 0.0, 0.0, 16.0, generation=5)
    assert ok, msg
    cmds = [b for u, b in sim.sent if u.endswith('/api/cmd_vel')]
    assert any(c['linear'] > 0 for c in cmds)
    assert cmds[-1] == {'linear': 0.0, 'angular': 0.0}
    assert any(u.endswith('/api/nav2/cancel-goal') for u, _ in sim.sent)
    assert abs(sim.yaw) < 0.3 and abs(sim.x - 0.5) < 0.3


def test_final_approach_aborts_when_robot_moves_away_while_driving():
    sim = _Sim(0.0, 0.0, 0.0, lin_sign=-1.0)       # motor terbalik: maju malah mundur
    node = _sim_node(sim)
    with mock.patch.object(m, '_post', side_effect=sim.post), mock.patch.object(m.time, 'sleep'), \
            mock.patch.object(m.time, 'time', side_effect=(i * 0.02 for i in __import__("itertools").count())):
        ok, msg = node.final_approach(0.6, 0.0, 0.0, 16.0)
    assert not ok and 'menjauh' in msg


def test_frame_brightness_detects_dark_and_bright(tmp_path):
    import numpy as np, cv2
    d = tmp_path / 'f'; d.mkdir()
    cv2.imwrite(str(d / 'rgb.png'), np.full((8, 8, 3), 30, np.uint8))
    assert m.frame_brightness(d) < m.LOW_LIGHT_MEAN
    cv2.imwrite(str(d / 'rgb.png'), np.full((8, 8, 3), 120, np.uint8))
    assert m.frame_brightness(d) > m.LOW_LIGHT_MEAN
    assert m.frame_brightness(tmp_path / 'tidak_ada') is None


def test_nav_fail_streak_counts_and_resets():
    node = make(999.9)
    node.nav_fail_streak = 0
    results = iter([(False, 'x'), (False, 'y'), (True, 'ok'), (False, 'z')])
    node._navigate = lambda goal, via=False: next(results)
    assert node.navigate((0, 0, 0))[0] is False and node.nav_fail_streak == 1
    assert node.navigate((0, 0, 0))[0] is False and node.nav_fail_streak == 2
    assert node.navigate((0, 0, 0))[0] is True and node.nav_fail_streak == 0
    assert node.navigate((0, 0, 0))[0] is False and node.nav_fail_streak == 1


def test_write_diag_saves_samples(tmp_path):
    import json
    from collections import deque
    node = make(999.9)
    params = {'status_path': str(tmp_path / 'status.json')}
    node.get_parameter = lambda k: types.SimpleNamespace(value=params[k])
    node.nav_fail_streak = 2
    node.loc_samples = deque([(1.0, 0.1), (2.0, 5.5)], maxlen=10)
    node.write_diag('Navigasi: gagal')
    data = json.loads((tmp_path / 'diag.json').read_text())
    assert data['kegagalan_beruntun'] == 2 and data['sampel_umur_map_odom_worker'][1][1] == 5.5


def _rec_node(params_extra=None):
    node = make(999.9)
    params = {'nav2_recoveries': 2, 'gateway': 'http://x'}
    params.update(params_extra or {})
    node.get_parameter = lambda k: types.SimpleNamespace(value=params[k])
    node.nav_fail_streak = 0
    node.nav2_recoveries = 0
    node.last_fail_tf_stale = False
    node.log = lambda *a, **k: None
    return node


def test_navigate_recovers_nav2_then_retries_goal():
    node = _rec_node()
    calls = []

    def fake_nav(goal, via=False):
        calls.append('nav')
        if len(calls) == 1:
            node.last_fail_tf_stale = True
            return False, 'Navigasi: Nav2 kehilangan posisi (TF basi)'
        return True, 'tiba'
    node._navigate = fake_nav
    node.recover_nav2 = lambda: calls.append('recover') or True
    ok, msg = node.navigate((0, 0, 0))
    assert ok and calls == ['nav', 'recover', 'nav'] and node.nav_fail_streak == 0


def test_navigate_stops_after_recovery_limit():
    node = _rec_node({'nav2_recoveries': 1})
    calls = []

    def fake_nav(goal, via=False):
        calls.append('nav')
        node.last_fail_tf_stale = True
        return False, 'Navigasi: TF basi'
    node._navigate = fake_nav
    node.recover_nav2 = lambda: calls.append('recover') or True
    ok, msg = node.navigate((0, 0, 0))
    assert not ok and calls == ['nav', 'recover', 'nav'] and node.nav_fail_streak >= 2


def test_recover_nav2_restarts_with_last_pose_and_waits_active():
    node = _rec_node()
    node.pose = lambda: (1.5, -2.0, 0.3)
    node.status = lambda *a, **k: None
    node.current_pid = 'P'
    node.nav2_active = lambda: True
    node.loc_fresh = lambda wait_s=0.0: True
    sent = []
    with mock.patch.object(m, '_post', side_effect=lambda url, body, timeout=3.0: (sent.append((url, body)) or {'success': True})), mock.patch.object(m.time, 'sleep'), \
            mock.patch.object(m.time, 'time', side_effect=(i * 0.5 for i in __import__('itertools').count())):
        assert node.recover_nav2() is True
    assert sent[0][0].endswith('/api/initialpose') and sent[0][1] == {'x': 1.5, 'y': -2.0, 'yaw': 0.3}


def test_capture_plant_refuses_when_localization_stale(tmp_path):
    node = make(400.0)                       # map->odom basi
    params = {'session_dir': str(tmp_path), 'loc_stale_s': 2.0}
    node.get_parameter = lambda k: types.SimpleNamespace(value=params[k])
    node.status = lambda *a, **k: None
    node.set_tilt = lambda angle=None: (True, 'ok')
    with mock.patch.object(m.time, 'sleep'), mock.patch.object(m.time, 'time', side_effect=(i * 2.0 for i in __import__('itertools').count())):
        ok, msg = node.capture_plant('P1')
    assert not ok and 'lokalisasi macet' in msg
