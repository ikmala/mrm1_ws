"""mission_plan + mission_engine dengan dunia palsu (tanpa robot, tanpa ROS)."""
import json
import math
import os
import sys

import pytest

from mrm1_mobile import mission_engine as me
from mrm1_mobile import mission_plan as mp

REGISTRY = os.path.expanduser('~/mrm1_ws/maps/peta_Greenhouse_plants.json')
LAPTOP = os.path.expanduser('~/MRM1/backend')


# ----------------------------------------------------------------------------- rencana
@pytest.mark.skipif(not (os.path.isfile(REGISTRY) and os.path.isdir(LAPTOP)), reason='registry/laptop tidak ada')
def test_aisle_plan_identical_to_laptop_on_real_registry():
    sys.path.insert(0, LAPTOP)
    from mrm1_dashboard.features.plants.stations import aisle_plan as original
    import copy
    doc = json.load(open(REGISTRY))
    ids = [p['id'] for p in doc['plants']]
    for with_opposite in (True, False):
        assert mp.aisle_plan(copy.deepcopy(doc), ids, with_opposite) == original(copy.deepcopy(doc), ids, with_opposite)
    subset = ids[:5]
    assert mp.aisle_plan(copy.deepcopy(doc), subset) == original(copy.deepcopy(doc), subset)
    assert len(mp.aisle_plan(copy.deepcopy(doc), ids)) >= 25


def test_aisle_plan_unknown_id():
    with pytest.raises(ValueError):
        mp.aisle_plan(dict(plants=[]), ['X-1'])


def test_split_goal_limits_each_leg_and_ends_at_goal():
    assert mp.split_goal((0, 0), (3, 4, 1.0)) == [(3.0, 4.0, 1.0)]                         # 5 m: satu goal
    legs = mp.split_goal((0, 0), (0, 12, 2.0), 5.0)
    assert len(legs) == 3 and legs[-1] == (0.0, 12.0, 2.0)
    prev = (0.0, 0.0)
    for x, y, _ in legs:
        assert math.hypot(x - prev[0], y - prev[1]) <= 5.0 + 1e-9
        prev = (x, y)
    assert abs(legs[0][2] - math.pi / 2) < 1e-9                                            # antara menghadap arah jalan


# ----------------------------------------------------------------------------- dunia palsu
class World:
    """Robot titik: bergerak 0,5 m/s menuju goal; yaw langsung.  `faults` = {nomor_goal: fungsi(world)} dijalankan saat goal ke-n dikirim."""

    def __init__(self, pose=(0.0, 0.0, 0.0), speed=0.5):
        self.pose_v, self.t, self.speed = list(pose), 0.0, speed
        self.guard, self.goal, self.sent, self.cancels = 'ARMED', None, [], 0
        self.reject = lambda x, y, yaw: None          # kembalikan teks alasan untuk menolak
        self.frozen = False                           # robot tidak bergerak (macet)
        self.hooks = {}                               # waktu -> fungsi
        self.captures, self.tilts, self.tilt_ok, self.capture_ok = [], [], True, lambda cmd: True
        self.nav, self.cap, self.tiltp = self, self, self

    # nav
    def send_goal(self, x, y, yaw):
        reason = self.reject(x, y, yaw)
        if reason:
            return False, reason
        self.sent.append((x, y, yaw))
        self.goal = (x, y, yaw)
        return True, 'ok'

    def pose(self):
        return tuple(self.pose_v)

    def goal_active(self):
        return self.goal is not None

    def cancel(self):
        self.cancels += 1
        self.goal = None

    def guard_state(self):
        return self.guard

    # capture / tilt
    def capture(self, cmd):
        self.captures.append(cmd)
        return dict(ok=bool(self.capture_ok(cmd)), frames=cmd['count'], error=None if self.capture_ok(cmd) else 'kamera mati')

    def set_tilt(self, servo):
        self.tilts.append(servo)
        return self.tilt_ok

    # waktu
    def sleep(self, dt):
        self.t += dt
        for at in sorted(k for k in self.hooks if k <= self.t):
            self.hooks.pop(at)(self)
        if self.goal and not self.frozen:
            gx, gy, gyaw = self.goal
            d = math.hypot(gx - self.pose_v[0], gy - self.pose_v[1])
            step = self.speed * dt
            if d <= step:
                self.pose_v[:] = [gx, gy, gyaw]
                self.goal = None
            else:
                self.pose_v[0] += (gx - self.pose_v[0]) * step / d
                self.pose_v[1] += (gy - self.pose_v[1]) * step / d

    def clock(self):
        return self.t


STOPS = [dict(plant='P-01', station='depan', x=2.0, y=0.0, yaw=0.0, aisle=1, leg='berangkat'),
         dict(plant='P-01', station='seberang', x=2.0, y=2.0, yaw=math.pi, aisle=1, leg='pulang'),
         dict(plant='P-02', station='depan', x=4.0, y=0.0, yaw=0.0, aisle=1, leg='berangkat')]


def make(tmp_path, world=None, stops=None, home=(0.0, 0.0, 0.0), settings=None, mission_id='M1'):
    world = world or World()
    store = me.MissionStore(str(tmp_path), mission_id)
    mission = me.new_mission(mission_id, stops if stops is not None else STOPS, home=home, settings=settings, now=1000.0)
    store.save(mission)
    engine = me.MissionEngine(store, mission, world.nav, world.cap, world.tiltp, sleep=world.sleep, clock=world.clock)
    return world, store, engine


# ----------------------------------------------------------------------------- jalur normal
def test_full_mission_completes_with_sweep_per_station(tmp_path):
    world, store, engine = make(tmp_path)
    ok, msg = engine.start()
    assert ok and engine.m['state'] == me.COMPLETED
    assert [s['status'] for s in engine.m['stops']] == [me.DONE] * 3 and engine.m['frames'] == 9
    assert world.tilts == [45, 85, 115, 55] * 3                                              # sapuan lalu kembali ke bidik, tiap stasiun
    first = [c for c in world.captures if c['plant_id'] == 'P-01'][:3]
    assert [c['view'] for c in first] == ['bawah', 'tengah', 'atas'] and [c['reference'] for c in first] == [True, False, False]
    assert {c['sweep_id'] for c in first} == {'M1_P-01_depan'}
    assert any(c['plant_id'] == 'P-01__seberang' and c['station'] == 'seberang' for c in world.captures)
    assert math.hypot(world.pose_v[0], world.pose_v[1]) <= 0.35 and engine.m['home_done']       # kembali ke home (dalam toleransi)
    kinds = [e['type'] for e in store.events()]
    assert kinds.count('stop_done') == 3 and kinds[-1] == 'state'
    assert store.load()['state'] == me.COMPLETED                                            # snapshot di disk


def test_engine_never_sends_goal_when_guard_not_armed(tmp_path):
    world, store, engine = make(tmp_path)
    world.guard = 'DISARMED'
    ok, msg = engine.start()
    assert not ok and 'ARM' in msg and world.sent == [] and engine.m['state'] == me.PLANNED


def test_long_leg_split_and_each_goal_at_most_5m(tmp_path):
    far = [dict(plant='P-09', station='depan', x=12.0, y=0.0, yaw=0.0, aisle=1, leg='berangkat')]
    world, store, engine = make(tmp_path, stops=far, home=None)
    assert engine.start()[0]
    prev = (0.0, 0.0)
    for x, y, _ in world.sent:
        assert math.hypot(x - prev[0], y - prev[1]) <= 5.0 + 1e-6
        prev = (x, y)
    assert len(world.sent) == 3 and world.sent[-1] == (12.0, 0.0, 0.0)


# ----------------------------------------------------------------------------- kegagalan stasiun
def test_rejected_station_is_skipped_without_retry_and_mission_continues(tmp_path):
    world, store, engine = make(tmp_path)
    world.reject = lambda x, y, yaw: 'di luar geofence' if (x, y) == (2.0, 2.0) else None
    assert engine.start()[0]
    statuses = {(s['plant'], s['station']): s for s in engine.m['stops']}
    skipped = statuses[('P-01', 'seberang')]
    assert skipped['status'] == me.SKIPPED and 'geofence' in skipped['note'] and skipped['attempts'] == 1       # tidak diulang
    assert statuses[('P-02', 'depan')]['status'] == me.DONE and engine.m['state'] == me.COMPLETED


def test_stalled_robot_is_cancelled_retried_then_skipped(tmp_path):
    world, store, engine = make(tmp_path, stops=STOPS[:1], home=None, settings=dict(stall_s=5.0, attempts=2))
    world.frozen = True
    assert engine.start()[0]
    stop = engine.m['stops'][0]
    assert stop['status'] == me.SKIPPED and 'macet' in stop['note'] and stop['attempts'] == 2 and world.cancels >= 2 and world.captures == []


def test_capture_failure_one_view_keeps_others_all_fail_skips(tmp_path):
    world, store, engine = make(tmp_path, stops=STOPS[:1], home=None)
    world.capture_ok = lambda cmd: cmd['view'] != 'tengah'
    assert engine.start()[0]
    assert engine.m['stops'][0]['views_done'] == ['bawah', 'atas'] and engine.m['stops'][0]['status'] == me.DONE
    world2, _, engine2 = make(tmp_path / 'b', stops=STOPS[:1], home=None)
    world2.capture_ok = lambda cmd: False
    assert engine2.start()[0]
    assert engine2.m['stops'][0]['status'] == me.SKIPPED and engine2.m['frames'] == 0


def test_tilt_failure_skips_station_not_done(tmp_path):
    world, store, engine = make(tmp_path, stops=STOPS[:1], home=None)
    world.tilt_ok = False
    assert engine.start()[0]
    stop = engine.m['stops'][0]
    assert stop['status'] == me.SKIPPED and 'servo' in stop['note'] and world.captures == []


# ----------------------------------------------------------------------------- jeda, penjaga, lanjut
def test_guard_trip_midway_pauses_cancels_and_resume_needs_arm_and_confirmation(tmp_path):
    world, store, engine = make(tmp_path)
    world.hooks[3.0] = lambda w: setattr(w, 'guard', 'TRIPPED')                              # trip saat menuju stasiun pertama
    ok, msg = engine.start()
    assert not ok and engine.m['state'] == me.PAUSED and 'TRIPPED' in engine.m['reason'] and world.cancels >= 1
    sent_before = len(world.sent)
    assert engine.resume(confirmed=False)[0] is False                                        # tanpa konfirmasi
    ok, msg = engine.resume(confirmed=True)
    assert not ok and 'ARM' in msg and len(world.sent) == sent_before                         # penjaga masih TRIPPED: tidak bergerak
    world.guard = 'ARMED'
    ok, msg = engine.resume(confirmed=True)
    assert ok and engine.m['state'] == me.COMPLETED and [s['status'] for s in engine.m['stops']] == [me.DONE] * 3


def test_pause_request_stops_and_resume_does_not_repeat_saved_views(tmp_path):
    world, store, engine = make(tmp_path, stops=STOPS[:1], home=None)
    calls = {'n': 0}
    original = world.capture

    def capture_then_pause(cmd):
        calls['n'] += 1
        ack = original(cmd)
        if calls['n'] == 1:
            engine.request('pause')
        return ack
    engine.capture = type('C', (), {'capture': staticmethod(capture_then_pause)})()
    ok, _ = engine.start()
    assert not ok and engine.m['state'] == me.PAUSED and engine.m['stops'][0]['views_done'] == ['bawah']
    engine._stop = None
    assert engine.resume(True)[0]
    views = [c['view'] for c in world.captures]
    assert views == ['bawah', 'tengah', 'atas'] and engine.m['stops'][0]['status'] == me.DONE      # 'bawah' TIDAK diulang


def test_abort_is_final(tmp_path):
    world, store, engine = make(tmp_path)
    world.hooks[2.0] = lambda w: engine.request('abort')
    assert engine.start()[0] is False
    assert engine.m['state'] == me.ABORTED and world.goal is None
    assert engine.resume(True)[0] is False


# ----------------------------------------------------------------------------- persistensi dan reboot
def test_load_after_crash_is_interrupted_and_never_moves_by_itself(tmp_path):
    world, store, engine = make(tmp_path)
    engine.m['state'] = me.RUNNING                                                           # seolah proses mati saat misi berjalan
    engine.m['stops'][0].update(status=me.DONE, views_done=['bawah', 'tengah', 'atas'])
    store.save(engine.m)
    world2 = World()
    loaded = me.MissionEngine.load(store, world2.nav, world2.cap, world2.tiltp, sleep=world2.sleep, clock=world2.clock)
    assert loaded.m['state'] == me.INTERRUPTED and world2.sent == [] and world2.captures == [] and world2.tilts == []
    assert any(e['type'] == 'interrupted_on_load' for e in store.events())
    assert loaded.resume(False)[0] is False and world2.sent == []
    assert loaded.resume(True)[0] and loaded.m['state'] == me.COMPLETED
    assert loaded.m['stops'][0]['status'] == me.DONE and not any(c['plant_id'] == 'P-01' and c['station'] == 'depan' for c in world2.captures)


def test_load_of_finished_or_planned_mission_keeps_state(tmp_path):
    world, store, engine = make(tmp_path)
    engine.start()
    again = me.MissionEngine.load(store, world.nav, world.cap, world.tiltp, sleep=world.sleep, clock=world.clock)
    assert again.m['state'] == me.COMPLETED


def test_events_log_tolerates_truncated_last_line_and_snapshot_is_atomic(tmp_path):
    world, store, engine = make(tmp_path)
    engine.start()
    with open(os.path.join(store.dir, 'events.jsonl'), 'a') as handle:
        handle.write('{"t": 1, "type": "terpotong')
    assert store.events()[-1]['type'] == 'state'
    assert not os.path.exists(store.snapshot_path + '.tmp')


@pytest.mark.parametrize('bad', ['', '../x', 'a/b', '.hidden'])
def test_store_rejects_bad_mission_id(tmp_path, bad):
    with pytest.raises(ValueError):
        me.MissionStore(str(tmp_path), bad)


def test_incomplete_station_coordinates_are_skipped(tmp_path):
    world, store, engine = make(tmp_path, stops=[dict(plant='P-01', station='depan', x=None, y=0.0, yaw=0.0)], home=None)
    assert engine.start()[0]
    assert engine.m['stops'][0]['status'] == me.SKIPPED and world.sent == []


def test_goal_refused_because_guard_dropped_pauses_instead_of_skipping(tmp_path):
    world, store, engine = make(tmp_path, stops=STOPS[:1], home=None)

    def refuse_and_drop(x, y, yaw):
        world.guard = 'DISARMED'
        return 'Penjaga harus ARMED/ACTIVE untuk mengirim goal'
    world.reject = refuse_and_drop
    ok, _ = engine.start()
    assert not ok and engine.m['state'] == me.PAUSED and engine.m['stops'][0]['status'] != me.SKIPPED
