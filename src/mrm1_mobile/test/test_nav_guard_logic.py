"""T0: uji logika murni NavGuardLogic (tanpa ROS, tanpa perangkat keras). Jam disuntik sehingga semua batas waktu deterministik."""
import math

import pytest

from mrm1_mobile.nav_guard_logic import (ACTIVE, ARMED, DISARMED, HOLD, TRIPPED, Geofence, GuardConfig,
                                         NavGuardLogic)


class Clock:
    def __init__(self):
        self.t = 1000.0

    def __call__(self):
        return self.t


class Rig:
    """Sistem sehat: tiap langkah 0,05 s menyuapkan sensor segar, detak jantung, AMCL baik, dan perintah Nav2."""

    def __init__(self, **cfg):
        self.clock = Clock()
        self.g = NavGuardLogic(GuardConfig(**cfg), self.clock)
        self.counter = 0
        self.session = 's1'
        self.nav = (0.2, 0.0)
        self.heartbeat_on = True
        self.scan_on = True
        self.odom_on = True
        self.cmd_on = True
        self.odom_follow = True
        self.scan = dict(front=2.0, rear=2.0, left=1.0, right=1.0)
        self.amcl = (1.0, 2.0, 10.0, 0.05, 3.0)
        self.last = None

    def feed(self):
        if self.heartbeat_on:
            self.counter += 1
            assert self.g.heartbeat(self.session, self.counter)[0]
        if self.scan_on:
            self.g.note_scan(**self.scan)
        if self.odom_on:
            out = self.last
            follow = self.odom_follow and out
            self.g.note_odom(out.linear if follow else 0.0, out.angular if follow else 0.0)
        if self.cmd_on:
            self.g.note_nav_cmd(*self.nav)
        self.g.note_amcl(*self.amcl)

    def step(self, dt=0.05):
        self.clock.t += dt
        self.feed()
        self.last = self.g.step()
        return self.last

    def run(self, seconds, dt=0.05):
        out = None
        for _ in range(int(round(seconds / dt))):
            out = self.step(dt)
        return out

    def armed(self):
        self.feed()
        ok, msg = self.g.arm()
        assert ok, msg
        return self


# ----------------------------------------------------------------------------- ARM
def test_default_disarmed_zero():
    rig = Rig()
    out = rig.step()
    assert (out.state, out.linear, out.angular) == (DISARMED, 0.0, 0.0)


def test_arm_requires_all_preconditions():
    rig = Rig()
    ok, msg = rig.g.arm()
    assert not ok and 'detak' in msg and '/scan' in msg and 'AMCL' in msg   # belum ada masukan sama sekali
    rig.feed()
    assert rig.g.arm()[0]


@pytest.mark.parametrize('mutate,expected', [
    (lambda r: setattr(r, 'heartbeat_on', False), 'detak'),
    (lambda r: setattr(r, 'scan_on', False), '/scan'),
    (lambda r: setattr(r, 'odom_on', False), '/odom'),
    (lambda r: setattr(r, 'amcl', (1, 2, 0, 0.8, 3)), 'AMCL'),
    (lambda r: setattr(r, 'amcl', (1, 2, 0, 0.05, 40)), 'AMCL'),
])
def test_arm_refused_when_a_precondition_fails(mutate, expected):
    rig = Rig()
    rig.feed()
    rig.clock.t += 2.5   # semua data jadi lama dulu (detak jantung boleh sampai 2 s saat ARM)
    mutate(rig)
    rig.feed()
    ok, msg = rig.g.arm()
    assert not ok and expected in msg


def test_arm_refused_with_two_cmd_vel_publishers_or_manual():
    rig = Rig()
    rig.feed()
    rig.g.note_cmd_vel_publishers(2)
    ok, msg = rig.g.arm()
    assert not ok and '/cmd_vel' in msg
    rig.g.note_cmd_vel_publishers(1)
    rig.g.note_manual_control(True)
    ok, msg = rig.g.arm()
    assert not ok and 'manual' in msg
    rig.g.note_manual_control(False)
    assert rig.g.arm()[0]


# ----------------------------------------------------------------------------- detak jantung
def test_heartbeat_session_and_counter_rules():
    rig = Rig()
    assert rig.g.heartbeat('A', 1)[0]
    assert not rig.g.heartbeat('A', 1)[0]            # ganda
    assert not rig.g.heartbeat('A', 0)[0]            # lama
    assert rig.g.heartbeat('A', 2)[0]
    rig.session = 'A'
    rig.counter = 2
    rig.feed()
    assert rig.g.arm()[0]
    assert not rig.g.heartbeat('B', 99)[0]           # sesi lain ditolak saat ARMED
    assert not rig.g.heartbeat('', 1)[0]
    assert not rig.g.heartbeat('A', 'x')[0]


def test_new_session_allowed_only_when_not_armed():
    rig = Rig()
    rig.g.heartbeat('A', 5)
    assert rig.g.heartbeat('B', 1)[0]                # DISARMED: sesi baru boleh


def test_heartbeat_graded_response_then_trip_is_latched():
    rig = Rig().armed()
    rig.run(3.0)
    out = rig.step()
    assert out.state == ACTIVE and out.linear > 0.15
    rig.heartbeat_on = False
    out = rig.run(2.2)                                # > 2 s tanpa detak
    assert out.state == ACTIVE and out.speed_scale == 0.5 and out.linear <= 0.125 + 1e-9
    out = rig.run(3.0)                                # > 5 s
    assert out.state == TRIPPED and out.linear == 0 and 'detak jantung' in out.reason
    rig.heartbeat_on = True
    out = rig.run(2.0)
    assert out.state == TRIPPED                       # terkunci walau detak kembali
    assert not rig.g.arm()[0]                         # harus DISARM dulu
    rig.g.disarm()
    rig.feed()
    assert rig.g.arm()[0]


def test_cancel_goal_flag_emitted_once_on_trip():
    rig = Rig().armed()
    rig.run(0.5)
    rig.heartbeat_on = False
    outs = [rig.step() for _ in range(130)]
    assert sum(1 for o in outs if o.cancel_goal) == 1


def test_max_distance_after_heartbeat_loss_is_bounded():
    """Mengikuti klaim rancangan: jarak tempuh maksimum setelah jaringan putus sekitar 0,88 m (maks 0,9 m)."""
    rig = Rig().armed()
    rig.nav = (0.25, 0.0)
    rig.run(3.0)                                      # sudah penuh kecepatan
    assert rig.last.linear == pytest.approx(0.25, abs=1e-6)
    rig.heartbeat_on = False
    distance, dt = 0.0, 0.05
    for _ in range(int(7.0 / dt)):
        out = rig.step(dt)
        distance += out.linear * dt
    assert rig.last.state == TRIPPED
    assert distance <= 0.90, distance


# ----------------------------------------------------------------------------- penerusan dan batas
def test_clamps_and_reverse_limit():
    rig = Rig().armed()
    rig.nav = (1.0, 2.0)
    out = rig.run(3.0)
    assert out.linear == pytest.approx(0.25) and out.angular == pytest.approx(0.8)
    rig.nav = (-1.0, -2.0)
    out = rig.run(6.0)
    assert out.linear == pytest.approx(-0.10) and out.angular == pytest.approx(-0.8)


def test_acceleration_limited_but_braking_immediate():
    rig = Rig().armed()
    rig.nav = (0.25, 0.0)
    first = rig.step()
    assert first.state == ACTIVE and first.linear < 0.05 and first.limited     # 0,3 m/s2 x 0,05 s
    rig.run(3.0)
    rig.nav = (0.0, 0.0)
    out = rig.step()
    assert out.linear == 0.0                                                    # pengereman langsung


def test_reversal_goes_through_zero():
    rig = Rig().armed()
    rig.nav = (0.2, 0.0)
    rig.run(2.0)
    rig.nav = (-0.1, 0.0)
    out = rig.step()
    assert out.linear == 0.0


def test_goal_done_returns_to_armed():
    rig = Rig().armed()
    rig.run(0.5)
    assert rig.last.state == ACTIVE
    rig.g.note_goal_done()
    rig.nav = (0.0, 0.0)
    out = rig.step()
    assert out.state == ARMED and out.linear == 0


# ----------------------------------------------------------------------------- sensor basi dan lokalisasi
@pytest.mark.parametrize('attr', ['scan_on', 'odom_on'])
def test_stale_sensor_trips(attr):
    rig = Rig().armed()
    rig.run(0.5)
    setattr(rig, attr, False)
    out = rig.run(1.0)
    assert out.state == TRIPPED and out.linear == 0 and ('basi' in out.reason)


def test_amcl_sd_trips_and_jump_trips():
    rig = Rig().armed()
    rig.run(0.5)
    rig.amcl = (1.0, 2.0, 10.0, 0.45, 3.0)
    assert rig.run(0.2).state == TRIPPED
    rig = Rig().armed()
    rig.run(0.5)
    rig.amcl = (2.0, 2.0, 10.0, 0.05, 3.0)           # lompat 1 m
    out = rig.run(0.2)
    assert out.state == TRIPPED and 'melompat' in out.reason


def test_publisher_count_change_trips():
    rig = Rig().armed()
    rig.run(0.5)
    rig.g.note_cmd_vel_publishers(2)
    out = rig.step()
    assert out.state == TRIPPED and '/cmd_vel' in out.reason


def test_manual_control_takes_over_and_cancels():
    rig = Rig().armed()
    rig.run(0.5)
    rig.g.note_manual_control(True)
    out = rig.step()
    assert out.state == DISARMED and out.linear == 0 and out.cancel_goal


def test_stuck_detection_trips_only_after_time():
    rig = Rig()
    rig.odom_follow = False                            # odom selalu diam walau ada perintah
    rig.armed()
    rig.nav = (0.2, 0.0)
    assert rig.run(2.5).state == ACTIVE
    out = rig.run(1.5)
    assert out.state == TRIPPED and 'macet' in out.reason


def test_stuck_timer_resets_when_odom_moves():
    rig = Rig()
    rig.armed()
    rig.odom_follow = False
    rig.run(2.0)
    rig.odom_follow = True
    rig.run(2.0)
    rig.odom_follow = False
    assert rig.run(2.0).state == ACTIVE                # penghitung mulai dari nol lagi


# ----------------------------------------------------------------------------- HOLD (pelatuk ringan)
def test_stale_nav_cmd_holds_and_recovers_after_stable_period():
    rig = Rig().armed()
    rig.run(1.0)
    rig.cmd_on = False
    out = rig.run(0.8)
    assert out.state == HOLD and out.linear == 0 and 'Nav2' in out.reason
    rig.cmd_on = True
    out = rig.run(0.5)
    assert out.state == HOLD                           # belum stabil 1 s
    out = rig.run(1.0)
    assert out.state == ACTIVE


def test_hold_too_long_trips():
    rig = Rig().armed()
    rig.run(1.0)
    rig.cmd_on = False
    out = rig.run(11.5)
    assert out.state == TRIPPED and 'HOLD bertahan' in out.reason


def test_front_obstacle_holds_only_when_moving_forward():
    rig = Rig().armed()
    rig.run(1.0)
    rig.scan['front'] = 0.25
    out = rig.step()
    assert out.state == HOLD and 'depan' in out.reason
    rig.nav = (-0.1, 0.0)                              # mundur menjauh: tidak diblokir oleh halangan depan
    out = rig.run(3.0)
    assert out.state == ACTIVE and out.linear < 0


def test_rear_and_side_obstacles():
    rig = Rig().armed()
    rig.nav = (-0.1, 0.0)
    rig.run(0.5)
    rig.scan['rear'] = 0.2
    assert rig.step().state == HOLD
    rig.scan['rear'] = 2.0
    rig.nav = (0.0, 0.5)
    rig.run(3.0)
    rig.scan['left'] = 0.2
    out = rig.step()
    assert out.state == HOLD and 'sisi' in out.reason


def test_nan_command_is_zero_and_hold():
    rig = Rig().armed()
    rig.run(0.5)
    rig.nav = (float('nan'), 0.0)
    out = rig.step()
    assert out.state == HOLD and out.linear == 0.0 and out.angular == 0.0


# ----------------------------------------------------------------------------- stop dan audit
@pytest.mark.parametrize('prepare', ['armed', 'active', 'tripped', 'disarmed'])
def test_stop_is_always_accepted(prepare):
    rig = Rig()
    if prepare != 'disarmed':
        rig.armed()
        rig.run(0.5)
    if prepare == 'tripped':
        rig.scan_on = False
        rig.run(1.0)
        assert rig.g.state == TRIPPED
    out = rig.g.stop()
    assert out.state == DISARMED and out.linear == 0 and out.angular == 0


def test_events_record_trip_reason():
    rig = Rig().armed()
    rig.run(0.5)
    rig.scan_on = False
    rig.run(1.0)
    kinds = [e[1] for e in rig.g.events]
    assert TRIPPED in kinds and any('/scan' in e[2] for e in rig.g.events)


def test_output_never_nonzero_when_not_active():
    rig = Rig().armed()
    for i in range(200):
        if i == 40:
            rig.heartbeat_on = False
        out = rig.step()
        if out.state != ACTIVE:
            assert out.linear == 0 and out.angular == 0


# ----------------------------------------------------------------------------- geofence
SQUARE = [(0, 0), (10, 0), (10, 8), (0, 8)]


def test_geofence_accepts_inside_goal():
    gf = Geofence(SQUARE, min_wall_m=0.4, max_goal_m=6.0)
    assert gf.validate_goal((5, 4), (4, 3))[0]


@pytest.mark.parametrize('goal,fragment', [
    ((11, 4), 'luar'), ((0.2, 4), 'dinding'), ((5, 7.9), 'dinding'), ((9.8, 4), 'dinding'),
    ((float('nan'), 1), 'tidak valid'),
])
def test_geofence_rejects(goal, fragment):
    gf = Geofence(SQUARE)
    ok, msg = gf.validate_goal(goal, (5, 4))
    assert not ok and fragment in msg


def test_geofence_rejects_far_goal_and_bad_polygon():
    gf = Geofence(SQUARE, max_goal_m=3.0)
    ok, msg = gf.validate_goal((9, 7), (1, 1))
    assert not ok and 'jauh' in msg
    with pytest.raises(ValueError):
        Geofence([(0, 0), (1, 1)])


def test_snapshot_contains_ages_and_state():
    rig = Rig().armed()
    rig.run(0.5)
    snap = rig.g.snapshot()
    assert snap['state'] == ACTIVE and snap['heartbeat_age_s'] == 0.0 and snap['amcl']['sd_xy_m'] == 0.05
    assert Rig().g.snapshot()['scan_age_s'] is None


def test_amcl_jump_while_disarmed_does_not_poison_next_arm():
    """Ditemukan di T1: operator mengatur ulang pose awal saat DISARMED, lalu ARM langsung TRIPPED karena penanda lompatan lama."""
    rig = Rig()
    rig.feed()
    rig.amcl = (4.0, 2.0, 10.0, 0.05, 3.0)              # pose awal diatur ulang 3 m jauhnya saat DISARMED
    rig.feed()
    rig.g.arm()
    rig.feed()
    assert rig.g.arm()[0] or rig.g.state == ARMED
    out = rig.run(1.0)
    assert out.state in (ARMED, ACTIVE) and out.state != TRIPPED


def test_amcl_jump_flag_cleared_on_new_arm():
    rig = Rig().armed()
    rig.run(0.5)
    rig.amcl = (3.0, 2.0, 10.0, 0.05, 3.0)
    assert rig.run(0.2).state == TRIPPED
    rig.g.disarm()
    rig.feed()
    assert rig.g.arm()[0]
    assert rig.run(1.0).state != TRIPPED


def test_require_amcl_false_allows_bench_test_without_localization():
    """Uji bangku (roda diangkat): tanpa AMCL sama sekali, ARM tetap bisa dan tidak TRIP karena AMCL."""
    rig = Rig(require_amcl=False)
    rig.feed = lambda: (rig.g.heartbeat(rig.session, rig.__dict__.__setitem__('counter', rig.counter + 1) or rig.counter),
                        rig.g.note_scan(**rig.scan), rig.g.note_odom(rig.last.linear if rig.last else 0.0, 0.0), rig.g.note_nav_cmd(*rig.nav))
    rig.feed()
    ok, msg = rig.g.arm()
    assert ok, msg
    out = rig.run(2.0)
    assert out.state == ACTIVE and out.linear > 0


def test_require_amcl_true_still_refuses_without_amcl():
    rig = Rig()
    rig.g.heartbeat('s1', 1)
    rig.g.note_scan(2.0, 2.0, 1.0, 1.0)
    rig.g.note_odom(0.0, 0.0)
    assert not rig.g.arm()[0]


def test_snapshot_amcl_carries_yaw_for_the_mission_engine():
    g = Rig().g
    g.note_amcl(1.23456, -2.34567, 90.0, 0.05, 3.0)
    amcl = g.snapshot()['amcl']
    assert amcl['yaw_deg'] == 90.0 and amcl['x'] == 1.235 and amcl['y'] == -2.346
