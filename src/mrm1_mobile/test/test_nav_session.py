"""nav_session: bagian murni (perintah peluncuran dan keputusan siap/tidak).  Tidak menyentuh ROS atau proses."""
import math

import pytest

from mrm1_mobile.nav_session import build_launch_command, decide_ready

REQ = (1.0, -2.0, 0.5)
T0 = 1000.0


def _amcl(**kw):
    base = dict(x=1.02, y=-2.03, yaw=0.52, sd_xy=0.10, sd_yaw_deg=4.0, stamp=T0 + 5.0)
    base.update(kw)
    return base


GOOD = dict(score=0.93, inlier=0.95)


def test_launch_command_cmd_relay_is_off_by_default_and_passes_pose():
    cmd = ' '.join(build_launch_command('/m/peta.yaml', (1.0, -2.0, 0.5)))
    assert 'cmd_relay:=false' in cmd and 'cmd_relay:=true' not in cmd
    assert 'initial_x:=1.0000' in cmd and 'initial_y:=-2.0000' in cmd and 'initial_yaw:=0.50000' in cmd
    assert 'MRM1_ROS_DOMAIN_ID=2' in cmd and 'map:=/m/peta.yaml' in cmd and 'src_domain:=0' in cmd


def test_launch_command_enables_cmd_relay_only_when_explicitly_requested():
    cmd = ' '.join(build_launch_command('/m/peta.yaml', (1.0, -2.0, 0.5), cmd_relay=True))
    assert 'cmd_relay:=true' in cmd and 'cmd_relay:=false' not in cmd
    assert 'cmd_relay:=false' in ' '.join(build_launch_command('/m/peta.yaml', (1.0, -2.0, 0.5), cmd_relay=False))


def test_ready_when_everything_is_good():
    ready, reasons = decide_ready(REQ, _amcl(), GOOD, T0)
    assert ready and reasons == []


def test_not_ready_without_amcl():
    ready, reasons = decide_ready(REQ, None, GOOD, T0)
    assert not ready and 'belum ada pose AMCL' in reasons[0]


def test_stale_latched_pose_from_old_session_is_rejected():
    ready, reasons = decide_ready(REQ, _amcl(stamp=T0 - 3600.0), GOOD, T0)
    assert not ready and any('lebih tua dari awal sesi' in r for r in reasons)


@pytest.mark.parametrize('kw,fragment', [
    (dict(sd_xy=0.45), 'belum konvergen'),
    (dict(sd_yaw_deg=40.0), 'belum konvergen'),
    (dict(x=1.5), 'menyimpang'),
    (dict(yaw=0.5 + math.radians(25)), 'menyimpang'),
])
def test_each_failed_condition_is_reported(kw, fragment):
    ready, reasons = decide_ready(REQ, _amcl(**kw), GOOD, T0)
    assert not ready and any(fragment in r for r in reasons)


def test_yaw_difference_wraps_around_pi():
    ready, _ = decide_ready((0.0, 0.0, math.radians(179)), _amcl(x=0.0, y=0.0, yaw=math.radians(-179)), GOOD, T0)
    assert ready                                                    # selisih nyata 2 derajat, bukan 358


@pytest.mark.parametrize('match', [dict(score=0.5, inlier=0.95), dict(score=0.93, inlier=0.6), None, dict(score=math.nan, inlier=0.9)])
def test_poor_or_missing_lidar_map_match_blocks_readiness(match):
    ready, reasons = decide_ready(REQ, _amcl(), match, T0)
    assert not ready and any('lidar' in r or 'pemindaian' in r for r in reasons)


def test_multiple_problems_are_all_listed():
    ready, reasons = decide_ready(REQ, _amcl(sd_xy=0.9, x=3.0), dict(score=0.3, inlier=0.3), T0)
    assert not ready and len(reasons) == 3


def test_pose_error_rejects_outside_map_in_wall_and_non_finite():
    import numpy as np
    from mrm1_mobile.nav_session import pose_error
    from mrm1_mobile.pose_refine import MapGrid
    occ = np.zeros((100, 100), dtype=bool)
    occ[:, 0:3] = True                                              # dinding kiri
    grid = MapGrid.from_occupied(occ, 0.05, (0.0, 0.0))
    assert pose_error(grid, (2.5, 2.5, 0.0)) is None                # ruang bebas
    assert 'di luar peta' in pose_error(grid, (9.0, 2.5, 0.0))
    assert 'di luar peta' in pose_error(grid, (-1.0, 2.5, 0.0))
    assert 'dinding' in pose_error(grid, (0.1, 2.5, 0.0))
    assert 'tidak berhingga' in pose_error(grid, (math.nan, 2.5, 0.0))


def test_active_goal_blocks_readiness_even_when_everything_else_is_good():
    ready, reasons = decide_ready(REQ, _amcl(), GOOD, T0, active_goals=1)
    assert not ready and any('goal Nav2 yang aktif' in r for r in reasons)


def test_unreadable_goal_status_is_fail_closed():
    ready, reasons = decide_ready(REQ, _amcl(), GOOD, T0, active_goals=None)
    assert not ready and any('tidak bisa dibaca' in r for r in reasons)


def test_no_active_goal_default_keeps_old_behaviour():
    assert decide_ready(REQ, _amcl(), GOOD, T0)[0] is True and decide_ready(REQ, _amcl(), GOOD, T0, active_goals=0)[0] is True


def test_active_goal_reported_even_without_amcl():
    ready, reasons = decide_ready(REQ, None, None, T0, active_goals=2)
    assert not ready and any('2 goal Nav2' in r for r in reasons) and any('belum ada pose AMCL' in r for r in reasons)


# ----------------------------------------------------------------------------- goals_from_message (gagal-tertutup)
import time as _time

from mrm1_mobile.nav_session import goals_from_message


def _msg(**kw):
    base = dict(t=_time.time(), live=0, actions={}, servers={'/navigate_to_pose': True}, uptime_s=30.0)
    base.update(kw)
    return base


def test_goals_trusted_only_with_fresh_message_from_established_relay():
    assert goals_from_message(_msg(live=0), _time.time()) == 0
    assert goals_from_message(_msg(live=2), _time.time()) == 2


@pytest.mark.parametrize('bad', [None, {}, 'x', dict(t='bukan-angka', live=0, uptime_s=30, servers={'a': True}), dict(live=0, uptime_s=30)])
def test_goals_unreadable_or_malformed_message_is_untrusted(bad):
    assert goals_from_message(bad, _time.time()) is None


def test_goals_stale_message_means_relay_down_so_untrusted():
    assert goals_from_message(_msg(t=_time.time() - 10.0), _time.time()) is None


def test_goals_new_relay_has_not_had_time_to_discover_so_untrusted():
    assert goals_from_message(_msg(uptime_s=2.0), _time.time()) is None


def test_goals_without_any_ready_nav2_action_server_is_untrusted():
    assert goals_from_message(_msg(servers={'/navigate_to_pose': False, '/follow_waypoints': False}), _time.time()) is None
    assert goals_from_message(_msg(servers={}), _time.time()) is None


def test_goals_message_from_the_future_is_untrusted():
    assert goals_from_message(_msg(t=_time.time() + 60.0), _time.time()) is None


# ----------------------------------------------------------------------------- validate_goal dan load_geofence
import json as _json

import numpy as np

from mrm1_mobile.nav_guard_logic import Geofence
from mrm1_mobile.nav_session import load_geofence, validate_goal
from mrm1_mobile.pose_refine import MapGrid

ROOM_POLY = [(0.5, 0.5), (9.5, 0.5), (9.5, 7.5), (0.5, 7.5)]


def _room(wall_split=False, unknown_patch=False):
    occ = np.zeros((160, 200), dtype=bool)                       # 10 m x 8 m, resolusi 0,05
    occ[:2, :] = occ[-2:, :] = occ[:, :2] = occ[:, -2:] = True
    if wall_split:
        occ[:, 98:102] = True                                    # dinding penuh di tengah: dua ruang terpisah
    grid = MapGrid.from_occupied(occ, 0.05, (0.0, 0.0))
    known = np.ones_like(occ)
    if unknown_patch:
        known[60:100, 20:60] = False                             # area tidak dikenal
    grid.known_free = known & ~occ
    return grid


GEO = Geofence(ROOM_POLY, min_wall_m=0.4, max_goal_m=6.0)


def test_goal_ok_in_open_room():
    ok, reasons = validate_goal(_room(), GEO, (5.0, 4.0, 0.0), (3.0, 3.0))
    assert ok and reasons == []


@pytest.mark.parametrize('goal,fragment', [
    ((12.0, 4.0, 0.0), 'di luar greenhouse'),
    ((0.7, 4.0, 0.0), 'dekat dinding'),
    ((9.0, 7.0, math.nan), 'tidak berhingga'),
])
def test_goal_rejections_from_geofence_and_inputs(goal, fragment):
    ok, reasons = validate_goal(_room(), GEO, goal, (3.0, 3.0))
    assert not ok and any(fragment in r for r in reasons)


def test_goal_too_far_is_rejected():
    ok, reasons = validate_goal(_room(), Geofence(ROOM_POLY, 0.4, 3.0), (9.0, 4.0, 0.0), (2.0, 4.0))
    assert not ok and any('terlalu jauh' in r for r in reasons)


def test_goal_in_unknown_area_is_rejected():
    ok, reasons = validate_goal(_room(unknown_patch=True), GEO, (2.0, 4.5, 0.0), (6.0, 2.0))
    assert not ok and any('tidak dikenal' in r for r in reasons)


def test_goal_behind_a_wall_is_rejected_as_unreachable():
    ok, reasons = validate_goal(_room(wall_split=True), GEO, (7.0, 4.0, 0.0), (3.0, 4.0))
    assert not ok and any('tidak terhubung' in r for r in reasons)


def test_goal_rejected_if_robot_pose_is_inside_a_wall():
    ok, reasons = validate_goal(_room(wall_split=True), GEO, (7.0, 4.0, 0.0), (4.95, 4.0))       # robot tepat di dinding tengah
    assert not ok and any('tidak berada di ruang bebas' in r for r in reasons)


@pytest.mark.parametrize('goals,fragment', [(1, 'masih ada 1 goal'), (None, 'tidak bisa dibaca')])
def test_goal_rejected_while_a_goal_is_active_or_status_unknown(goals, fragment):
    ok, reasons = validate_goal(_room(), GEO, (5.0, 4.0, 0.0), (3.0, 3.0), active_goals=goals)
    assert not ok and any(fragment in r for r in reasons)


def test_all_failing_reasons_are_listed():
    ok, reasons = validate_goal(_room(wall_split=True), GEO, (7.0, 7.45, 0.0), (3.0, 4.0), active_goals=2)
    assert not ok and len(reasons) >= 3


def _write_geofence(tmp_path, **override):
    import hashlib
    pgm = tmp_path / 'm.pgm'
    pgm.write_bytes(b'P5 data peta uji')
    data = dict(polygon=ROOM_POLY, reviewed=True, map_md5=hashlib.md5(pgm.read_bytes()).hexdigest())
    data.update(override)
    path = tmp_path / 'm_geofence.json'
    path.write_text(_json.dumps(data))
    return str(path), str(tmp_path / 'm.yaml')


def test_load_geofence_ok(tmp_path):
    path, yaml_path = _write_geofence(tmp_path)
    geofence, problem = load_geofence(path, yaml_path)
    assert problem is None and geofence.max_goal_m == 6.0


@pytest.mark.parametrize('override,fragment', [(dict(reviewed=False), 'BELUM disetujui'), (dict(reviewed='true'), 'BELUM disetujui'),
                                               (dict(map_md5='0' * 32), 'peta yang berbeda'), (dict(polygon=[(0, 0), (1, 1)]), 'minimal 3')])
def test_load_geofence_is_fail_closed(tmp_path, override, fragment):
    path, yaml_path = _write_geofence(tmp_path, **override)
    geofence, problem = load_geofence(path, yaml_path)
    assert geofence is None and fragment in problem


def test_load_geofence_missing_or_corrupt_or_map_unreadable(tmp_path):
    path, yaml_path = _write_geofence(tmp_path)
    assert load_geofence(str(tmp_path / 'tidak_ada.json'), yaml_path)[0] is None
    (tmp_path / 'rusak.json').write_text('{bukan json')
    assert load_geofence(str(tmp_path / 'rusak.json'), yaml_path)[0] is None
    (tmp_path / 'm.pgm').unlink()
    geofence, problem = load_geofence(path, yaml_path)
    assert geofence is None and 'peta tidak terbaca' in problem
