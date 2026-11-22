import math
import random

import pytest

from mrm1_algorithms.arm_kinematics import (
    MRM1_REAL_PARAMS,
    PROPOSAL_PARAMS,
    check_reach,
    forward_kinematics,
    position_error,
    proposal_to_urdf,
    solve_ik,
    urdf_to_proposal,
    workspace_limits,
)

# Tabel 3.7 proposal: (x, y, z), p, d
TABLE_3_7 = [
    ((0.465, 0.070, 0.307), 0.470, 0.295),
    ((0.525, -0.300, 0.413), 0.605, 0.430),
    ((0.431, 0.433, 0.404), 0.611, 0.436),
    ((0.500, 0.000, 0.227), 0.500, 0.326),
    ((0.613, 0.000, 0.427), 0.613, 0.438),
    ((0.240, 0.394, 0.378), 0.461, 0.286),
    ((0.240, -0.560, 0.332), 0.609, 0.434),
    ((0.613, 0.223, 0.426), 0.652, 0.477),
]

E_POS_MAX = 0.005   # ambang desain 5 mm (Subbab 3.3.11)


def test_workspace_limits_match_table_3_5():
    lim = workspace_limits(PROPOSAL_PARAMS)
    assert math.isclose(math.degrees(lim.beta3_min), 60.0, abs_tol=1e-9)
    assert math.isclose(lim.d_min, 0.280, abs_tol=5e-4)
    assert math.isclose(lim.d_max, 0.555, abs_tol=1e-9)
    assert math.isclose(lim.p_min, 0.455, abs_tol=5e-4)
    assert math.isclose(lim.p_max, 0.730, abs_tol=1e-9)
    assert math.isclose(lim.p_ref, 0.593, abs_tol=5e-4)


@pytest.mark.parametrize('target,p_expected,d_expected', TABLE_3_7)
def test_ik_table_3_7(target, p_expected, d_expected):
    result = solve_ik(target, PROPOSAL_PARAMS)
    assert result.ok, result.reason
    assert math.isclose(result.reach.p, p_expected, abs_tol=5e-4)
    assert math.isclose(result.d, d_expected, abs_tol=5e-4)
    best = result.best
    assert abs(best.theta2 + best.theta3 + best.theta4) < 1e-12   # gripper mendatar
    fk = forward_kinematics(*best.as_tuple(), PROPOSAL_PARAMS)
    assert position_error(fk.position, target) < E_POS_MAX


def test_both_elbow_configurations_reach_same_point():
    target = (0.55, 0.10, 0.40)
    result = solve_ik(target, PROPOSAL_PARAMS)
    assert {c.config for c in result.candidates} == {'elbow-up', 'elbow-down'}
    for cand in result.candidates:
        fk = forward_kinematics(*cand.as_tuple(), PROPOSAL_PARAMS)
        assert position_error(fk.position, target) < 1e-9


def test_picks_candidate_closest_to_current():
    target = (0.55, 0.10, 0.40)
    down = next(c for c in solve_ik(target, PROPOSAL_PARAMS).candidates if c.config == 'elbow-down')
    assert solve_ik(target, PROPOSAL_PARAMS, current=down.as_tuple()).best.config == 'elbow-down'


def test_reach_check_reposition_direction():
    lim = workspace_limits(PROPOSAL_PARAMS)
    near = check_reach((0.316, 0.0, 0.3), PROPOSAL_PARAMS)          # Tabel 3.11 baris 1
    assert not near.reachable and near.delta_p < 0
    assert math.isclose(near.delta_p, 0.316 - lim.p_ref, abs_tol=1e-12)
    far = check_reach((1.0, 0.0, 0.3), PROPOSAL_PARAMS)
    assert not far.reachable and far.delta_p > 0
    mid = check_reach((0.608, 0.0, 0.3), PROPOSAL_PARAMS)
    assert mid.reachable and mid.delta_p == 0.0


def test_unreachable_returns_failure():
    assert not solve_ik((0.2, 0.0, 0.3), PROPOSAL_PARAMS).ok


def test_fk_zero_pose_is_fully_extended():
    fk = forward_kinematics(0.0, 0.0, 0.0, 0.0, 0.0, PROPOSAL_PARAMS)
    assert math.isclose(fk.position[0], 0.730, abs_tol=1e-12)
    assert math.isclose(fk.position[2], 0.25, abs_tol=1e-12)


def test_urdf_mapping_roundtrip_and_zero_pose():
    # Lengan lurus mendatar (konvensi simpangan) = shoulder -pi/2, elbow +pi di URDF
    result = solve_ik((0.40, 0.0, 0.30), MRM1_REAL_PARAMS)
    assert result.ok, result.reason
    joints = proposal_to_urdf(result.best)
    back = urdf_to_proposal(joints)
    assert all(math.isclose(a, b, abs_tol=1e-12) for a, b in zip(back, result.best.as_tuple()))
    straight = urdf_to_proposal({'lift_joint': 0.18, 'pan_joint': 0.0,
                                 'shoulder_joint': -math.pi / 2, 'elbow_joint': math.pi,
                                 'wrist_joint': 0.0})
    assert all(math.isclose(v, 0.0, abs_tol=1e-12) for v in straight)


def test_real_robot_ik_fk_random_targets_in_front():
    rng = random.Random(7)
    solved = 0
    for _ in range(300):
        p = rng.uniform(0.30, 0.66)
        yaw = rng.uniform(-0.45, 0.45)
        target = (p * math.cos(yaw), p * math.sin(yaw), rng.uniform(0.18, 0.41))
        result = solve_ik(target, MRM1_REAL_PARAMS)
        if not result.ok:
            continue
        solved += 1
        fk = forward_kinematics(*result.best.as_tuple(), MRM1_REAL_PARAMS)
        assert position_error(fk.position, target) < E_POS_MAX
    # Batas shoulder operasional -3 deg + lengan atas 17,5 cm: p < ~0.29 tak terjangkau.
    assert solved > 170


def test_real_robot_side_target_asks_platform_rotation():
    result = solve_ik((0.24, 0.39, 0.30), MRM1_REAL_PARAMS)
    assert not result.ok and 'putar platform' in result.reason


def test_real_robot_straight_arm_is_57_5cm_from_mast():
    # Ukur 2026-10-21: lengan lurus 60 cm dari sumbu tiang; lengan atas dipotong
    # 2,5 cm 2026-10-28 -> 57,5 cm.
    fk = forward_kinematics(0.0, 0.0, 0.0, 0.0, 0.0, MRM1_REAL_PARAMS)
    assert math.isclose(fk.position[0], 0.575, abs_tol=1e-12)
    assert math.isclose(fk.position[2], 0.18, abs_tol=1e-12)


def test_pan_offset_rotates_about_pan_axis():
    # Pada theta1 = 30 deg, ujung berputar mengelilingi sumbu pan (x = pan_x), bukan tiang.
    t1 = math.radians(30)
    fk = forward_kinematics(0.1, t1, 0.3, -0.6, 0.3, MRM1_REAL_PARAMS)
    reach = math.hypot(fk.position[0] - MRM1_REAL_PARAMS.pan_x, fk.position[1])
    assert math.isclose(math.atan2(fk.position[1], fk.position[0] - MRM1_REAL_PARAMS.pan_x), t1, abs_tol=1e-12)
    result = solve_ik(fk.position, MRM1_REAL_PARAMS)
    assert result.ok, result.reason
    assert math.isclose(result.reach.p, reach, abs_tol=1e-12)
    assert math.isclose(result.best.theta1, t1, abs_tol=1e-12)


def test_working_reach_limit_triggers_reposition_closer():
    # p = 0.35 m dalam batas geometri, tetapi di luar jangkauan kerja (torsi shoulder).
    target = (MRM1_REAL_PARAMS.pan_x + 0.35, 0.0, 0.30)
    assert solve_ik(target, MRM1_REAL_PARAMS).ok
    result = solve_ik(target, MRM1_REAL_PARAMS, p_max_work=0.30, p_ref=0.25)
    assert not result.ok and math.isclose(result.reach.delta_p, 0.10, abs_tol=1e-12)
    assert solve_ik((MRM1_REAL_PARAMS.pan_x + 0.30, 0.0, 0.30), MRM1_REAL_PARAMS,
                    p_max_work=0.30, p_ref=0.25).ok
