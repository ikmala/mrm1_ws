"""Non-hardware regression tests for lift limits and return-home sequencing."""
import rclpy
import pytest

from mrm1_arm.arm_ik_node import ArmIkNode, LIFT_STEPS_MAX, LIFT_STEPS_PER_M


@pytest.fixture
def node():
    rclpy.init()
    instance = ArmIkNode()
    instance._status = lambda _data: None
    try:
        yield instance
    finally:
        instance.destroy_node()
        rclpy.shutdown()


def test_lift_max_matches_firmware_source():
    firmware = open('src/mrm1_firmware/arm/arm.ino', encoding='utf-8').read()
    assert LIFT_STEPS_MAX == 35907
    assert '#define LIFT_STEPS_MAX    35907' in firmware


def test_target_at_step_limit_is_allowed_but_one_step_over_is_rejected(node):
    node.execute = 'sim'
    node._current_lift = lambda: node.params.h0
    node.lift_steps = 0
    node.lift_steps_time = node._now()
    node.lift_homed = True
    node._start_homing = lambda: pytest.fail('should not home')
    node._status = lambda data: setattr(node, 'test_status', data)

    accepted = {'lift_joint': node.params.h0 + LIFT_STEPS_MAX / LIFT_STEPS_PER_M,
                **{joint: 0.0 for joint in ('pan_joint', 'shoulder_joint', 'elbow_joint', 'wrist_joint')}}
    node._execute(accepted)
    assert node.lift_goal is not None

    node.lift_goal = None
    too_high = dict(accepted, lift_joint=accepted['lift_joint'] + 1.0 / LIFT_STEPS_PER_M)
    node._execute(too_high)
    assert node.lift_goal is None
    assert node.test_status['ok'] is False
    assert 'melampaui batas' in node.test_status['reason']


def test_invalid_lift_feedback_cancels_motion_and_does_not_clamp(node):
    node.lift_goal = (0.2, None, [], [])
    node._on_lift_steps(type('Msg', (), {'data': LIFT_STEPS_MAX + 1})())
    assert node.lift_feedback_invalid
    assert node.lift_goal is None
    assert node.lift_steps is None


def test_failed_target_execution_never_starts_auto_home(node):
    node.execute = 'sim'
    node._send = lambda *_args: pytest.fail('auto-home must not issue a command')
    node.return_home = None
    node._finish_servo('lengan tidak mencapai target dalam 12 s', success=False)
    assert node.return_home is None
    assert node.rest_timer is None


def test_auto_home_rejects_stale_lift_feedback(node):
    node._status = lambda data: setattr(node, 'test_status', data)
    node.return_home = 'lift'
    node.homing = {'start': node._now(), 'changed': node._now(), 'return_home': True}
    node.lift_steps = 100
    node.lift_steps_time = node._now() - 2.0
    node._lift_dir = lambda *_args, **_kwargs: None
    node._return_home_step()
    assert node.return_home is None
    assert node.homing is None
    assert node.test_status['ok'] is False
