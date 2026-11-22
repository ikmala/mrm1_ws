import math

from mrm1_algorithms.differential_drive import (
    Pose2D,
    integrate_odometry,
    wheel_speeds_to_twist,
)


def test_wheel_speeds_straight_line():
    linear, angular = wheel_speeds_to_twist(1.0, 1.0, wheel_separation=0.5)
    assert linear == 1.0
    assert angular == 0.0


def test_wheel_speeds_turning():
    linear, angular = wheel_speeds_to_twist(0.0, 1.0, wheel_separation=0.5)
    assert linear == 0.5
    assert angular == 2.0


def test_integrate_straight_line():
    pose = integrate_odometry(Pose2D(0.0, 0.0, 0.0), linear_x=1.0, angular_z=0.0, dt=2.0)
    assert math.isclose(pose.x, 2.0, abs_tol=1e-9)
    assert math.isclose(pose.y, 0.0, abs_tol=1e-9)
    assert math.isclose(pose.theta, 0.0, abs_tol=1e-9)


def test_integrate_quarter_turn():
    # linear=1 m/s, angular=pi/2 rad/s selama 1s -> seperempat lingkaran radius r=v/w
    radius = 1.0 / (math.pi / 2)
    pose = integrate_odometry(Pose2D(0.0, 0.0, 0.0), linear_x=1.0, angular_z=math.pi / 2, dt=1.0)
    assert math.isclose(pose.x, radius, abs_tol=1e-6)
    assert math.isclose(pose.y, radius, abs_tol=1e-6)
    assert math.isclose(pose.theta, math.pi / 2, abs_tol=1e-6)


def test_integrate_zero_dt_is_noop():
    pose = Pose2D(1.0, 2.0, 0.3)
    assert integrate_odometry(pose, linear_x=5.0, angular_z=1.0, dt=0.0) == pose
