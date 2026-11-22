"""Kinematika differential-drive murni -- tidak ada import ROS di sini.
Dipakai oleh mrm1_mobile.odom_bridge_node untuk integrasi odometry.
"""
import math
from dataclasses import dataclass


@dataclass
class Pose2D:
    x: float = 0.0
    y: float = 0.0
    theta: float = 0.0


def wheel_speeds_to_twist(v_left: float, v_right: float, wheel_separation: float):
    """v_left/v_right dalam m/s -> (linear_x, angular_z) dalam m/s & rad/s."""
    linear_x = (v_left + v_right) / 2.0
    angular_z = (v_right - v_left) / wheel_separation
    return linear_x, angular_z


def integrate_odometry(pose: Pose2D, linear_x: float, angular_z: float, dt: float) -> Pose2D:
    """Integrasi pose 2D dari twist saat ini selama dt detik (exact arc, bukan Euler kasar)."""
    if dt <= 0.0:
        return pose

    if abs(angular_z) < 1e-9:
        dx = linear_x * dt * math.cos(pose.theta)
        dy = linear_x * dt * math.sin(pose.theta)
        dtheta = 0.0
    else:
        dtheta = angular_z * dt
        radius = linear_x / angular_z
        dx = radius * (math.sin(pose.theta + dtheta) - math.sin(pose.theta))
        dy = -radius * (math.cos(pose.theta + dtheta) - math.cos(pose.theta))

    return Pose2D(
        x=pose.x + dx,
        y=pose.y + dy,
        theta=math.atan2(math.sin(pose.theta + dtheta), math.cos(pose.theta + dtheta)),
    )
