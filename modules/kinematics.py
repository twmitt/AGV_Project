"""C 负责差速小车的离散运动学。"""
from math import cos, sin, pi
from .contracts import Pose


def integrate_pose(pose: Pose, v: float, omega: float, dt_s: float) -> Pose:
    if dt_s <= 0:
        raise ValueError("dt_s 必须为正")
    return Pose(pose.x_m + v * cos(pose.theta_rad) * dt_s,
                pose.y_m + v * sin(pose.theta_rad) * dt_s,
                (pose.theta_rad + omega * dt_s + pi) % (2 * pi) - pi)
