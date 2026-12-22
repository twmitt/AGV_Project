"""B 负责执行器速度限制。"""
from .contracts import Velocity


def limit_velocity(command: Velocity, max_v: float, max_omega: float) -> Velocity:
    if max_v <= 0 or max_omega <= 0:
        raise ValueError("速度上限必须为正")
    return Velocity(max(-max_v, min(max_v, command.v_mps)),
                    max(-max_omega, min(max_omega, command.omega_radps)))


def velocity_to_wheels(command: Velocity, wheel_base_m: float) -> tuple[float, float]:
    """B 的差速关系，返回左、右轮线速度，单位 m/s。"""
    if wheel_base_m <= 0:
        raise ValueError("轮距必须为正")
    half_turn = command.omega_radps * wheel_base_m / 2
    return command.v_mps - half_turn, command.v_mps + half_turn


def wheels_to_velocity(left_mps: float, right_mps: float, wheel_base_m: float) -> Velocity:
    if wheel_base_m <= 0:
        raise ValueError("轮距必须为正")
    return Velocity((right_mps + left_mps) / 2, (right_mps - left_mps) / wheel_base_m)
