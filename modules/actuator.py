"""B 负责执行器速度限制。"""
from .contracts import Velocity


def limit_velocity(command: Velocity, max_v: float, max_omega: float) -> Velocity:
    if max_v <= 0 or max_omega <= 0:
        raise ValueError("速度上限必须为正")
    return Velocity(max(-max_v, min(max_v, command.v_mps)),
                    max(-max_omega, min(max_omega, command.omega_radps)))
