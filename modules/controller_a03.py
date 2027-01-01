"""C 控制模块：共用底盘运动学与作业安全门控兼容层。

AGV-A04 沿用 A03 的四轮麦克纳姆底盘尺寸（轴距 0.370 m、轮距 0.350 m、
轮半径 0.06117 m）与 50×40 / 0.20 m/格 / R=2 膨胀口径，故本文件仅保留
A04 与 A/B/D 冻结依赖所需的通用能力：
- mecanum_inverse / mecanum_forward / track_result_to_mecanum：全向底盘轮速映射；
- limit_acceleration：设计加速度斜坡限幅；
- deploy_zone_samples / check_deploy_safety：停稳 + 前方无人作业区门控；
- a03_avoidance_config：动态避障配置。

原 A03 关节臂折叠/展开包络、层位角与旧验证地图代码已随切换 AGV-A04 删除；
A04 专属规格、六相位作业流与门控见 modules/controller_a04.py。
本文件不改四项冻结接口，也不修改 A/B/D 文件或公共参数。
"""
import math
import sys
from dataclasses import dataclass
from pathlib import Path as _FsPath

try:
    from .contracts import Pose, Velocity
    from .pedestrian_avoidance import AvoidanceConfig
except ImportError:  # PyCharm 直接右键运行本文件时无父包，回退为绝对导入
    sys.path.insert(0, str(_FsPath(__file__).resolve().parent.parent))
    from modules.contracts import Pose, Velocity
    from modules.pedestrian_avoidance import AvoidanceConfig


@dataclass(frozen=True)
class ChassisStructure:
    """A04 继承的共用底盘参数（来自 A_Cainiao_AGV/parameters_tote.json）。"""
    map_width_cells: int = 50
    map_height_cells: int = 40
    resolution_m: float = 0.20
    inflation_radius_cells: int = 2
    design_radius_m: float = 0.40          # A04 半对角线 395.70 mm 向上取整（672×418）
    stowed_length_m: float = 0.672         # A04 收拢总长 672 mm（含车前下视相机外廓，A04Structure 同源）
    extend_front_m: float = 0.520          # 仅历史兼容字段：作业前区采样上界（A04 专用门控见 controller_a04）
    wheel_base_m: float = 0.370
    track_width_m: float = 0.350
    wheel_radius_m: float = 0.06117
    design_accel_mps2: float = 0.30
    max_service_speed_mps: float = 0.50
    dt_s: float = 0.05


# 保留 A03_SPEC 名称供 A/B/D 既有工具链兼容，数值已切至 A04 继承底盘口径
A03_SPEC = ChassisStructure()


def mecanum_inverse(vx: float, vy: float, omega: float,
                    spec: ChassisStructure = A03_SPEC) -> dict:
    """四轮麦克纳姆逆运动学：车体 (vx, vy, ω) -> 四轮线速度 (m/s)。"""
    half_l = spec.wheel_base_m / 2.0
    half_w = spec.track_width_m / 2.0
    turn = (half_l + half_w) * omega
    return {
        "FL": vx - vy - turn,
        "FR": vx + vy + turn,
        "RL": vx + vy - turn,
        "RR": vx - vy + turn,
    }


def mecanum_forward(wheels: dict, spec: ChassisStructure = A03_SPEC) -> tuple:
    """四轮麦克纳姆正运动学，与 mecanum_inverse 严格互逆。"""
    fl, fr = wheels["FL"], wheels["FR"]
    rl, rr = wheels["RL"], wheels["RR"]
    half_l = spec.wheel_base_m / 2.0
    half_w = spec.track_width_m / 2.0
    vx = (fl + fr + rl + rr) / 4.0
    vy = (-fl + fr + rl - rr) / 4.0
    omega = (-fl + fr - rl + rr) / (4.0 * (half_l + half_w))
    return vx, vy, omega


def track_result_to_mecanum(v_mps: float, omega_radps: float,
                            spec: ChassisStructure = A03_SPEC,
                            lateral_mps: float = 0.0) -> dict:
    """把冻结 Velocity(v_mps, omega_radps) 映射到四轮轮速，支持全向横移分量。"""
    return mecanum_inverse(v_mps, lateral_mps, omega_radps, spec)


def limit_acceleration(prev_v: float, target_v: float, dt_s: float,
                       max_accel: float = A03_SPEC.design_accel_mps2) -> float:
    """按设计加速度 0.30 m/s² 斜坡限幅，避免急加减速侧倾。"""
    if dt_s <= 0 or max_accel <= 0:
        raise ValueError("dt_s 与 max_accel 必须为正")
    delta = max(-max_accel * dt_s, min(max_accel * dt_s, target_v - prev_v))
    return prev_v + delta


def _wrap_angle(angle_rad: float) -> float:
    return (angle_rad + math.pi) % (2.0 * math.pi) - math.pi


def deploy_zone_samples(pose: Pose, spec: ChassisStructure = A03_SPEC,
                        goal_theta_rad: float = 0.0) -> list:
    """作业/伸叉前方包络采样点（世界坐标，仅水平投影）。"""
    x0 = min(spec.stowed_length_m / 2.0, spec.extend_front_m)
    half_w = spec.design_radius_m
    c, s = math.cos(goal_theta_rad), math.sin(goal_theta_rad)
    pts = []
    for i in range(5):
        x = x0 + (spec.extend_front_m - x0) * i / 4.0
        for j in range(3):
            z = -half_w + half_w * j
            pts.append((pose.x_m + x * c - z * s, pose.y_m + x * s + z * c))
    return pts


def check_deploy_safety(pose: Pose, velocity: Velocity,
                        pedestrian_poses, spec: ChassisStructure = A03_SPEC,
                        ped_radius_m: float = 0.12, goal_theta_rad: float = 0.0,
                        margin_m: float = 0.05) -> tuple:
    """作业安全门控：停稳 + 航向对准 + 前方无人，返回 (safe, reason, min_dist_m)。

    注意：仅为软件状态机门控，无机械互锁/失电保持，不得视作安全认证。
    """
    if abs(velocity.v_mps) > 1e-6 or abs(velocity.omega_radps) > 1e-6:
        return False, "未停稳禁止作业伸出", 0.0
    if not abs(_wrap_angle(goal_theta_rad - pose.theta_rad)) <= math.radians(3.0):
        return False, "终点航向未对准禁止作业伸出", 0.0
    samples = deploy_zone_samples(pose, spec, goal_theta_rad)
    min_dist = float("inf")
    for p in pedestrian_poses or ():
        for wx, wy in samples:
            min_dist = min(min_dist, math.hypot(p.x_m - wx, p.y_m - wy))
    threshold = ped_radius_m + margin_m
    if min_dist < threshold:
        return False, f"作业区前方有行人（最小距离 {min_dist:.3f} m < {threshold:.3f} m）", min_dist
    return True, "停稳且作业区前方无人，允许作业伸出", min_dist


def a03_avoidance_config(spec: ChassisStructure = A03_SPEC) -> AvoidanceConfig:
    """A04 行驶圆 0.40 m 的动态避障口径（0.20 m/格，服务速度 0.50 m/s）。"""
    return AvoidanceConfig(
        robot_radius_m=spec.design_radius_m,
        safety_margin_m=0.08,
        lookahead_s=0.60,
        wait_trigger_m=0.62,
        replan_trigger_s=0.15,
        replan_cooldown_s=0.30,
        predict_s=0.50,
        max_wait_s=15.0,
        ped_yield_margin_m=0.01,
    )


if __name__ == "__main__":
    """PyCharm 直接运行：底盘运动学与作业安全门控自检。"""
    wheels = mecanum_inverse(0.30, 0.10, 0.40)
    vx, vy, omega = mecanum_forward(wheels)
    assert abs(vx - 0.30) < 1e-9 and abs(vy - 0.10) < 1e-9 and abs(omega - 0.40) < 1e-9
    assert abs(limit_acceleration(0.0, 1.0, A03_SPEC.dt_s) - 0.015) < 1e-9
    pose = Pose(7.5, 1.1, 0.0)
    safe, reason, _ = check_deploy_safety(pose, Velocity(0.0, 0.0), [])
    assert safe, reason
    assert not check_deploy_safety(pose, Velocity(0.1, 0.0), [])[0]
    print(f"共用底盘：R={A03_SPEC.design_radius_m} m（A04 半对角线 395.70 mm），"
          f"麦轮正逆解与作业门控自检通过")
