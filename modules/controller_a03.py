"""C 控制模块：成员 A「AGV-A03 结构与机构设计说明」的控制适配层。

依据：项目B_成员A_结构与机构设计说明(1).pdf（AGV-A03 现代改型，2026-12-28）
- §1.1 / §4.1：50×40 格、0.20 m/格、10.0 m×8.0 m、R=2 格（0.40 m）安全膨胀；
  起点 (14,35)、终点 (37,6)、4 邻域 BFS 52 步 = 10.4 m。
- §3.2：折叠行驶包络 640×440×780 mm，设计行驶圆 R_geom=0.40 m；
  展开包络 997.1×418×852.5 mm，前伸增量约 357 mm，超出行驶安全带。
- §5.2 / §7.5：底盘由两轮差速改为四轮麦克纳姆全向，轮距 0.35 m、轴距 0.37 m、
  轮半径 0.06117 m；满载 33 kg、设计加速度 0.30 m/s²、侧倾阈值 5.34 m/s²。
- §3.2 / §4.4 / §7.6：展开作业前必须停稳、确认前方无人，并由 C 侧状态机约束；
  当前无机械互锁，软件门控只是演示层安全逻辑，不得当作安全功能认证。

本文件只属于 C 控制模块：不修改 parameters.json、A 的地图/膨胀、B 的执行器与
D 的 A*/视觉，也不改变 D4 冻结的 track_step 签名与四项冻结接口。
"""
import math
import sys
from dataclasses import dataclass
from pathlib import Path as _FsPath

try:
    from .contracts import Pose, Velocity
    from .pedestrian_avoidance import AvoidanceConfig, Pedestrian
except ImportError:  # PyCharm 直接右键运行时无父包，回退为绝对导入
    sys.path.insert(0, str(_FsPath(__file__).resolve().parent.parent))
    from modules.contracts import Pose, Velocity
    from modules.pedestrian_avoidance import AvoidanceConfig, Pedestrian


@dataclass(frozen=True)
class A03Structure:
    """AGV-A03 结构与机构口径（全部来自成员 A 设计说明，单位 m / kg / s）。"""
    # 场景与地图（§1.1、§4.1）
    map_width_cells: int = 50
    map_height_cells: int = 40
    resolution_m: float = 0.20
    inflation_radius_cells: int = 2
    start_cell: tuple = (14, 35)
    goal_cell: tuple = (37, 6)
    bfs_steps: int = 52
    nominal_path_m: float = 10.4
    # 折叠行驶包络（§3.2）
    folded_length_m: float = 0.640
    folded_width_m: float = 0.440
    folded_height_m: float = 0.780
    design_radius_m: float = 0.400          # 半对角线 388.3 mm 向上取整
    # 展开作业包络（§3.2、§4.4、§3.5）
    deploy_length_m: float = 0.9971
    deploy_width_m: float = 0.418
    deploy_height_m: float = 0.8525
    deploy_forward_ext_m: float = 0.357     # 相对折叠前缘 x=+0.320 m 的前伸量
    deploy_front_m: float = 0.6771          # 展开后腕/夹爪包围盒前缘
    deploy_duration_s: float = 4.0
    joint_motion_deg: tuple = (-58.0, 130.0, 163.0)  # 肩 / 肘 / 腕相对转角
    # 四轮麦克纳姆底盘（§3.1、§5.2、§7.5）
    wheel_base_m: float = 0.370             # 前后轴距 (x=-190/+180 mm)
    track_width_m: float = 0.350            # 左右轮距 (z=±175 mm)
    wheel_radius_m: float = 0.06117
    wheel_torque_rated_nm: float = 0.80
    roller_angle_deg: float = 45.0
    # 质量与行驶稳定性（§5.1、§5.2）
    mass_empty_kg: float = 30.0
    payload_kg: float = 3.0
    mass_full_kg: float = 33.0
    design_accel_mps2: float = 0.30
    side_tilt_threshold_mps2: float = 5.34
    max_service_speed_mps: float = 0.50
    slope_pct: float = 5.0
    # 控制周期（沿用全组 dt）
    dt_s: float = 0.05


A03_SPEC = A03Structure()

# 终点 (37,6) 位于北侧自提柜 (28..46, 2..3) 前方，车头朝北（-y，世界坐标角 -90°）
# 才符合「停稳后关节臂前伸投递」的机构语义；D4 冻结默认仍为 0 rad，仅 A03 入口启用该朝向。
A03_GOAL_THETA_RAD = -math.pi / 2.0


def a03_params(spec: A03Structure = A03_SPEC) -> dict:
    """生成 A03 控制参数字典（控制模块内部口径，不改动 parameters.json）。"""
    return {
        "resolution_m": spec.resolution_m,
        "inflation_radius_cells": spec.inflation_radius_cells,
        "wheel_base_m": spec.wheel_base_m,
        "max_linear_speed_mps": spec.max_service_speed_mps,
        "max_angular_speed_radps": 1.0,
        "dt_s": spec.dt_s,
        "qr_max_retries": 3,
        "qr_target_success_rate": 0.90,
        "max_accel_mps2": spec.design_accel_mps2,
        "deploy_front_m": spec.deploy_front_m,
        "deploy_forward_ext_m": spec.deploy_forward_ext_m,
    }


def mecanum_inverse(vx: float, vy: float, omega: float,
                    spec: A03Structure = A03_SPEC) -> dict:
    """四轮麦克纳姆逆运动学：车体 (vx, vy, ω) -> 四轮线速度 (m/s)。

    轮序 FL/FR/RL/RR，辊子 45°。返回值为轮的转动线速度，未做转矩分配与滑移建模。
    """
    half_l = spec.wheel_base_m / 2.0
    half_w = spec.track_width_m / 2.0
    turn = (half_l + half_w) * omega
    return {
        "FL": vx - vy - turn,
        "FR": vx + vy + turn,
        "RL": vx + vy - turn,
        "RR": vx - vy + turn,
    }


def mecanum_forward(wheels: dict, spec: A03Structure = A03_SPEC) -> tuple:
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
                            spec: A03Structure = A03_SPEC,
                            lateral_mps: float = 0.0) -> dict:
    """把冻结 Velocity(v_mps, omega_radps) 映射到 A03 四轮轮速。

    v_mps 对应车体前进分量 vx，lateral_mps 为全向横移分量（默认 0），
    omega_radps 对应车体角速度 ω_z。这样冻结接口与全向底盘平滑兼容。
    """
    return mecanum_inverse(v_mps, lateral_mps, omega_radps, spec)


def limit_acceleration(prev_v: float, target_v: float, dt_s: float,
                       max_accel: float = A03_SPEC.design_accel_mps2) -> float:
    """按 A03 满载 33 kg 的设计加速度 0.30 m/s² 限幅，避免急加减速侧倾。"""
    if dt_s <= 0 or max_accel <= 0:
        raise ValueError("dt_s 与 max_accel 必须为正")
    delta = _clamp(target_v - prev_v, -max_accel * dt_s, max_accel * dt_s)
    return prev_v + delta


def _clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


def _wrap_angle(angle_rad: float) -> float:
    return (angle_rad + math.pi) % (2.0 * math.pi) - math.pi


def deploy_zone_samples(pose: Pose, spec: A03Structure = A03_SPEC,
                        goal_theta_rad: float = 0.0) -> list:
    """展开作业包络采样点（世界坐标）。

    车体坐标系下 x∈[folded_length/2, deploy_front_m]、z∈[-deploy_width/2, +deploy_width/2]，
    按 goal_theta_rad 旋转并平移到 pose。仅覆盖水平投影，不代替三维碰撞检测。
    """
    x0 = min(spec.folded_length_m / 2.0, spec.deploy_front_m)
    x1 = spec.deploy_front_m
    half_w = spec.deploy_width_m / 2.0
    c, s = math.cos(goal_theta_rad), math.sin(goal_theta_rad)
    pts = []
    for i in range(5):
        x = x0 + (x1 - x0) * i / 4.0
        for j in range(3):
            z = -half_w + half_w * j
            wx = pose.x_m + x * c - z * s
            wy = pose.y_m + x * s + z * c
            pts.append((wx, wy))
    return pts


def check_deploy_safety(pose: Pose, velocity: Velocity,
                        pedestrian_poses, spec: A03Structure = A03_SPEC,
                        ped_radius_m: float = 0.12, goal_theta_rad: float = 0.0,
                        margin_m: float = 0.05) -> tuple:
    """A03 展开作业安全门控（§3.2、§4.4、§7.6）：停稳 + 作业区前方无人。

    返回 (safe: bool, reason: str, min_dist_m: float)。
    注意：这只是软件状态机门控，A 说明已明确无机械互锁/失电保持，不得视作安全认证。
    """
    if abs(velocity.v_mps) > 1e-6 or abs(velocity.omega_radps) > 1e-6:
        return False, "未停稳禁止展开关节臂", 0.0
    if not abs(_wrap_angle(goal_theta_rad - pose.theta_rad)) <= math.radians(3.0):
        return False, "终点航向未对准禁止展开", 0.0
    samples = deploy_zone_samples(pose, spec, goal_theta_rad)
    min_dist = float("inf")
    for p in pedestrian_poses or ():
        for wx, wy in samples:
            min_dist = min(min_dist, math.hypot(p.x_m - wx, p.y_m - wy))
    threshold = ped_radius_m + margin_m
    if min_dist < threshold:
        return False, f"作业区前方有行人（最小距离 {min_dist:.3f} m < {threshold:.3f} m）", min_dist
    return True, "停稳且作业区前方无人，允许展开", min_dist


def a03_avoidance_config(spec: A03Structure = A03_SPEC) -> AvoidanceConfig:
    """A03 行驶圆 0.40 m 的动态避障口径（0.20 m/格，服务速度 0.50 m/s）。"""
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


def a03_default_pedestrians(spec: A03Structure = A03_SPEC) -> list:
    """A03 50×40 场景的移动行人：两名横穿主通道的巡逻行人。"""
    return [
        Pedestrian("P1", ((3, 29), (46, 29)), speed_mps=0.22, radius_m=0.12,
                   phase_s=14.0, mode="pingpong", yield_brake_only=True),
        Pedestrian("P2", ((3, 17), (46, 17)), speed_mps=0.18, radius_m=0.12,
                   phase_s=1.0, mode="pingpong"),
    ]


def a03_validation_rects() -> list:
    """按 A 说明 §4.1 的语义与格数构造的 50×40 控制验证布局。

    墙 168 格 + 设施 247 格 = 原始障碍 415 格，与 A 文档一致；
    该地图只用于 C 侧控制/避障验证，待 A 的官方 map_raw.json 入库后即可替换。
    """
    return [
        ("人工服务台", 2, 2, 18, 3),
        ("自提柜", 28, 2, 46, 3),
        ("货架A1", 5, 11, 12, 13),
        ("货架A2", 20, 11, 27, 13),
        ("货架A3", 35, 11, 42, 13),
        ("货架B1", 5, 23, 12, 25),
        ("货架B2", 20, 23, 27, 25),
        ("货架B3", 35, 23, 42, 24),
        ("入库暂存区", 2, 32, 10, 34),
        ("充电桩", 40, 32, 45, 33),
    ]


def a03_validation_grid(spec: A03Structure = A03_SPEC) -> list:
    """生成 50×40 原始障碍栅格（0 自由 / 1 障碍），南侧第 39 行 x=21..28 为门洞。"""
    w, h = spec.map_width_cells, spec.map_height_cells
    grid = [[0] * w for _ in range(h)]
    for x in range(w):
        grid[0][x] = grid[h - 1][x] = 1
    for y in range(h):
        grid[y][0] = grid[y][w - 1] = 1
    for x in range(21, 29):
        grid[h - 1][x] = 0
    for _, x0, y0, x1, y1 in a03_validation_rects():
        for y in range(y0, y1 + 1):
            for x in range(x0, x1 + 1):
                grid[y][x] = 1
    return grid



if __name__ == "__main__":
    """PyCharm 直接运行：A03 结构口径、麦轮运动学与展开安全门控自检。"""
    from modules.map_model import map_inflate
    from modules.astar import astar_plan

    spec = A03_SPEC
    grid = a03_validation_grid(spec)
    inflated = map_inflate(grid, spec.inflation_radius_cells)
    start, goal = spec.start_cell, spec.goal_cell
    path = astar_plan(inflated, start, goal)
    assert path, "A03 验证地图起终点不连通"
    assert inflated[start[1]][start[0]] == 0 and inflated[goal[1]][goal[0]] == 0

    wheels = mecanum_inverse(0.30, 0.10, 0.40, spec)
    vx, vy, omega = mecanum_forward(wheels, spec)
    assert abs(vx - 0.30) < 1e-9 and abs(vy - 0.10) < 1e-9 and abs(omega - 0.40) < 1e-9
    assert abs(limit_acceleration(0.0, 1.0, spec.dt_s) - 0.015) < 1e-9

    from modules.contracts import cell_to_pose
    pose = cell_to_pose(goal, spec.resolution_m)
    safe, reason, dist = check_deploy_safety(pose, Velocity(0.0, 0.0), [], spec)
    assert safe, reason
    unsafe, reason2, _ = check_deploy_safety(pose, Velocity(0.1, 0.0), [], spec)
    assert not unsafe and "未停稳" in reason2
    nearby = [Pose(pose.x_m + 0.45, pose.y_m, 0.0)]
    blocked, reason3, _ = check_deploy_safety(pose, Velocity(0.0, 0.0), nearby, spec)
    assert not blocked and "行人" in reason3

    print(f"A03 口径：{spec.map_width_cells}×{spec.map_height_cells} @ {spec.resolution_m} m/格，"
          f"R={spec.inflation_radius_cells} 格（{spec.design_radius_m} m）")
    print(f"原始障碍={sum(map(sum, grid))} 格，膨胀后不可通行={sum(map(sum, inflated))} 格，"
          f"A* 路径={len(path)} 点")
    print(f"麦轮逆/正运动学往返：vx={vx:.3f} vy={vy:.3f} ω={omega:.3f} rad/s，"
          f"四轮={ {k: round(v, 4) for k, v in wheels.items()} }")
    print(f"加速度限幅：0.00→{limit_acceleration(0.0, 1.0, spec.dt_s):.3f} m/s "
          f"(≤{spec.design_accel_mps2} m/s² × {spec.dt_s} s)")
    print(f"展开门控：空场={safe}（{reason}）；未停稳={unsafe}（{reason2}）；"
          f"前方有行人={blocked}（{reason3}）")
    print("AGV-A03 控制适配层自检通过")
