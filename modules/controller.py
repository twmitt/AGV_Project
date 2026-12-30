"""C 负责路径跟踪控制：栅格路径 -> 差速线速度/角速度 + 终点精对准。

接口与坐标约定（见 contracts.py 与 README）：
- path 为 A* 输出的格点列表 [(x, y), ...]，来自 path.csv 的 step,x,y 列（无朝向列）。
- 格点用 cell_to_pose 换算为格中心米坐标：x_m=(x+0.5)*res, y_m=(y+0.5)*res。
- pose.theta_rad 为机器人当前朝向（弧度，+x 为零、逆时针为正），路径切线方向
  由相邻格点 atan2(y2-y1, x2-x1) 单独计算，不依赖 CSV 中的朝向列。
- 终点目标朝向由 goal_theta_rad 指定（默认 0），到达条件为位置误差 <=0.10 m
  且航向误差 <=5°（任务书 2.3 节）；内部采用 0.05 m / 3° 留余量保证对接精度。
- 空路径视为规划异常（抛出 ValueError），不返回 arrived=True，避免误判为到达。
- D4 接口冻结签名：track_step(pose, path, waypoint_index, resolution_m, dt_s,
  max_v, max_omega, goal_theta_rad=0.0) -> TrackResult(velocity, waypoint_index, arrived)。
  与 A 的膨胀地图/格坐标转换、B 的冻结差速参数、D 的 path.csv(step,x,y) 严格对齐。

控制策略（航向/距离双环，Pure Pursuit 思想）：
- 逐格跟踪当前路点，距离进入捕获半径后推进 waypoint_index；
- 线速度随到路点距离比例衰减，并按 cos(航向误差) 减速，转向时近似原地转向，
  保证沿格中心行驶、拐角不切角（零碰撞）；
- 到位后若航向未对准 goal_theta_rad，原地旋转精对准，双容差同时满足才置 arrived。
"""
import math
import sys
from pathlib import Path as _FsPath  # 用别名，避免与 contracts.Path 类型别名重名

try:
    from .contracts import Pose, Path, TrackResult, Velocity, cell_to_pose
    from .kinematics import integrate_pose  # 供 simulation.py 从 controller 导入
except ImportError:  # 在 PyCharm 中直接右键运行本文件时无父包，回退为绝对导入
    sys.path.insert(0, str(_FsPath(__file__).resolve().parent.parent))
    from modules.contracts import Pose, Path, TrackResult, Velocity, cell_to_pose
    from modules.kinematics import integrate_pose

# 控制增益与到位容差（单位见注释；取值依据见控制方案说明）
_K_V = 2.0                # 距离 -> 线速度比例增益 (1/s)
_K_OMEGA = 4.0            # 航向误差 -> 角速度比例增益 (1/s)
_K_ALIGN = 4.0            # 终点航向精对准增益 (1/s)
_TURN_DEADZONE_RAD = math.radians(20.0)  # 航向误差超过该角先原地转向，防拐角切障碍
_POS_TOL_M = 0.05         # 终点位置到位容差 (m)，严于任务书 0.10 m 留余量
_HEADING_TOL_RAD = math.radians(3.0)  # 终点航向到位容差 (rad)，严于任务书 5° 留余量


def _wrap_angle(angle_rad: float) -> float:
    """把角度归一化到 (-pi, pi]。"""
    return (angle_rad + math.pi) % (2.0 * math.pi) - math.pi


def _clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


def track_step(pose: Pose, path: Path, waypoint_index: int,
               resolution_m: float, dt_s: float, max_v: float,
               max_omega: float, goal_theta_rad: float = 0.0) -> TrackResult:
    """计算本周期速度及路点索引，终点同时满足位置与航向容差。"""
    if resolution_m <= 0 or dt_s <= 0 or max_v <= 0 or max_omega <= 0:
        raise ValueError("分辨率、时间步长及速度上限必须为正")

    if not path:
        raise ValueError("路径不能为空，请先完成路径规划")

    n = len(path)
    idx = _clamp(int(waypoint_index), 0, n - 1)
    capture_m = 0.5 * resolution_m  # 半格捕获半径，使机器人贴近格中心
    last = n - 1

    # 逐格推进：进入捕获半径即切换到下一路点，避免跳过拐点
    target = cell_to_pose(path[idx], resolution_m)
    dx, dy = target.x_m - pose.x_m, target.y_m - pose.y_m
    dist = math.hypot(dx, dy)
    while idx < last and dist <= capture_m:
        idx += 1
        target = cell_to_pose(path[idx], resolution_m)
        dx, dy = target.x_m - pose.x_m, target.y_m - pose.y_m
        dist = math.hypot(dx, dy)

    # 终点段：先到位置，再原地转向精对准 goal_theta_rad，双容差达标才到达
    if idx == last:
        heading_err = _wrap_angle(goal_theta_rad - pose.theta_rad)
        if dist <= _POS_TOL_M and abs(heading_err) <= _HEADING_TOL_RAD:
            return TrackResult(Velocity(0.0, 0.0), idx, True)
        if dist <= _POS_TOL_M:
            omega = _clamp(_K_ALIGN * heading_err, -max_omega, max_omega)
            return TrackResult(Velocity(0.0, omega), idx, False)
        desired_theta = math.atan2(dy, dx)
        alpha = _wrap_angle(desired_theta - pose.theta_rad)
        v = _speed(dist, alpha, max_v)
        omega = _clamp(_K_OMEGA * alpha, -max_omega, max_omega)
        return TrackResult(Velocity(v, omega), idx, False)

    # 常规段：指向当前路点，速度随距离与航向误差衰减，转向时减速防切角
    desired_theta = math.atan2(dy, dx)
    alpha = _wrap_angle(desired_theta - pose.theta_rad)
    v = _speed(dist, alpha, max_v)
    omega = _clamp(_K_OMEGA * alpha, -max_omega, max_omega)
    return TrackResult(Velocity(v, omega), idx, False)


def _speed(dist: float, alpha: float, max_v: float) -> float:
    """线速度：大角度误差先原地转向，其余随距离和 cos(alpha) 衰减。"""
    if abs(alpha) > _TURN_DEADZONE_RAD:
        return 0.0
    return _clamp(_K_V * dist, 0.0, max_v) * max(0.0, math.cos(alpha))


if __name__ == "__main__":
    """在 PyCharm 中直接运行本文件：A03-R2 官方地图 + 冻结 track_step 跟踪自检。"""
    from modules.astar import astar_plan
    from modules.actuator import limit_velocity
    from modules.controller_a03_r2 import A03R2_SPEC, r2_params
    from modules.d_a03_planning import GOAL, START, load_world_map
    from modules.map_model import map_inflate

    spec = A03R2_SPEC
    params = r2_params(spec)
    res, dt = params["resolution_m"], params["dt_s"]
    max_v = params["max_linear_speed_mps"]
    max_omega = params["max_angular_speed_radps"]
    grid, _ = load_world_map()
    inflated = map_inflate(grid, spec.inflation_radius_cells)
    path = astar_plan(inflated, START, GOAL)
    pose = cell_to_pose(START, res)
    idx, elapsed, collisions = 0, 0.0, 0
    while elapsed < 180.0:
        r = track_step(pose, path, idx, res, dt, max_v, max_omega, spec.goal_theta_rad)
        idx = r.waypoint_index
        cmd = limit_velocity(r.velocity, max_v, max_omega)
        if r.arrived:
            cmd = Velocity()
        pose = integrate_pose(pose, cmd.v_mps, cmd.omega_radps, dt)
        x, y = int(pose.x_m // res), int(pose.y_m // res)
        if (x < 0 or y < 0 or y >= len(inflated) or x >= len(inflated[0])
                or inflated[y][x] != 0):
            collisions += 1
        elapsed += dt
        if r.arrived:
            break
    goal_pose = cell_to_pose(GOAL, res)
    pos_err = math.hypot(pose.x_m - goal_pose.x_m, pose.y_m - goal_pose.y_m)
    heading_err = math.degrees(abs(_wrap_angle(pose.theta_rad - spec.goal_theta_rad)))
    ok = r.arrived and collisions == 0 and pos_err <= 0.10 and heading_err <= 5.0
    print(f"AGV-A03-R2 跟踪自检：到达={r.arrived} 耗时={elapsed:.2f}s 碰撞={collisions} "
          f"位置误差={pos_err:.4f}m 航向误差={heading_err:.2f}° "
          f"对接精度={'PASS' if ok else 'FAIL'}")
    assert ok, "对接精度未达任务书要求（位置≤0.10m、航向≤5°、零碰撞）"
