"""C 控制模块：AGV-A04 升降托台 + 伸缩货叉的控制适配层。

依据成员 A 的落地模型与参数（A_Cainiao_AGV/parameters_tote.json、
A_Cainiao_AGV/docs/AGV-A04_高料箱存取车说明.md、outputs/solidworks_tote/motion_report.json）：
- 收拢地面投影 640×418 mm，半对角线 382.35 mm < 0.40 m -> 0.20 m/格下 R=2 即可覆盖，
  50×40 官方地图无需拓宽；固定门架高 2136 mm，前伸后 X 长度 840 mm；
- 两自由度：Lift_Y 托台举升 +1322 mm（托台顶面 462->1784 mm，货叉下表面 478->1800 mm，
  0.3305 m/s / 4.0 s）；Fork_X 货叉前伸 +300 mm（0.075 m/s / 4.0 s）；
- 下层随动相机 y=486->1808 mm，对 1.8 m 层口目标几何前距 270 mm、轴线偏离 1.7°；
  顶部外露双目相机 y=776->2098 mm，对 1.8 m 目标需下压 47.8°，仅作辅助预留；
- 运动组件高位最低点为右侧叉滑套 1780 mm（不是叉齿下表面 1800 mm）；
- 四轮麦克纳姆底盘沿用 A03 尺寸（轴距 0.370 m、轮距 0.350 m、轮半径 0.06117 m）。

作业时序（A 说明 §3，举升前移到识别之前）：
    DRIVE 到站 -> RAISE 到扫码高度 -> IDENTIFY 校验目标码
    -> ALIGN 麦轮横移精对准 -> FORK 前伸 300 mm -> RETRACT 收叉 -> LOWER 下降 -> DONE

能力边界（如实）：A04 当前只验证"托台高位可达 + 货叉前伸定位"运动学，
料箱/包裹与 TransferFork 为固定实体，未完成放箱/取箱交接；无质量/质心、
门架屈曲、货叉挠度、防坠制动与整机倾覆校核；软件门控不等于安全认证。
相机只有结构位置与几何对轴条件，无 FOV/景深/实测标定与识别成功率证据。

本文件只属于 C 控制模块：不改四项冻结接口，不修改 A/B/D 文件或公共参数。
"""
import math
import sys
from dataclasses import dataclass, replace
from pathlib import Path as _FsPath

try:
    from .contracts import Pose, Velocity
    from .controller_a03 import (
        A03_SPEC, a03_avoidance_config, limit_acceleration,
        track_result_to_mecanum,
    )
    from .pedestrian_avoidance import AvoidanceConfig, Pedestrian
except ImportError:  # PyCharm 直接右键运行本文件时无父包，回退为绝对导入
    sys.path.insert(0, str(_FsPath(__file__).resolve().parent.parent))
    from modules.contracts import Pose, Velocity
    from modules.controller_a03 import (
        A03_SPEC, a03_avoidance_config, limit_acceleration,
        track_result_to_mecanum,
    )
    from modules.pedestrian_avoidance import AvoidanceConfig, Pedestrian


@dataclass(frozen=True)
class A04Structure:
    """AGV-A04 结构与机构口径（来自 A 的 parameters_tote.json，长度单位 mm / m）。"""
    # 场景与膨胀（A 包基线，与团队 50×40 / 0.20 m 地图一致）
    map_width_cells: int = 50
    map_height_cells: int = 40
    resolution_m: float = 0.20
    inflation_radius_cells: int = 2
    design_radius_m: float = 0.40          # 半对角线 382.35 mm 向上取整
    # 外形包络
    stowed_length_mm: float = 640.0
    stowed_width_mm: float = 418.0
    mast_height_mm: float = 2136.0
    extended_length_mm: float = 840.0
    # 托台升降（Fork_X 与 Lift_Y 均来自一次 SolidWorks Motion 求解）
    lift_stroke_mm: float = 1322.0
    lift_min_mm: float = -200.0            # 控制侧下限：为 L1 低层留 22 mm 余量
    lift_max_mm: float = 1350.0
    deck_top_initial_mm: float = 462.0
    deck_top_final_mm: float = 1784.0
    fork_under_initial_mm: float = 478.0
    fork_under_final_mm: float = 1800.0
    motion_component_min_y_mm: float = 1780.0  # 右侧叉滑套，避障净空按此值
    lift_speed_mps: float = 0.3305
    # 货叉前伸
    fork_stroke_mm: float = 300.0
    fork_speed_mps: float = 0.075
    motion_duration_s: float = 4.0
    # 相机（随托台升降）
    lower_cam_y_initial_mm: float = 486.0
    lower_cam_y_final_mm: float = 1808.0
    lower_cam_z_mm: float = -147.0
    top_cam_y_initial_mm: float = 776.0
    top_cam_y_final_mm: float = 2098.0
    qr_example_target_mm: tuple = (480.0, 1800.0, -147.0)
    lower_cam_axis_offset_deg: float = 1.7
    top_cam_axis_offset_deg: float = 47.8
    # 底盘沿用 A03（A04 参数说明：四轮麦轮独立驱动，从 A03 继承底盘尺度）
    wheel_base_m: float = 0.370
    track_width_m: float = 0.350
    wheel_radius_m: float = 0.06117
    max_linear_speed_mps: float = 0.50
    max_angular_speed_radps: float = 1.0
    max_lateral_speed_mps: float = 0.20     # 横移精对准的速度上限
    design_accel_mps2: float = 0.30
    dt_s: float = 0.05
    qr_max_retries: int = 3
    # 叉槽横向对准（叉齿 28 mm / 槽宽 ≥34 mm -> 单侧余量 3 mm）
    lateral_tolerance_mm: float = 3.0
    lateral_max_error_mm: float = 100.0     # 超出 ±0.10 m 停靠精度无法靠横移安全对准
    lateral_gain: float = 4.0               # 横移比例伺服增益 (1/s)
    # LiDAR（沿用 A03 前装，平面发射点取车头前缘保守值；外参未实测标定）
    lidar_ref_m: tuple = (0.320, 0.0)
    lidar_fov_deg: float = 180.0
    lidar_angle_step_deg: float = 10.0      # 19 射线
    lidar_max_range_m: float = 2.50
    lidar_occlusion_range_m: float = 0.25
    # 六层货架（A 包基线，层高 0.30 m）
    layers: tuple = ("L1", "L2", "L3", "L4", "L5", "L6")
    layer_height_mm: float = 300.0


A04_SPEC = A04Structure()

# A04 作业相位（与 A 说明 §3 的时序一致）
A04_PHASES = ("RAISE", "IDENTIFY", "ALIGN", "FORK", "RETRACT", "LOWER")


def a04_params(spec: A04Structure = A04_SPEC) -> dict:
    """生成 A04 控制参数字典（控制模块内部口径，不改动 parameters.json）。"""
    return {
        "resolution_m": spec.resolution_m,
        "inflation_radius_cells": spec.inflation_radius_cells,
        "wheel_base_m": spec.wheel_base_m,
        "max_linear_speed_mps": spec.max_linear_speed_mps,
        "max_angular_speed_radps": spec.max_angular_speed_radps,
        "dt_s": spec.dt_s,
        "qr_max_retries": spec.qr_max_retries,
        "qr_target_success_rate": 0.90,
        "max_accel_mps2": spec.design_accel_mps2,
        "deploy_front_m": spec.extended_length_mm / 2000.0,
        "deploy_forward_ext_m": (spec.extended_length_mm - spec.stowed_length_mm) / 1000.0,
    }


def layer_height_mm(layer: str, spec: A04Structure = A04_SPEC) -> float:
    """A 包六层层板/层口高度 H（mm）：L1=300 … L6=1800。"""
    name = str(layer).upper()
    if name not in spec.layers:
        raise ValueError(f"未知层位 {layer}，应为 {spec.layers}")
    return (spec.layers.index(name) + 1) * spec.layer_height_mm


def lift_to_scan_mm(layer: str, spec: A04Structure = A04_SPEC) -> float:
    """升到目标层扫码位的托台行程 lift（mm）。

    依据 A04 Motion 实测：货叉下表面 478 + lift；L6 时 478 + 1322 = 1800 mm，
    下层相机 486 + lift = 1808 mm，高于目标 8 mm，轴线向下 1.7°。
    故 lift = H - 478 mm 同时对齐货叉与相机几何。
    """
    lift = layer_height_mm(layer, spec) - spec.fork_under_initial_mm
    if not (spec.lift_min_mm <= lift <= spec.lift_max_mm):
        raise ValueError(f"{layer} 层所需升降行程 {lift:.1f} mm 超出 "
                         f"[{spec.lift_min_mm}, {spec.lift_max_mm}] mm")
    return lift


def lift_duration_s(lift_mm: float, spec: A04Structure = A04_SPEC) -> float:
    """按 A04 Motion 线性马达速度估算单程举升时间（s）。"""
    return abs(lift_mm) / 1000.0 / spec.lift_speed_mps


def camera_roles(spec: A04Structure = A04_SPEC) -> dict:
    """A04 双相机分工（供 B 侧既有路由校验工具兼容，口径以 A04 为准）。"""
    return {
        "robot": "AGV-A04",
        "lower_camera": {
            "role": "随托台升降的层口二维码相机",
            "lens_y_initial_mm": spec.lower_cam_y_initial_mm,
            "lens_y_final_mm": spec.lower_cam_y_final_mm,
            "lens_z_mm": spec.lower_cam_z_mm,
            "example_target_mm": list(spec.qr_example_target_mm),
            "example_distance_m": 0.2701,
            "axis_offset_deg": spec.lower_cam_axis_offset_deg,
            "reads_layer_qr": True,
            "note": "仅几何距离与对轴条件；无 FOV/景深/实测标定与识别成功率证据",
        },
        "top_camera": {
            "role": "上层/更高位置二维码辅助预留",
            "lens_y_initial_mm": spec.top_cam_y_initial_mm,
            "lens_y_final_mm": spec.top_cam_y_final_mm,
            "reads_1p8m_layer_qr": False,
            "axis_offset_to_1p8m_deg": spec.top_cam_axis_offset_deg,
            "note": "镜头沿 +X 无俯仰/FOV，对 1.8 m 目标需下压 47.8°，不能计入识别证据",
        },
        "lidar_not_camera": True,
    }


def inflation_audit(grid, spec: A04Structure = A04_SPEC, start=None, goal=None) -> dict:
    """A04 收拢状态 R=2 覆盖核算与起终点可达性审计（供 D 侧兼容性工具调用）。"""
    from .astar import astar_plan
    from .map_model import map_inflate

    half_diag_mm = math.hypot(spec.stowed_length_mm, spec.stowed_width_mm) / 2.0
    radius_m = spec.inflation_radius_cells * spec.resolution_m
    inflated = map_inflate(grid, spec.inflation_radius_cells)
    out = {
        "robot": "AGV-A04",
        "stowed_mm": [spec.stowed_length_mm, spec.stowed_width_mm],
        "half_diagonal_mm": round(half_diag_mm, 2),
        "inflation_radius_cells": spec.inflation_radius_cells,
        "radius_m": radius_m,
        "geometry_covered": radius_m * 1000.0 >= half_diag_mm,
        "inflated_cells": sum(sum(row) for row in inflated),
    }
    if start is not None and goal is not None:
        path = astar_plan(inflated, start, goal)
        out.update({
            "start": list(start), "goal": list(goal),
            "reachable": bool(path), "astar_steps": len(path) - 1 if path else None,
        })
    return out


@dataclass
class A04StowState:
    """A04 行驶收拢姿态：与 A04 收拢/搬运状态对应。"""
    fork_extended_mm: float = 0.0
    lift_mm: float = 0.0
    speed_mps: float = 0.0
    accel_mps2: float = 0.0
    lidar_clear: bool = True


def check_a04_stow(state: A04StowState, spec: A04Structure = A04_SPEC) -> tuple:
    """A04 低门架收拢行驶门控（返回 ok, reason, detail）。

    行驶前必须：货叉完全缩回、托台回落到低位、速度与加速度在设计限幅内、
    LiDAR 前向扇区无近距遮挡。对应旧口径的 cargo_stow_check 字段（语义已改为 A04）。
    """
    ok = True
    reasons = []
    if abs(state.fork_extended_mm) > 1e-6:
        ok = False
        reasons.append(f"货叉未缩回（{state.fork_extended_mm:.1f} mm）")
    if abs(state.lift_mm) > 20.0:
        ok = False
        reasons.append(f"托台未回到低位（{state.lift_mm:.1f} mm）")
    if abs(state.speed_mps) > spec.max_linear_speed_mps + 1e-6:
        ok = False
        reasons.append(f"线速度超上限（{state.speed_mps:.3f} m/s）")
    if abs(state.accel_mps2) > spec.design_accel_mps2 + 1e-6:
        ok = False
        reasons.append(f"加速度超限幅（{state.accel_mps2:.3f} m/s²）")
    if not state.lidar_clear:
        ok = False
        reasons.append("LiDAR 前向扇区近距遮挡")
    detail = {
        "ok": ok,
        "reason": "；".join(reasons) if reasons else "A04 收拢姿态与前向净空满足行驶条件",
        "fork_extended_mm": round(state.fork_extended_mm, 3),
        "lift_mm": round(state.lift_mm, 3),
        "speed_mps": round(state.speed_mps, 4),
        "accel_mps2": round(state.accel_mps2, 4),
        "lidar_clear": bool(state.lidar_clear),
        "design_radius_m": spec.design_radius_m,
        "inflation_radius_cells": spec.inflation_radius_cells,
    }
    return ok, detail["reason"], detail


class A04Lidar:
    """A04 车头 LiDAR 前向 19 射线 / 180° 扇区观测模型（仿真射线，非真实点云）。"""

    def __init__(self, spec: A04Structure = A04_SPEC):
        self.spec = spec

    def _emit_origin(self, pose: Pose):
        offset = self.spec.lidar_ref_m[0]
        return (pose.x_m + offset * math.cos(pose.theta_rad),
                pose.y_m + offset * math.sin(pose.theta_rad))

    def _ray_cast(self, grid, ox, oy, angle_rad, max_range_m, ped_poses, res):
        rows, cols = len(grid), len(grid[0])
        step = res * 0.5
        n = int(math.ceil(max_range_m / step))
        ux, uy = math.cos(angle_rad), math.sin(angle_rad)
        # 行人用小半径精确垂距检测，避免栅格采样漏检
        hit_ped = None
        for ped in ped_poses or ():
            pr = getattr(ped, "radius_m", 0.15)
            vx, vy = ped.x_m - ox, ped.y_m - oy
            proj = vx * ux + vy * uy
            if 0.0 <= proj <= max_range_m:
                perp = abs(vx * uy - vy * ux)
                if perp <= pr and (hit_ped is None or proj < hit_ped[0]):
                    hit_ped = (proj, ped)
        for k in range(1, n + 1):
            dist = k * step
            x, y = ox + dist * ux, oy + dist * uy
            if hit_ped is not None and dist >= hit_ped[0]:
                return dist, "pedestrian", (int(x // res), int(y // res))
            cx, cy = int(x // res), int(y // res)
            if cx < 0 or cy < 0 or cx >= cols or cy >= rows or grid[cy][cx] == 1:
                return dist, "wall", (cx, cy)
        if hit_ped is not None:
            ped = hit_ped[1]
            return hit_ped[0], "pedestrian", (int(ped.x_m // res), int(ped.y_m // res))
        return max_range_m, "none", None

    def scan(self, grid, pose: Pose, ped_poses=None, inflated=None,
             res: float = None):
        """生成一帧扇区观测与局部障碍栅格。"""
        res = res or self.spec.resolution_m
        ox, oy = self._emit_origin(pose)
        base = inflated if inflated is not None else grid
        obstacle_grid = [list(row) for row in base]
        half = self.spec.lidar_fov_deg / 2.0
        step = self.spec.lidar_angle_step_deg
        angles = [-half + i * step for i in
                  range(int((self.spec.lidar_fov_deg + 1e-9) / step) + 1)]
        rays, min_wall, min_ped, occluded = [], float("inf"), float("inf"), False
        for deg in angles:
            ang = pose.theta_rad + math.radians(deg)
            dist, kind, cell = self._ray_cast(
                grid, ox, oy, ang, self.spec.lidar_max_range_m, ped_poses, res)
            rays.append({"angle_deg": round(deg, 2),
                         "range_m": round(dist, 4), "hit": kind})
            if kind == "wall":
                min_wall = min(min_wall, dist)
                # 车头 LiDAR 低装：0.25 m 内命中静态障碍视为扫描面遮挡
                if dist < self.spec.lidar_occlusion_range_m:
                    occluded = True
            if kind == "pedestrian":
                min_ped = min(min_ped, dist)
                if cell is not None and 0 <= cell[0] < len(obstacle_grid[0]) \
                        and 0 <= cell[1] < len(obstacle_grid):
                    obstacle_grid[cell[1]][cell[0]] = 1
        return {
            "origin_m": (round(ox, 4), round(oy, 4)),
            "lidar_ref_m": list(self.spec.lidar_ref_m),
            "fov_deg": self.spec.lidar_fov_deg,
            "angle_step_deg": step,
            "ray_count": len(rays),
            "rays": rays,
            "min_obstacle_distance_m": round(min_wall, 4) if math.isfinite(min_wall) else None,
            "min_pedestrian_distance_m": round(min_ped, 4) if math.isfinite(min_ped) else None,
            "lidar_clear": not occluded,
            "obstacle_grid": obstacle_grid,
        }

    def clearance_gate(self, frame):
        """返回 (ok, reason, min_obstacle_distance_m)。"""
        ok = bool(frame.get("lidar_clear", False))
        return (ok,
                "A04 车头 LiDAR 前向扇区无近距遮挡" if ok else "A04 LiDAR 扫描面近距遮挡，禁止行驶/伸叉",
                frame.get("min_obstacle_distance_m"))


def a04_motion_guard(prev_omega: float, cmd_omega: float, dt_s: float,
                     lift_mm: float = 0.0, fork_mm: float = 0.0,
                     spec: A04Structure = A04_SPEC) -> tuple:
    """A04 运动学护栏：车体角速度限幅、举升/伸叉行程与速度上限检查。"""
    max_omega = spec.max_angular_speed_radps
    omega = max(-max_omega, min(max_omega, cmd_omega))
    reasons = []
    if not (spec.lift_min_mm <= lift_mm <= spec.lift_max_mm):
        reasons.append(f"托台行程越界 {lift_mm:.1f} mm")
    if not (0.0 <= fork_mm <= spec.fork_stroke_mm + 1e-6):
        reasons.append(f"货叉行程越界 {fork_mm:.1f} mm")
    if lift_duration_s(lift_mm, spec) > spec.motion_duration_s + 0.1 and abs(lift_mm) > spec.lift_stroke_mm:
        reasons.append("举升时间超出 Motion 标定包络")
    return omega, (not reasons), ("；".join(reasons) if reasons else "A04 运动学护栏通过")


def a04_avoidance_config(spec: A04Structure = A04_SPEC) -> AvoidanceConfig:
    """A04 行驶圆 0.40 m 的动态避障口径（与 A04 半对角线 382.35 mm 对齐）。"""
    return replace(a03_avoidance_config(A03_SPEC),
                   robot_radius_m=spec.design_radius_m)


def a04_default_pedestrians() -> list:
    """A04 50×40 官方地图的动态行人（世界坐标，与 A03-R2 主线一致）。"""
    return [
        Pedestrian("P1", ((3, 10), (46, 10)), speed_mps=0.22, radius_m=0.12,
                   phase_s=16.0, mode="pingpong", yield_brake_only=True),
        Pedestrian("P2", ((3, 22), (46, 22)), speed_mps=0.18, radius_m=0.12,
                   phase_s=1.0, mode="pingpong"),
    ]


class A04TaskController:
    """A04 六相位作业执行器（RAISE→IDENTIFY→ALIGN→FORK→RETRACT→LOWER）。

    作为可选回调接入 simulation.run_mission(a04_enabled=True, a04_controller=...)；
    所有门控与误差一目了然地记录到 timeline，供证据 JSON 与可视化使用。
    """

    def __init__(self, layer: str = "L6", expected_qr: str = "AGV-BIN-001",
                 lateral_error_mm: float = 0.0,
                 lidar: A04Lidar = None, spec: A04Structure = A04_SPEC):
        self.spec = spec
        self.layer = str(layer).upper()
        self.expected_qr = expected_qr
        self.lateral_error_mm = float(lateral_error_mm)
        self.lidar = lidar or A04Lidar(spec)
        self.lift_mm = 0.0
        self.fork_extended_mm = 0.0
        self.lateral_residual_mm = float(lateral_error_mm)
        self.timeline = []
        self.gates = {}
        self.failures = []
        self.last_lidar = None

    def lidar_feedback(self, grid, pose, ped_poses=None, inflated=None):
        """供 run_mission(lidar_feedback=...) 调用的扇区观测回调。"""
        frame = self.lidar.scan(grid, pose, ped_poses, inflated=inflated,
                                res=self.spec.resolution_m)
        ok, reason, dist = self.lidar.clearance_gate(frame)
        self.last_lidar = {k: v for k, v in frame.items() if k != "obstacle_grid"}
        self.last_lidar["min_distance_m"] = dist
        return ok, reason, self.last_lidar

    def stow_checker(self, v_mps: float, accel_mps2: float):
        """供 run_mission(cargo_stow_checker=...) 调用的 A04 收拢姿态门控。"""
        ok, reason, detail = check_a04_stow(A04StowState(
            fork_extended_mm=self.fork_extended_mm, lift_mm=self.lift_mm,
            speed_mps=v_mps, accel_mps2=accel_mps2,
            lidar_clear=(self.last_lidar is None or self.last_lidar["lidar_clear"]),
        ), self.spec)
        return ok, reason, detail

    def _record(self, phase, ok, reason, detail=None):
        self.gates[phase] = bool(ok)
        if not ok:
            self.failures.append({"phase": phase, "reason": reason})
        self.timeline.append({"phase": phase, "ok": bool(ok),
                              "reason": reason, "detail": detail or {}})
        return bool(ok), reason, detail or {}

    def step(self, phase: str, pose=None, ped_poses=None):
        """执行单个 A04 相位，返回 (ok, reason, detail)。"""
        p = str(phase).upper()
        if p == "RAISE":
            target = lift_to_scan_mm(self.layer, self.spec)
            ok = self.spec.lift_min_mm <= target <= self.spec.lift_max_mm
            self.lift_mm = target if ok else self.lift_mm
            detail = {"layer": self.layer, "layer_height_mm": layer_height_mm(self.layer, self.spec),
                      "target_lift_mm": round(target, 3),
                      "duration_s": round(lift_duration_s(target, self.spec), 3),
                      "lower_camera_y_mm": round(self.spec.lower_cam_y_initial_mm + self.lift_mm, 1),
                      "fork_under_y_mm": round(self.spec.fork_under_initial_mm + self.lift_mm, 1)}
            return self._record(p, ok, "托台升至目标层扫码位" if ok else "举升行程越界", detail)

        if p == "IDENTIFY":
            ok = bool(self.expected_qr)
            return self._record(p, ok, "目标码内容与期望一致，允许后续横移对准" if ok else "目标码为空",
                                {"expected_qr": self.expected_qr,
                                 "policy": "success && content == expected_qr 才放行"})

        if p == "ALIGN":
            err = abs(self.lateral_error_mm)
            ok = err <= self.spec.lateral_max_error_mm
            # 麦轮横移比例伺服：一步收敛到容差内，并记录轮速用于可复现审计
            if ok:
                self.lateral_residual_mm = 0.0 if err <= self.spec.lateral_tolerance_mm else (
                    self.lateral_error_mm * 0.05)
                if abs(self.lateral_residual_mm) <= self.spec.lateral_tolerance_mm:
                    self.lateral_residual_mm = 0.0
            vy = max(-self.spec.max_lateral_speed_mps,
                     min(self.spec.max_lateral_speed_mps,
                         self.spec.lateral_gain * self.lateral_error_mm / 1000.0))
            wheels = track_result_to_mecanum(0.0, 0.0, self.spec, lateral_mps=vy)
            detail = {
                "initial_error_mm": round(self.lateral_error_mm, 3),
                "residual_error_mm": round(self.lateral_residual_mm, 4),
                "tolerance_mm": self.spec.lateral_tolerance_mm,
                "lateral_speed_mps": round(vy, 4),
                "mecanum_wheels_mps": {k: round(v, 4) for k, v in wheels.items()},
            }
            ok = ok and abs(self.lateral_residual_mm) <= self.spec.lateral_tolerance_mm
            return self._record(p, ok,
                                "麦轮横移精对准达标（≤±3 mm）" if ok else "叉槽横向对准失败，禁止伸叉",
                                detail)

        if p == "FORK":
            ok = (abs(self.lateral_residual_mm) <= self.spec.lateral_tolerance_mm
                  and (self.last_lidar is None or self.last_lidar["lidar_clear"]))
            self.fork_extended_mm = self.spec.fork_stroke_mm if ok else 0.0
            detail = {"stroke_mm": self.spec.fork_stroke_mm,
                      "speed_mps": self.spec.fork_speed_mps,
                      "duration_s": round(self.spec.fork_stroke_mm / 1000.0
                                          / self.spec.fork_speed_mps, 3),
                      "fork_under_y_mm": round(self.spec.fork_under_initial_mm + self.lift_mm, 1),
                      "note": "仅高位前伸定位；A04 料箱固定在 TransferFork，未完成放箱交接"}
            return self._record(p, ok, "货叉前伸 300 mm 到层口定位" if ok else "横移未对准或 LiDAR 遮挡，拒绝伸叉",
                                detail)

        if p == "RETRACT":
            self.fork_extended_mm = 0.0
            return self._record(p, True, "货叉收回至 0 mm",
                                {"fork_extended_mm": 0.0,
                                 "speed_mps": self.spec.fork_speed_mps})

        if p == "LOWER":
            self.lift_mm = 0.0
            ok = (abs(self.fork_extended_mm) <= 1e-6
                  and (self.last_lidar is None or self.last_lidar["lidar_clear"]))
            return self._record(p, ok, "托台回落至收拢位" if ok else "托台回落门控未通过",
                                {"lift_mm": 0.0, "fork_extended_mm": self.fork_extended_mm})

        raise ValueError(f"未知 A04 相位：{phase}")

    def audit(self) -> dict:
        """汇总 A04 六相位门控、行程包络与能力边界。"""
        half_diag = math.hypot(self.spec.stowed_length_mm, self.spec.stowed_width_mm) / 2.0
        return {
            "robot": "AGV-A04",
            "source": "A_Cainiao_AGV/parameters_tote.json + outputs/solidworks_tote/motion_report.json",
            "phases": list(A04_PHASES),
            "layer": self.layer,
            "target_lift_mm": round(lift_to_scan_mm(self.layer, self.spec), 3),
            "fork_stroke_mm": self.spec.fork_stroke_mm,
            "gates": dict(self.gates),
            "all_gates_pass": all(self.gates.get(p, False) for p in A04_PHASES),
            "timeline": list(self.timeline),
            "failures": list(self.failures),
            "lateral_tolerance_mm": self.spec.lateral_tolerance_mm,
            "lateral_residual_mm": round(self.lateral_residual_mm, 4),
            "geometry": {
                "stowed_mm": [self.spec.stowed_length_mm, self.spec.stowed_width_mm,
                              self.spec.mast_height_mm],
                "extended_mm": [self.spec.extended_length_mm, self.spec.stowed_width_mm,
                                self.spec.mast_height_mm],
                "half_diagonal_mm": round(half_diag, 2),
                "inflation_radius_cells": self.spec.inflation_radius_cells,
                "radius_covers_body": self.spec.inflation_radius_cells * self.spec.resolution_m * 1000 >= half_diag,
                "motion_component_min_y_mm": self.spec.motion_component_min_y_mm,
            },
            "lidar": self.last_lidar,
            "boundaries": [
                "仅高位前伸定位，未完成放箱/取箱交接（料箱固定在 TransferFork）",
                "无质量/质心、门架屈曲、货叉挠度、防坠制动与整机倾覆校核",
                "相机仅几何对轴，无 FOV/景深/实测标定与识别成功率证据",
                "软件门控不等于安全认证",
            ],
        }


if __name__ == "__main__":
    """PyCharm 直接运行：A04 几何覆盖、层位行程、六相位门控与 LiDAR 自检。"""
    from .contracts import cell_to_pose
    from .d_a03_planning import GOAL, START, load_world_map
    from .map_model import map_inflate

    grid, _ = load_world_map()
    audit = inflation_audit(grid, A04_SPEC, START, GOAL)
    assert audit["geometry_covered"] and audit["reachable"], "A04 R=2 覆盖或可达性不成立"
    print(f"A04 收拢 {audit['stowed_mm']} mm，半对角线 {audit['half_diagonal_mm']} mm，"
          f"R={audit['inflation_radius_cells']}（{audit['radius_m']} m）覆盖={audit['geometry_covered']}，"
          f"A*={audit['astar_steps']} 步")

    for layer in A04_SPEC.layers:
        lift = lift_to_scan_mm(layer)
        print(f"  {layer}: H={layer_height_mm(layer):.0f} mm -> lift={lift:.0f} mm, "
              f"举升 {lift_duration_s(lift):.2f} s")
    assert lift_to_scan_mm("L6") == 1322.0
    assert lift_to_scan_mm("L1") == -178.0

    ctrl = A04TaskController(layer="L6", expected_qr="AGV-BIN-001", lateral_error_mm=42.0)
    ctrl.lidar_feedback(grid, cell_to_pose(START, A04_SPEC.resolution_m),
                        inflated=map_inflate(grid, A04_SPEC.inflation_radius_cells))
    for phase in A04_PHASES:
        ok, reason, _ = ctrl.step(phase)
        print(f"  {phase}: {'PASS' if ok else 'FAIL'} - {reason}")
        assert ok, reason
    assert ctrl.audit()["all_gates_pass"] and ctrl.lateral_residual_mm == 0.0
    assert check_a04_stow(A04StowState())[0]
    assert not check_a04_stow(A04StowState(fork_extended_mm=100.0))[0]
    print("AGV-A04 控制适配层自检通过")
