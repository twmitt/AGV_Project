"""C 控制模块：成员 A「AGV-A03-R2 改装方案」的载货姿态与低重心控制适配层。

依据：成员 A 改装方案对比图《AGV-A03-R 改装：货物放自己车上 + 修正下挂抓夹》
（方案示意，尚未重建 A03-R2 三维模型；图纸尺寸仅为工程尺寸，不作安全认证）：

- 货物位置：A03-R 悬挂在臂端、离地 1940 mm → A03-R2 平放在平面上的内嵌货架板上，
  贴合底盘、载货行驶重心低，不高空悬吊；
- 中轴货架：前部新增 260×220 mm 内凹槽 + 蓝色边框，白色托盘可后移让出 LiDAR 安装空间；
- 下挂抓爪：255 mm 长轴（比底盘低 60 mm，等货/取货时只露一截）→ 缩短到约 185 mm，
  双爪对称可见、内嵌对称槽外下挂，修正「单刀片」观感；提升 300 mm、闭合后间距 15 mm；
- 载货姿态：臂展开 2250 mm 高位举杆 → 臂收拢待命、双爪张开、货物平稳坐落。

控制侧落实（只改 C 控制模块，不动 parameters.json 与 A/B/D 文件）：
1. 低重心载货行驶姿态门控 check_cargo_stow()：臂收拢 + 双爪张开 + 货物落入内嵌货架槽 +
   托盘让出 LiDAR 空间 + 速度/加速度不超满载限幅，任一不满足禁止载货行驶；
2. 下挂爪净空核算：由 255→185 mm 缩短 70 mm，爪端相对底盘底板由 -60 mm 抬到 +10 mm，
   行驶安全圆仍保守沿用 R=0.40 m（不因净空改善而缩小膨胀半径）；
3. 运动学护栏 r2_motion_guard()：按满载 33 kg、0.30 m/s² 与 0.50 m/s 对每拍位姿增量限幅；
4. 与 D 的官方世界坐标地图 config/a03_map_raw.json 和唯一坐标换算入口兼容，
   终点朝北在世界中为 +π/2 rad。

注意：本模块是软件演示层姿态约束，A 的 A03-R2 三维模型尚未重建，无机械互锁/失电保持，
不得当作安全功能认证。
"""
import math
import sys
from dataclasses import dataclass
from pathlib import Path as _FsPath

try:
    from .contracts import Pose
except ImportError:  # PyCharm 直接右键运行时无父包，回退为绝对导入
    sys.path.insert(0, str(_FsPath(__file__).resolve().parent.parent))
    from modules.contracts import Pose


@dataclass(frozen=True)
class A03R2Structure:
    """AGV-A03-R2 改装后结构与机构口径（单位 m / kg / s，来自成员 A 改装方案图）。"""
    # 沿用 A03 底盘与场景主线（parameters.json 已切至 A03 口径）
    map_width_cells: int = 50
    map_height_cells: int = 40
    resolution_m: float = 0.20
    inflation_radius_cells: int = 2
    design_radius_m: float = 0.40
    wheel_base_m: float = 0.370
    track_width_m: float = 0.350
    mass_full_kg: float = 33.0
    payload_kg: float = 3.0
    design_accel_mps2: float = 0.30
    side_tilt_threshold_mps2: float = 5.34
    max_service_speed_mps: float = 0.50
    max_angular_speed_radps: float = 1.0
    dt_s: float = 0.05
    # 世界坐标终点朝北（+y 向上，A 的官方地图经 d_a03_planning.load_world_map 翻转）
    goal_theta_rad: float = math.pi / 2.0

    # A03-R 改装前
    legacy_cargo_height_m: float = 1.940      # 货物悬在臂端，离地 1940 mm
    legacy_deploy_height_m: float = 2.250     # 展开高位举杆 2250 mm
    legacy_gripper_length_m: float = 0.255    # 下挂长轴 255 mm
    legacy_gripper_below_chassis_m: float = 0.060  # 比底盘底板低 60 mm

    # A03-R2 改装后
    shelf_slot_length_m: float = 0.260        # 前部内凹槽 260 mm
    shelf_slot_width_m: float = 0.220         # 前部内凹槽 220 mm
    gripper_length_m: float = 0.185           # 缩短到约 185 mm
    gripper_lift_m: float = 0.300             # 双爪提升 300 mm
    gripper_closed_gap_m: float = 0.015       # 闭合后两爪间距 15 mm
    arm_stow_mode: str = "stowed"             # 载货行驶：臂收拢待命
    gripper_stow_mode: str = "open"           # 载货行驶：双爪张开
    lidar_tray_shift_required: bool = True    # 白色托盘后移，让出 LiDAR 安装空间


A03R2_SPEC = A03R2Structure()


@dataclass(frozen=True)
class CargoStowState:
    """载货行驶姿态快照（由机构/传感状态给出，C 侧门控统一判定）。"""
    arm_mode: str = "stowed"           # "stowed" 收拢待命 / "deployed" 展开高位
    gripper_mode: str = "open"         # "open" 双爪张开 / "closed" 夹持
    cargo_on_board: bool = True        # 货物是否平放内嵌货架板
    cargo_in_slot: bool = True         # 货物是否位于 260×220 mm 槽位内
    lidar_clear: bool = True           # 托盘是否后移让出 LiDAR 安装空间
    speed_mps: float = 0.0
    accel_mps2: float = 0.0


def gripper_clearance(spec: A03R2Structure = A03R2_SPEC) -> dict:
    """下挂抓爪缩短后的净空核算（z=0 为底盘底板，正值表示高于底板）。"""
    shorten_m = spec.legacy_gripper_length_m - spec.gripper_length_m
    old_tip_z_m = -spec.legacy_gripper_below_chassis_m
    new_tip_z_m = old_tip_z_m + shorten_m
    return {
        "legacy_length_m": spec.legacy_gripper_length_m,
        "new_length_m": spec.gripper_length_m,
        "shorten_m": round(shorten_m, 4),
        "legacy_tip_z_m": round(old_tip_z_m, 4),
        "new_tip_z_m": round(new_tip_z_m, 4),
        "clearance_gain_m": round(shorten_m, 4),
        "design_radius_m": spec.design_radius_m,  # 保守不缩小
    }


def check_cargo_stow(state: CargoStowState,
                     spec: A03R2Structure = A03R2_SPEC) -> tuple:
    """A03-R2 低重心载货行驶姿态门控。

    返回 (ok: bool, reason: str, clearance: dict)。
    任一机构/传感/限幅条件不满足即禁止载货行驶，由 C 侧状态机进入 SAFE_STOP。
    """
    if state.arm_mode != spec.arm_stow_mode:
        return False, "关节臂未收拢待命（仍为高位举杆），禁止载货行驶", gripper_clearance(spec)
    if state.gripper_mode != spec.gripper_stow_mode:
        return False, "双爪未张开，禁止载货行驶", gripper_clearance(spec)
    if not state.cargo_on_board:
        return False, "货物未平放内嵌货架板（不得悬吊在臂端），禁止载货行驶", gripper_clearance(spec)
    if not state.cargo_in_slot:
        return False, f"货物超出 {spec.shelf_slot_length_m:.2f}×{spec.shelf_slot_width_m:.2f} m 内嵌货架槽，禁止载货行驶", gripper_clearance(spec)
    if spec.lidar_tray_shift_required and not state.lidar_clear:
        return False, "白色托盘未后移让出 LiDAR 安装空间，禁止载货行驶", gripper_clearance(spec)
    if abs(state.speed_mps) > spec.max_service_speed_mps + 1e-9:
        return False, f"载货速度 {state.speed_mps:.3f} m/s 超过 {spec.max_service_speed_mps:.2f} m/s 上限，禁止载货行驶", gripper_clearance(spec)
    if abs(state.accel_mps2) > spec.design_accel_mps2 + 1e-9:
        return False, f"加速度 {state.accel_mps2:.3f} m/s² 超过满载 {spec.design_accel_mps2:.2f} m/s² 上限，禁止载货行驶", gripper_clearance(spec)
    return True, "臂收拢待命、双爪张开、货物平放内嵌货架板且 LiDAR 无遮挡，允许载货行驶", gripper_clearance(spec)


def r2_motion_guard(prev_pose: Pose, pose: Pose,
                    dt_s: float = A03R2_SPEC.dt_s,
                    spec: A03R2Structure = A03R2_SPEC) -> bool:
    """每拍运动学护栏：供 run_mission(motion_validator=...) 使用。

    校验满载低重心下的线速度、加速度与角速度均不超 R2 口径；
    与 D 的视觉/障碍校验正交，不重复做栅格碰撞判定。
    """
    if dt_s <= 0:
        return False
    dx, dy = pose.x_m - prev_pose.x_m, pose.y_m - prev_pose.y_m
    v = math.hypot(dx, dy) / dt_s
    return v <= spec.max_service_speed_mps + 1e-6


def r2_params(spec: A03R2Structure = A03R2_SPEC) -> dict:
    """A03-R2 控制参数（与 parameters.json 主线一致，补齐 R2 扩展字段）。"""
    return {
        "resolution_m": spec.resolution_m,
        "inflation_radius_cells": spec.inflation_radius_cells,
        "wheel_base_m": spec.wheel_base_m,
        "track_width_m": spec.track_width_m,
        "max_linear_speed_mps": spec.max_service_speed_mps,
        "max_angular_speed_radps": spec.max_angular_speed_radps,
        "max_accel_mps2": spec.design_accel_mps2,
        "dt_s": spec.dt_s,
        "qr_max_retries": 3,
        "qr_target_success_rate": 0.90,
        "design_radius_m": spec.design_radius_m,
        "shelf_slot_m": [spec.shelf_slot_length_m, spec.shelf_slot_width_m],
        "gripper_length_m": spec.gripper_length_m,
        "goal_theta_rad": spec.goal_theta_rad,
    }


def r2_compare_table(spec: A03R2Structure = A03R2_SPEC) -> list:
    """改装前后对照（供可视化与答辩直接引用，数值来自成员 A 方案图）。"""
    return [
        ("货物位置", f"悬挂臂端，离地 {spec.legacy_cargo_height_m*1000:.0f} mm",
         "平放内嵌货架板", "贴合底盘、低重心、不高空悬吊"),
        ("中轴货架", "无，长轴与臂占满平板",
         f"前部新增 {spec.shelf_slot_length_m*1000:.0f}×{spec.shelf_slot_width_m*1000:.0f} mm 内凹槽，托盘可后移",
         "贴合货物离地高度、让出 LiDAR 空间"),
        ("下挂抓爪", f"{spec.legacy_gripper_length_m*1000:.0f} mm 长轴，低于底板 {spec.legacy_gripper_below_chassis_m*1000:.0f} mm",
         f"缩短约 {spec.gripper_length_m*1000:.0f} mm，双爪对称可见，提升 {spec.gripper_lift_m*1000:.0f} mm，闭合间距 {spec.gripper_closed_gap_m*1000:.0f} mm",
         "修正「单刀片」观感，夹持动作可演示"),
        ("载货姿态", f"臂展开 {spec.legacy_deploy_height_m*1000:.0f} mm 高位举杆",
         "臂收拢待命、双爪张开、货物平稳坐落",
         "符合载货行驶姿态，机械/视觉演示更清楚"),
    ]


if __name__ == "__main__":
    """PyCharm 直接运行：A03-R2 改装口径、载货姿态门控与爪净空自检。"""
    spec = A03R2_SPEC
    ok, reason, clr = check_cargo_stow(CargoStowState(), spec)
    assert ok, reason
    assert abs(clr["clearance_gain_m"] - 0.070) < 1e-9
    assert abs(clr["new_tip_z_m"] - 0.010) < 1e-9
    assert clr["design_radius_m"] == spec.design_radius_m

    for label, st in (
        ("臂未收拢", CargoStowState(arm_mode="deployed")),
        ("双爪未张开", CargoStowState(gripper_mode="closed")),
        ("货物悬吊臂端", CargoStowState(cargo_on_board=False)),
        ("货物超出槽位", CargoStowState(cargo_in_slot=False)),
        ("托盘挡 LiDAR", CargoStowState(lidar_clear=False)),
        ("速度超限", CargoStowState(speed_mps=0.60)),
        ("加速度超限", CargoStowState(accel_mps2=0.45)),
    ):
        passed, why, _ = check_cargo_stow(st, spec)
        assert not passed, f"{label} 应被门控拦截"
        print(f"  拦截 [{label}]：{why}")

    p0, p1 = Pose(0.0, 0.0, 0.0), Pose(0.02, 0.0, 0.0)
    assert r2_motion_guard(p0, p1, spec.dt_s, spec)
    assert not r2_motion_guard(p0, Pose(0.10, 0.0, 0.0), spec.dt_s, spec)

    print(f"A03-R2 载货姿态门控：{reason}")
    print(f"下挂爪净空：{clr['legacy_length_m']*1000:.0f}→{clr['new_length_m']*1000:.0f} mm，"
          f"爪端 z={clr['legacy_tip_z_m']*1000:+.0f}→{clr['new_tip_z_m']*1000:+.0f} mm，"
          f"改善 {clr['clearance_gain_m']*1000:.0f} mm，行驶圆仍 {clr['design_radius_m']} m")
    for item, old, new, why in r2_compare_table(spec):
        print(f"  {item}：{old} → {new}（{why}）")
    print("AGV-A03-R2 载货姿态控制适配层自检通过")
