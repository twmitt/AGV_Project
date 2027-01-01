"""C 控制模块：AGV-A04 货架分层存取控制适配层（改后方案 / 含放箱与取箱交接）。

依据《A04货架分层存取_分工改动清单.docx》§0.3/§0.4/C1–C5 与 A 包落地模型口径：
- 收拢地面投影 672×418 mm（后侧Accent −320 至车前固定地面下视相机 +352），半对角线 395.70 mm
  < 0.40 m -> 0.20 m/格下 R=2 覆盖不变，50×40 官方地图不变、至 B1 前对接位 A* 27 步（5.40 m）；
  固定门架高 2136 mm；
- 改后行程：Lift_Y 双向 −210..+1340 mm（清单 A3 写 −180，A03 已作废；L1 落箱需 −190、
  叉唇让位位需 −204，故下限取 −210）；Fork_X 0..670 mm
  （A Rev.2 两级同步前伸 390+280，Motion FORK 段 4.0–7.0 s）；
- 逐层几何（清单 §0.3，料箱底初始高 490 mm，落箱余量 δ=20 mm，叉齿厚 12、叉唇高出叉齿顶 12）：
  伸叉扫码位 lift_scan = H + 20 − 490 = H − 470，料箱底 = H + 20，叉齿底 = H + 8；
  落箱位     lift_release = lift_scan − 20 = H − 490，料箱底 = H（落在层板），
  叉齿穿槽 12 mm，但叉唇顶仍高出层板顶 12 mm（H..H+12），此时水平动叉会钩到料箱前/后壁；
  让位位     lift_clear = lift_release − (12 + 2) = H − 504，叉唇顶 = H − 2（低于层板顶 2 mm），
  放箱空叉收回前、取箱空叉伸入前都必须先到让位位；
  L1..L6 扫码位 −170/+130/+430/+730/+1030/+1330 mm，落箱位再减 20 mm，让位位再减 14 mm；
- 叉槽断面：叉齿 z=±66..94（宽 28 mm），槽中心 z=±80、宽 ≥34 mm、长 500 mm
  （A Rev.2 层板深 500 mm，叉槽贯通），单侧余量 3 mm，料箱底宽 184 mm 跨两槽、
  实心支承 126 mm（184 − 2×(92−63)），叉齿进架 390 mm（叉尖 x=890 − 前立面 500）、料箱进架 102 mm
  （料箱后壁 x=602 − 前立面 500）；
- 作业时序（清单 §0.4）：
  放箱 START→PLAN→DRIVE→RAISE→IDENTIFY→ALIGN→FORK(670=390+280)→LOWER(降20落箱)
       →RETRACT(先降14 mm到让位位 H−504，空叉收叉)→RESET(回行驶位)→DONE
  取箱为逆过程：RAISE(扫码位 lift=H−470)→IDENTIFY(层口码内容+位置校验)
       →ALIGN→FORK(先降 34 mm 至让位位 H−504 再空叉入槽)
       →PICKUP(升 34 mm：14 mm 让位间隙 + 20 mm 托起至 H−470)→RETRACT(带箱收回)→RESET→DONE
  ALIGN 为 C 侧补清单 C3 的麦轮 z 向横移精对准（≤±3 mm），弥补 ±3° 停靠航向
  在 500 mm 面距上约 26.2 mm 的横偏缺口；允许初始横偏 ≤100 mm，按
  err_n = err × 0.05^n 迭代收敛到 ≤3 mm 或达到步数上限（默认 6 步）；
- C3 门控：停靠面距 500±80 mm（与 D 侧 dock_face_tol_m=0.08 一致）、车头航向
  偏差 ≤3°（与 D 侧 heading_tol_deg=3.0 一致）、
  目标层 lift 在行程内、门架顶不超高、叉齿/叉槽/层板包络无碰撞、错码重试 ≤3，
  失败输出原因码并 SAFE_STOP；
- C5 异常回退：落箱/取箱失败、卡叉、超行程、错码超时进 SAFE_STOP，
  禁止带箱/伸叉行驶，复位回 STOW（fork=0、lift=0）后才允许恢复；
  分级故障处置与恢复闭环见 controller_fault_recovery.py（按原因码重新停靠、
  横移重对准、回扫码位重扫、LiDAR 停等清障、受控退叉回 STOW、急停人工介入）。

边界（如实）：A 侧料箱与 TransferFork 实体解耦、货架层板叉槽、顺序 Motion 重算、
质量/质心/门架屈曲/货叉挠度/防坠制动与倾覆校核尚未落地，本模块的交接时序与门控
是 C 侧解析仿真口径，不等于实物交接验证或安全认证；相机无 FOV/景深实测标定。

本文件只属于 C 控制模块：不改四项冻结接口、不改地图与公共参数、不修改 A/B/D 文件。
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
    """AGV-A04 改后结构与机构口径（长度单位 mm / m，见清单 §0.1–§0.3）。"""
    # 场景与膨胀（A 包基线，与团队 50×40 / 0.20 m 地图一致，不扩到 50×44）
    map_width_cells: int = 50
    map_height_cells: int = 40
    resolution_m: float = 0.20
    inflation_radius_cells: int = 2
    design_radius_m: float = 0.40          # 半对角线 395.70 mm 向上取整，R=2 不变
    # 外形包络（收拢 672 含后侧Accent −320 与车前固定地面下视相机 +352；Fork_X=670 时叉尖 x=890 mm，
    # 按旧口径 820+120 同式重算保守总长 890+120=1010 mm）
    stowed_length_mm: float = 672.0
    stowed_width_mm: float = 418.0
    mast_height_mm: float = 2136.0
    extended_length_mm: float = 1010.0
    # 托台升降（清单 A3 旧值 −180 作废；A04 Rev.2 机械下限 −200 不够 L1 让位位 −204，统一放宽到 −210）
    lift_min_mm: float = -210.0
    lift_max_mm: float = 1340.0
    fork_under_initial_mm: float = 478.0   # 叉齿下表面初始高度
    tote_bottom_initial_mm: float = 490.0  # 料箱底初始高度（清单 §0.3 基准）
    motion_component_min_y_mm: float = 1780.0  # 右侧叉滑套，避障净空按此值
    lift_speed_mps: float = 0.3305         # B 执行器 Lift_Y 上限 0.3305 m/s（A Motion RAISE 430 mm/3.2 s 待实测复标）
    lift_accel_mps2: float = 0.50          # B 执行器 Lift_Y 加速度上限 0.50 m/s²（设计假设，A Motion 未给加速度）
    # 货叉前伸（A Rev.2：Fork_X 0..670，两级同步前伸 390+280）
    fork_stroke_mm: float = 670.0
    fork_stage1_mm: float = 390.0
    fork_stage2_mm: float = 280.0
    fork_speed_mps: float = 0.335          # A Rev.2 货叉峰值速度 0.335 m/s（两级同步，平均 223.3 mm/s）
    fork_accel_mps2: float = 0.335         # A Rev.2 梯形加减速 0.335 m/s²：670 mm 全程恰 3.0 s（Motion 4.0–7.0 s）
    # 对接与交接几何（清单 §0.3 + A Rev.2 参数）
    docking_face_distance_mm: float = 500.0     # (R+0.5)×0.20 m
    docking_distance_tol_mm: float = 80.0       # 与 D 侧 dock_face_tol_m=0.08 对齐（覆盖 T2 ±0.10 m 前冲误差）
    docking_heading_tol_deg: float = 3.0        # 与 D 侧 heading_tol_deg=3.0 一致
    drop_clearance_mm: float = 20.0             # 落箱下降余量 δ
    fork_above_shelf_mm: float = 8.0            # 伸叉位叉齿底高于层板
    fork_tine_thickness_mm: float = 12.0        # 叉齿厚（叉齿底 478 → 叉齿顶 490 = 料箱底）
    fork_lip_height_mm: float = 12.0            # 叉唇高出叉齿顶 12 mm（A Rev.2：490..502）
    fork_lip_clear_margin_mm: float = 2.0       # 水平动叉时叉唇顶需低于层板顶的安全余量
    fork_penetration_mm: float = 390.0          # 叉齿进架深度（叉尖 890 − 前立面 500）
    tote_penetration_mm: float = 102.0          # 料箱进架深度（料箱后壁 602 − 前立面 500）
    shelf_depth_mm: float = 500.0               # A Rev.2 层板深 500
    fork_tooth_width_mm: float = 28.0           # 叉齿 z=±66..94
    fork_tooth_z_mm: float = 80.0
    slot_center_z_mm: float = 80.0              # 槽中心 z=±80
    slot_width_mm: float = 34.0                 # 槽宽 ≥34 mm -> 单侧余量 3 mm
    slot_length_mm: float = 500.0               # 层板深 500 mm：叉槽贯通（A Rev.2 slot_length_mm=500）
    tote_base_width_mm: float = 184.0           # 料箱底宽 z=−92..92
    shelf_support_mm: float = 126.0             # 料箱底实心支承 = 184 − 2×(92−63)，与 A Rev.2 tote_support_width_mm=126 一致
    # 相机（随托台升降）
    lower_cam_y_initial_mm: float = 486.0
    lower_cam_y_final_mm: float = 1808.0
    lower_cam_z_mm: float = -147.0
    top_cam_y_initial_mm: float = 776.0
    top_cam_y_final_mm: float = 2098.0
    qr_example_target_mm: tuple = (480.0, 1800.0, -147.0)
    lower_cam_axis_offset_deg: float = 1.7
    top_cam_axis_offset_deg: float = 47.8
    # 底盘沿用 A03（四轮麦轮独立驱动，具备 z 向横移能力）
    wheel_base_m: float = 0.370
    track_width_m: float = 0.350
    wheel_radius_m: float = 0.06117
    max_linear_speed_mps: float = 0.50
    max_angular_speed_radps: float = 1.0
    max_lateral_speed_mps: float = 0.20
    design_accel_mps2: float = 0.30
    dt_s: float = 0.05
    qr_max_retries: int = 3
    # 叉槽横向对准（叉齿 28 mm / 槽宽 ≥34 mm -> 单侧余量 3 mm）
    # 允许初始横偏 ≤100 mm；按 err × 0.05^n 迭代收敛到 ≤3 mm 或达到步数上限
    lateral_tolerance_mm: float = 3.0
    lateral_max_error_mm: float = 100.0
    lateral_decay: float = 0.05
    lateral_max_iterations: int = 6
    lateral_gain: float = 4.0
    # LiDAR（沿用 A03 前装，平面发射点取车头前缘保守值；外参未实测标定）
    lidar_ref_m: tuple = (0.320, 0.0)
    lidar_fov_deg: float = 180.0
    lidar_angle_step_deg: float = 10.0      # 19 射线
    lidar_max_range_m: float = 2.50
    # 近距遮挡阈值：发射点前伸 0.32 m；A04 货架对接面距 500±80 mm，镜头到层板前立面
    # 合法净空为 0.10..0.18 m（B1 对接位名义 0.18 m），原 0.25 m 会把合规对接位与 B 排
    # 对接通道全部判为遮挡；按近距盲区口径取 0.10 m（1 格射线步进，实际触发 <0.15 m）。
    lidar_occlusion_range_m: float = 0.10
    # 六层货架（A 包基线，层高 0.30 m、层净高 0.27 m）
    layers: tuple = ("L1", "L2", "L3", "L4", "L5", "L6")
    layer_height_mm: float = 300.0
    layer_clear_height_mm: float = 270.0


A04_SPEC = A04Structure()

# 清单 §0.4 放箱相位（ALIGN 为 C 侧补充的横移精对准，位于识码与伸叉之间）
A04_PHASES = ("RAISE", "IDENTIFY", "ALIGN", "FORK", "LOWER", "RETRACT", "RESET")
# 清单 §0.4 取箱逆过程相位
A04_RETRIEVE_PHASES = ("RAISE", "IDENTIFY", "ALIGN", "FORK", "PICKUP", "RETRACT", "RESET")
# 清单 C1 要求的五个核心相位（与 ALIGN/IDENTIFY 一起覆盖全部状态）
A04_DEPLOY_PHASES = ("RAISE", "FORK", "LOWER", "RETRACT", "RESET")

# C3 门控失败原因码
A04_REASON_CODES = {
    "E_FACE_DIST": "停靠面距偏离 500 mm 超过停靠误差",
    "E_HEADING": "车头未正对货架面（航向误差超 3°）",
    "E_LIFT_RANGE": "目标层举升行程越界",
    "E_MAST_HEIGHT": "托台/顶部相机超出门架 2136 mm",
    "E_SLOT_GEOM": "叉齿/叉槽/层板包络干涉或支承不足",
    "E_LATERAL": "叉槽横向对准超 ±3 mm",
    "E_SCAN_POS": "识码时托台不在扫码位 H−470，无法校验层口码位置",
    "E_LIDAR": "LiDAR 前向扇区近距遮挡",
    "E_QR": "目标码未识别或内容不匹配",
    "E_HANDOFF": "交接状态不合法（带箱收叉或未脱叉）",
    "E_STOW": "复位后未回到 STOW（货叉 0、托台行驶位）",
}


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
        "deploy_forward_ext_m": spec.fork_stroke_mm / 1000.0,
    }


def layer_height_mm(layer: str, spec: A04Structure = A04_SPEC) -> float:
    """A 包六层层板/层口高度 H（mm）：L1=300 … L6=1800。"""
    name = str(layer).upper()
    if name not in spec.layers:
        raise ValueError(f"未知层位 {layer}，应为 {spec.layers}")
    return (spec.layers.index(name) + 1) * spec.layer_height_mm


def lift_to_scan_mm(layer: str, spec: A04Structure = A04_SPEC) -> float:
    """伸叉/扫码位托台行程 lift = H + δ − 490（mm，清单 §0.3）。

    此时料箱底 = 490 + lift = H + 20 mm，叉齿底 = 478 + lift = H + 8 mm，
    下层相机 y = 486 + lift = H + 16 mm（与清单 B1 的扫码位一致）。
    """
    lift = layer_height_mm(layer, spec) + spec.drop_clearance_mm - spec.tote_bottom_initial_mm
    if not (spec.lift_min_mm <= lift <= spec.lift_max_mm):
        raise ValueError(f"{layer} 层所需伸叉行程 {lift:.1f} mm 超出 "
                         f"[{spec.lift_min_mm}, {spec.lift_max_mm}] mm")
    return lift


def lift_to_release_mm(layer: str, spec: A04Structure = A04_SPEC) -> float:
    """落箱位托台行程 = 伸叉位再降 δ=20 mm（清单 §0.3/§0.4）。

    料箱底 = H（落在层板），叉齿顶 = H（穿过叉槽 12 mm），但叉唇顶 = H + 12
    （叉唇高出叉齿顶 12 mm），只能用于落箱瞬间；此后水平动叉必须先到让位位。
    """
    return lift_to_scan_mm(layer, spec) - spec.drop_clearance_mm


def lift_to_fork_clear_mm(layer: str, spec: A04Structure = A04_SPEC) -> float:
    """叉唇让位位（水平动叉位）= 落箱位再降 叉唇高 12 + 安全余量 2 = 14 mm。

    料箱仍在层板上（箱底 H）；叉齿顶 = H − 14、叉唇顶 = H − 2（低于层板顶 2 mm）。
    放箱：LOWER 落箱后先降到让位位，空叉才能收回；取箱：伸叉前先降到让位位，
    空叉才能从箱底下方通过，PICKUP 再由让位位升回伸叉/托举位。
    """
    lift = lift_to_release_mm(layer, spec) - (spec.fork_lip_height_mm
                                              + spec.fork_lip_clear_margin_mm)
    if not (spec.lift_min_mm <= lift <= spec.lift_max_mm):
        raise ValueError(f"{layer} 层叉唇让位位 {lift:.1f} mm 超出 "
                         f"[{spec.lift_min_mm}, {spec.lift_max_mm}] mm")
    return lift


def lift_duration_s(lift_mm: float, spec: A04Structure = A04_SPEC) -> float:
    """按 A04 举升梯形速度曲线计算单程举升时间（s）。

    与 B 执行器同一限幅口径：峰值 v=0.3305 m/s、加/减速度 a=0.50 m/s²。
    行程 d ≥ v²/a 时为梯形 t = d/v + v/a（1330 mm ≈ 4.685 s，执行器离散实测 4.75 s）；
    短行程未达峰值时为三角形 t = 2√(d/a)。
    注：A Rev.2 Motion 的 RAISE 段为 430 mm / 3.2 s（约 134 mm/s），举升速度待 A 实测复标，
    B 执行器上限暂保持 0.3305 m/s 不重标。
    """
    d = abs(lift_mm) / 1000.0
    v = spec.lift_speed_mps
    a = spec.lift_accel_mps2
    if d <= 0.0:
        return 0.0
    if d >= v * v / a:
        return d / v + v / a
    return 2.0 * math.sqrt(d / a)


def fork_duration_s(fork_mm: float = None, spec: A04Structure = A04_SPEC) -> float:
    """按 A04 Rev.2 货叉梯形速度曲线计算伸/收叉时间（s）。

    峰值速度 v=0.335 m/s、加/减速度 a=0.335 m/s²：行程 d ≥ v²/a 时为
    梯形曲线 t = d/v + v/a（670 mm 恰 3.0 s，对应 Motion FORK 4.0–7.0 s）；
    短行程未达峰值时为三角形曲线 t = 2√(d/a)。
    """
    d = (spec.fork_stroke_mm if fork_mm is None else abs(fork_mm)) / 1000.0
    v = spec.fork_speed_mps
    a = spec.fork_accel_mps2
    if d <= 0.0:
        return 0.0
    if d >= v * v / a:
        return d / v + v / a
    return 2.0 * math.sqrt(d / a)


def handoff_geometry_audit(spec: A04Structure = A04_SPEC) -> dict:
    """清单 §0.3 叉齿/叉槽/料箱几何包络校核（C3 门控的静态依据）。"""
    slot_low = spec.slot_center_z_mm - spec.slot_width_mm / 2.0
    slot_high = spec.slot_center_z_mm + spec.slot_width_mm / 2.0
    tooth_low = spec.fork_tooth_z_mm - spec.fork_tooth_width_mm / 2.0
    tooth_high = spec.fork_tooth_z_mm + spec.fork_tooth_width_mm / 2.0
    side_margin = min(tooth_low - slot_low, slot_high - tooth_high)
    # 槽长需同时覆盖：叉齿进架、前冲容差下的最大伸入、层板全深（贯通）
    slot_length_needed = max(spec.fork_penetration_mm,
                             spec.fork_penetration_mm + spec.docking_distance_tol_mm,
                             spec.shelf_depth_mm)
    fork_tip_x_mm = spec.docking_face_distance_mm + spec.fork_penetration_mm
    tote_rear_x_mm = spec.docking_face_distance_mm + spec.tote_penetration_mm
    # 实心支承：料箱底宽内扣除两条叉槽占用的 z 区间（槽端超出箱底的部分不扣）
    half_base = spec.tote_base_width_mm / 2.0
    slot_in_base = max(0.0, min(half_base, slot_high) - max(-half_base, slot_low))
    support_calc_mm = max(0.0, spec.tote_base_width_mm - 2.0 * slot_in_base)
    # 叉唇竖向包络：叉唇顶初始 = 料箱底 490 + 唇高 12 = 502（A 的 FORK_LIP_Y_MAX_MM）。
    # 落箱位 lift_release = H − 490 → 叉唇顶 = 502 + H − 490 = H + 12（高于层板顶 12 mm，
    # 水平动叉会钩住料箱前/后壁）；让位位再降 唇高 + 余量 = 14 mm → 叉唇顶 = H − 2。
    lip_top_initial_mm = spec.tote_bottom_initial_mm + spec.fork_lip_height_mm
    lip_above_shelf_at_release_mm = spec.fork_lip_height_mm
    lip_above_shelf_at_clear_mm = -spec.fork_lip_clear_margin_mm
    return {
        "slot_center_z_mm": spec.slot_center_z_mm,
        "slot_width_mm": spec.slot_width_mm,
        "slot_length_mm": spec.slot_length_mm,
        "slot_length_needed_mm": round(slot_length_needed, 3),
        "slot_through": spec.slot_length_mm >= spec.shelf_depth_mm - 1e-9,
        "fork_tooth_z_range_mm": [tooth_low, tooth_high],
        "slot_z_range_mm": [slot_low, slot_high],
        "single_side_margin_mm": round(side_margin, 3),
        "slot_clear": (side_margin >= 0.0
                       and spec.slot_length_mm >= slot_length_needed - 1e-9),
        "fork_stroke_mm": spec.fork_stroke_mm,
        "stage1_mm": spec.fork_stage1_mm,
        "stage2_mm": spec.fork_stage2_mm,
        "fork_penetration_mm": spec.fork_penetration_mm,
        "tote_penetration_mm": spec.tote_penetration_mm,
        "shelf_depth_mm": spec.shelf_depth_mm,
        "fork_tip_x_mm": round(fork_tip_x_mm, 3),
        "tote_rear_x_mm": round(tote_rear_x_mm, 3),
        "tote_inside_shelf": 0.0 <= spec.tote_penetration_mm <= spec.shelf_depth_mm,
        "tote_base_width_mm": spec.tote_base_width_mm,
        "shelf_support_mm": spec.shelf_support_mm,
        "shelf_support_calc_mm": round(support_calc_mm, 3),
        "support_ok": (support_calc_mm > 0.0
                       and abs(support_calc_mm - spec.shelf_support_mm) <= 1e-6),
        "drop_clearance_mm": spec.drop_clearance_mm,
        "fork_above_shelf_mm": spec.fork_above_shelf_mm,
        "fork_tine_thickness_mm": spec.fork_tine_thickness_mm,
        "fork_lip_height_mm": spec.fork_lip_height_mm,
        "fork_lip_clear_margin_mm": spec.fork_lip_clear_margin_mm,
        "fork_lip_top_initial_mm": round(lip_top_initial_mm, 3),
        "fork_clear_drop_mm": round(spec.fork_lip_height_mm + spec.fork_lip_clear_margin_mm, 3),
        "lip_top_above_shelf_at_release_mm": round(lip_above_shelf_at_release_mm, 3),
        "lip_top_above_shelf_at_clear_mm": round(lip_above_shelf_at_clear_mm, 3),
        "lip_clear_ok": bool(lip_above_shelf_at_release_mm > 0.0
                             and lip_above_shelf_at_clear_mm < 0.0),
        "note": "C 侧按 A Rev.2 数值做解析包络校核：层深/槽长 500 贯通、叉尖 x=890、"
                "料箱后壁 x=602；叉唇顶在落箱位高于层板顶 12 mm，水平动叉须先到让位位"
                "（再降 14 mm，叉唇顶低于层板顶 2 mm）；A 侧层板叉槽实体已按 Rev.2 建模，"
                "D 侧需同步 Rev.2 参数",
    }


def lateral_align_solve(error_mm: float, spec: A04Structure = A04_SPEC) -> dict:
    """麦轮 z 向横移精对准迭代：err_n = err × 0.05^n，直到 ≤±3 mm 或达步数上限。

    返回迭代轨迹 trace_mm（含初始误差，共 iterations+1 项）、最终残差、
    是否收敛与是否落在允许的初始横偏上限（lateral_max_error_mm=100 mm）内。
    """
    err = float(error_mm)
    tol = spec.lateral_tolerance_mm
    trace = [round(err, 4)]
    residual = err
    steps = 0
    while abs(residual) > tol and steps < spec.lateral_max_iterations:
        residual = residual * spec.lateral_decay
        steps += 1
        trace.append(round(residual, 4))
    return {
        "initial_error_mm": round(err, 3),
        "residual_error_mm": round(residual, 4),
        "tolerance_mm": tol,
        "decay": spec.lateral_decay,
        "max_iterations": spec.lateral_max_iterations,
        "iterations": steps,
        "trace_mm": trace,
        "converged": abs(residual) <= tol,
        "within_max_error": abs(err) <= spec.lateral_max_error_mm,
    }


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
    """A04 行驶收拢姿态：货叉 0、托台行驶位、速度/加速度限幅内、LiDAR 净空。"""
    fork_extended_mm: float = 0.0
    lift_mm: float = 0.0
    speed_mps: float = 0.0
    accel_mps2: float = 0.0
    lidar_clear: bool = True
    carrying_tote: bool = False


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
        "carrying_tote": bool(state.carrying_tote),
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
    if spec.top_cam_y_initial_mm + lift_mm > spec.mast_height_mm + 1e-6:
        reasons.append("顶部相机超出门架高度 2136 mm")
    return omega, (not reasons), ("；".join(reasons) if reasons else "A04 运动学护栏通过")


def a04_avoidance_config(spec: A04Structure = A04_SPEC) -> AvoidanceConfig:
    """A04 行驶圆 0.40 m 的动态避障口径（与 A04 Rev.2 半对角线 395.70 mm 对齐）。"""
    return replace(a03_avoidance_config(A03_SPEC),
                   robot_radius_m=spec.design_radius_m)


def a04_default_pedestrians() -> list:
    """A04 50×40 官方地图的动态行人（世界坐标，与既有主线一致）。

    P2 走 A/B 排货架之间的通道北侧 y=25（世界格），避开主线终点 B1 前对接位
    (14,23) 与车头正对 B 排货架时的对接包络；原 y=22 横穿 B 排对接通道。
    """
    return [
        Pedestrian("P1", ((3, 10), (46, 10)), speed_mps=0.22, radius_m=0.12,
                   phase_s=16.0, mode="pingpong", yield_brake_only=True),
        Pedestrian("P2", ((3, 25), (46, 25)), speed_mps=0.18, radius_m=0.12,
                   phase_s=1.0, mode="pingpong"),
    ]


class A04TaskController:
    """A04 放箱/取箱交接执行器（清单 §0.4、C1–C5）。

    作为可选回调接入 simulation.run_mission(a04_enabled=True, a04_controller=...)；
    所有门控、交接状态（tote_on_fork / tote_on_shelf）与原因码记录到 timeline，
    供证据 JSON 与可视化使用。
    """

    def __init__(self, layer: str = "L6", expected_qr: str = "AGV-BIN-001",
                 lateral_error_mm: float = 0.0,
                 lidar: A04Lidar = None, spec: A04Structure = A04_SPEC,
                 mode: str = "deposit", face_distance_mm: float = None,
                 heading_error_deg: float = 0.0, slot_offset_mm: float = 0.0,
                 docking_auditor=None,
                 layer_code: str = None, camera_feed=None, actuator=None,
                 recovery_manager=None):
        """``expected_qr`` 是到站货物码 ``AGV-BIN-*``（cargo，D 订单 target_qr）；
        ``mode``：``deposit``＝放箱（车上→货架，箱初始在叉上）、
        ``retrieve``＝取箱（货架→车上，箱初始在层板，逆过程取回）；
        ``docking_auditor(pose) -> dict``（D 侧实际到位几何，方案一）：注入后对接门控
        以实际停靠位计算面距/航向/横向偏移，未注入时保持 C 侧名义口径；
        ``layer_code`` 是层口牌码 ``RACK-<排><组>-L<层>``（shelf，仅伸叉前校验用）；
        ``camera_feed(camera, context)`` 为相机帧源（B 侧虚拟相机或真实相机）。
        三者都给时 IDENTIFY 走朝内货物相机校验货物码、FORK 前走下层相机校验层口码；
        均未给时保持原 C 侧门控口径（仅做代价/对接/包络判定），审计中如实标记未接线。
        """
        self.spec = spec
        self.layer = str(layer).upper()
        self.expected_qr = expected_qr
        self.mode = "retrieve" if str(mode).lower() in ("retrieve", "pickup") else "deposit"
        self.face_distance_mm = (spec.docking_face_distance_mm if face_distance_mm is None
                                 else float(face_distance_mm))
        self.heading_error_deg = float(heading_error_deg)
        self.slot_offset_mm = float(slot_offset_mm)
        self.lateral_error_mm = float(lateral_error_mm) + self.slot_offset_mm
        self.lidar = lidar or A04Lidar(spec)
        self.lift_mm = 0.0
        self.fork_extended_mm = 0.0
        self.lateral_residual_mm = float(self.lateral_error_mm)
        self.lateral_iterations = 0
        self.lateral_trace_mm = []
        self.lateral_converged = False
        self.scan_position_checked = False
        self.position_checked = False
        self.tote_on_fork = (self.mode == "deposit")
        self.tote_on_shelf = False
        self.timeline = []
        self.gates = {}
        self.failures = []
        self.reason_code = None
        self.last_lidar = None
        self.docking_detail = None
        # C5 故障分级处置与恢复闭环（默认按原因码规划处置；显式 recover() 才执行动作）
        from .controller_fault_recovery import FaultRecoveryManager
        self.recovery = recovery_manager or FaultRecoveryManager(spec)
        self.recovery_log = []
        self.recovery_history = []
        self.last_failed_phase = None
        # 方案一（D/C 合并）：注入实际到位几何 auditor（pose -> dict）后，面距/航向/
        # 横向偏移改由实际停靠位计算；未注入时保持 C 侧名义口径，既有回归不受影响。
        self.docking_auditor = docking_auditor
        self.actual_docking = None
        self.actual_pose = None
        # ---- B1–B5 码校验与执行器接线 ----
        self.camera_feed = camera_feed
        self.layer_code = layer_code
        self.layer_gate = None
        self.cargo_check = None
        self.layer_check = None
        self.safe_stop_required = False
        if camera_feed is not None and self.layer_code is None:
            from .a04_camera_feed import default_plate_code
            self.layer_code = default_plate_code(self.layer)
        if self.layer_code is not None:
            from .sensor_model import ForkContentGate
            self.layer_gate = ForkContentGate(self.layer_code, expected_category="shelf")
        from .actuator import A04Actuator
        if actuator is not None:
            self.actuator = actuator
        else:
            # C 侧按 A04Structure（A Rev.2）覆盖 B5 执行器的 Fork_X 行程/限速/限位与
            # Lift_Y 限速/加速度，避免 B 侧参数漂移导致钳位、误报限位故障或时长口径不一致
            import copy
            from .actuator import a04_actuator_spec
            cfg = copy.deepcopy(a04_actuator_spec())
            lift_cfg = cfg["lift"]
            lift_cfg["travel_mm"] = [float(self.spec.lift_min_mm), float(self.spec.lift_max_mm)]
            lift_cfg["max_speed_mps"] = float(self.spec.lift_speed_mps)
            lift_cfg["max_accel_mps2"] = float(self.spec.lift_accel_mps2)
            fork_cfg = cfg["fork"]
            fork_cfg["doc_travel_mm"] = [0.0, float(self.spec.fork_stroke_mm)]
            fork_cfg["travel_mm"] = [0.0, float(self.spec.fork_stroke_mm)]
            fork_cfg["max_speed_mps"] = float(self.spec.fork_speed_mps)
            fork_cfg["max_accel_mps2"] = float(self.spec.fork_accel_mps2)
            fork_cfg["limit_switch_extended_mm"] = float(self.spec.fork_stroke_mm)
            fork_cfg["speed_basis"] = "A Rev.2 Motion：Fork_X 峰值 335 mm/s（两级 390+280 同时动作）"
            fork_cfg["accel_basis"] = "A Rev.2 梯形曲线：峰值 0.335 m/s、加减速 0.335 m/s²，670 mm 恰 3.0 s"
            self.actuator = A04Actuator(config=cfg)

    @property
    def phases(self) -> tuple:
        return A04_RETRIEVE_PHASES if self.mode == "retrieve" else A04_PHASES

    @property
    def target_lift_scan_mm(self) -> float:
        return lift_to_scan_mm(self.layer, self.spec)

    @property
    def target_lift_release_mm(self) -> float:
        return lift_to_release_mm(self.layer, self.spec)

    @property
    def target_lift_clear_mm(self) -> float:
        """叉唇让位位（水平动叉位）：落箱位再降 14 mm，叉唇顶低于层板顶 2 mm。"""
        return lift_to_fork_clear_mm(self.layer, self.spec)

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
            carrying_tote=self.tote_on_fork,
        ), self.spec)
        return ok, reason, detail

    def _sync_actual_docking(self, pose):
        """把实际停靠位几何同步为门控输入（车位姿不变时只刷新一次，避免覆盖 ALIGN 残差）。"""
        if self.docking_auditor is None or pose is None:
            return
        if (self.actual_pose is not None
                and abs(pose.x_m - self.actual_pose[0]) <= 1e-6
                and abs(pose.y_m - self.actual_pose[1]) <= 1e-6
                and abs(pose.theta_rad - self.actual_pose[2]) <= 1e-6):
            return
        info = self.docking_auditor(pose)
        self.actual_docking = dict(info)
        self.actual_pose = (pose.x_m, pose.y_m, pose.theta_rad)
        self.face_distance_mm = float(info.get("face_distance_mm", 0.0))
        self.heading_error_deg = float(info.get("heading_error_deg", 0.0))
        self.lateral_error_mm = float(info.get("lateral_error_mm", 0.0))
        self.lateral_residual_mm = self.lateral_error_mm

    def docking_gate(self) -> tuple:
        """C3 货架对接门控：面距、正对、行程、门架高度、叉槽包络、LiDAR 净空。"""
        spec = self.spec
        geom = handoff_geometry_audit(spec)
        reasons, code = [], None

        def _fail(c, msg):
            nonlocal code
            if code is None:
                code = c
            reasons.append(msg)

        # 方案一：注入了 D 侧实际到位审计器时，以实际停靠位的几何判定为准
        if self.actual_docking is not None and not self.actual_docking.get("ok", False):
            _fail(self.actual_docking.get("reason_code") or "E_DOCK_ACTUAL",
                  f"实际到位几何不合格：{self.actual_docking.get('reason') or ''}")
        if abs(self.face_distance_mm - spec.docking_face_distance_mm) > spec.docking_distance_tol_mm:
            _fail("E_FACE_DIST", f"停靠面距 {self.face_distance_mm:.1f} mm "
                                 f"偏离 {spec.docking_face_distance_mm:.0f}±{spec.docking_distance_tol_mm:.0f} mm")
        if abs(self.heading_error_deg) > spec.docking_heading_tol_deg:
            _fail("E_HEADING", f"车头航向偏差 {self.heading_error_deg:.2f}° 超 {spec.docking_heading_tol_deg:.0f}°")
        for lift in (self.target_lift_scan_mm, self.target_lift_release_mm,
                     self.target_lift_clear_mm):
            if not (spec.lift_min_mm <= lift <= spec.lift_max_mm):
                _fail("E_LIFT_RANGE", f"{self.layer} 层行程 {lift:.1f} mm 超出 "
                                      f"[{spec.lift_min_mm}, {spec.lift_max_mm}] mm")
            if spec.top_cam_y_initial_mm + lift > spec.mast_height_mm:
                _fail("E_MAST_HEIGHT", f"lift={lift:.1f} mm 时顶部相机超出门架")
        if not (geom["slot_clear"] and geom["tote_inside_shelf"] and geom["support_ok"]
                and geom["lip_clear_ok"]):
            _fail("E_SLOT_GEOM", "叉齿/叉槽/层板/叉唇让位包络不满足零碰撞或支承要求")
        if self.last_lidar is not None and not self.last_lidar["lidar_clear"]:
            _fail("E_LIDAR", "LiDAR 前向扇区近距遮挡")
        ok = not reasons
        detail = {
            "ok": ok,
            "reason_code": code,
            "reason": "；".join(reasons) if reasons else "C3 货架对接门控通过",
            "face_distance_mm": round(self.face_distance_mm, 2),
            "heading_error_deg": round(self.heading_error_deg, 3),
            "docking_source": "actual_pose" if self.actual_docking is not None else "nominal",
            "actual": self.actual_docking,
            "geom": geom,
        }
        self.docking_detail = detail
        return ok, detail["reason"], detail

    def _record(self, phase, ok, reason, detail=None, reason_code=None):
        if not ok and reason_code is None:
            reason_code = "E_HANDOFF"
        self.gates[phase] = bool(ok)
        if not ok:
            self.reason_code = reason_code
            self.last_failed_phase = phase
            self.failures.append({"phase": phase, "reason": reason,
                                  "reason_code": reason_code})
            self.recovery_log.append(
                self.recovery.plan(reason_code, phase, detail, record=False).to_dict())
        self.timeline.append({"phase": phase, "ok": bool(ok),
                              "reason": reason, "reason_code": reason_code,
                              "lift_mm": round(self.lift_mm, 3),
                              "fork_mm": round(self.fork_extended_mm, 1),
                              "tote_on_fork": self.tote_on_fork,
                              "tote_on_shelf": self.tote_on_shelf,
                              "detail": detail or {}})
        return bool(ok), reason, detail or {}

    # ---- B5 执行器接线：相位动作用限幅模型走完行程，极限/急停/抱闸状态进证据 ----
    def _actuator_step(self, axis: str, target_mm: float, gate_open: bool = None):
        """驱动单轴到位，返回 (到位标志, 证据字典)；急停/越界/门控拒绝会如实返回 false。"""
        dt = float(self.spec.dt_s)
        steps, total, peak, last = 0, 0.0, 0.0, None
        while steps < 6000:
            if axis == "lift":
                last = self.actuator.command_lift(target_mm, dt)
            else:
                last = self.actuator.command_fork(target_mm, dt, gate_open=gate_open)
            steps += 1
            total += dt
            if not last["applied"]:
                break
            peak = max(peak, abs(float(last["velocity_mps"])))
            here = last["lift_mm"] if axis == "lift" else last["fork_mm"]
            if abs(here - float(target_mm)) <= 1e-6 and abs(float(last["velocity_mps"])) <= 1e-9:
                break
        here = last["lift_mm"] if axis == "lift" else last["fork_mm"]
        reached = bool(last["applied"] and abs(here - float(target_mm)) <= 1e-6)
        info = {
            "axis": "Lift_Y" if axis == "lift" else "Fork_X",
            "target_mm": round(float(target_mm), 4),
            "reached": reached,
            "applied": bool(last["applied"]),
            "rejected_reason": last["rejected_reason"],
            "steps": steps,
            "duration_s": round(total, 3),
            "peak_speed_mps": round(peak, 4),
            "limit_switches": dict(last["limit_switches"]),
            "fork_stage_positions_mm": last.get("fork_stage_positions_mm"),
            "fork_stage_limit_switches": last.get("fork_stage_limit_switches"),
            "faults": list(self.actuator.faults),
            "estop": bool(last["estop"]),
            "anti_fall_brake": bool(last["anti_fall_brake"]),
        }
        return reached, info

    def _drive_lift(self, target_mm: float):
        reached, info = self._actuator_step("lift", target_mm)
        if info["applied"]:
            self.lift_mm = float(self.actuator.lift_mm)
        return reached, info

    def _drive_fork(self, target_mm: float, gate_open: bool):
        reached, info = self._actuator_step("fork", target_mm, gate_open=gate_open)
        if info["applied"]:
            self.fork_extended_mm = float(self.actuator.fork_mm)
        return reached, info

    def _check_cargo_identity(self):
        """IDENTIFY：朝内货物相机读 AGV-BIN-*（cargo，货叉 0 mm），返回校验结果或 None。"""
        if self.camera_feed is None:
            return None
        from .sensor_model import verify_cargo_identity
        frame = self.camera_feed("inward_cargo_camera",
                                 {"fork_x_mm": self.fork_extended_mm, "layer": self.layer})
        if frame is None:
            return {"ok": False, "reason": "image_unavailable", "expected_code": self.expected_qr,
                    "expected_category": "cargo", "camera": "inward_cargo_camera"}
        res = verify_cargo_identity(frame, self.expected_qr,
                                    fork_x_mm=self.fork_extended_mm)
        self.cargo_check = res
        return res

    def _check_layer_plate(self):
        """FORK 前：下层相机读层口牌 RACK-<排><组>-L<层>（shelf，非投递目标）。

        C 侧放箱与取箱的 RAISE 均停在扫码位 H−470（取箱在 FORK 内先降 34 mm 到叉唇
        让位位 H−504 再伸叉），因此两种模式统一按 H−470 ±5 mm 做内容+位置校验。
        """
        if self.layer_gate is None:
            return None
        if self.camera_feed is None:
            res = {"ok": False, "reason": "image_unavailable", "allow_fork": False,
                   "expected_code": self.layer_code, "expected_category": "shelf",
                   "camera": "lower_layer_camera", "failures": self.layer_gate.failures,
                   "safe_stop_required": False}
            self.layer_check = res
            return res
        frame = self.camera_feed("lower_layer_camera",
                                 {"layer": self.layer, "lift_mm": self.lift_mm})
        if frame is None:
            res = {"ok": False, "reason": "image_unavailable", "allow_fork": False,
                   "expected_code": self.layer_code, "expected_category": "shelf",
                   "camera": "lower_layer_camera", "failures": self.layer_gate.failures,
                   "safe_stop_required": False}
        else:
            # 放箱/取箱均在扫码位 H−470 校验层口牌位置（取箱的 H−504 让位位在 FORK 内才到达）
            res = self.layer_gate.evaluate(frame, layer=self.layer, lift_mm=self.lift_mm)
            res["scan_position_checked"] = bool(res.get("position_checked"))
            res["scan_position_note"] = ("放箱/取箱均在扫码位 H−470（±5 mm）校验层口牌位置；"
                                         "取箱在 FORK 内由 H−470 降 34 mm 至叉唇让位位 H−504 后再伸叉")
        if res.get("safe_stop_required"):
            self.safe_stop_required = True
            self.actuator.set_estop(True)   # B5：连续校验失败 ≥3 次 → 急停并防坠抱闸
        self.layer_check = res
        return res

    def step(self, phase: str, pose=None, ped_poses=None):
        """执行单个 A04 相位，返回 (ok, reason, detail)。"""
        p = str(phase).upper()
        spec = self.spec
        self._sync_actual_docking(pose)
        if p == "RAISE":
            # 放箱与取箱都先停在扫码/伸叉位 lift_scan=H−470，保证层口码位置可校验
            target = self.target_lift_scan_mm
            ok = (spec.lift_min_mm <= target <= spec.lift_max_mm
                  and spec.top_cam_y_initial_mm + target <= spec.mast_height_mm)
            act = None
            if ok:
                reached, act = self._drive_lift(target)
                ok = bool(reached)
            detail = {
                "mode": self.mode,
                "layer": self.layer,
                "layer_height_mm": layer_height_mm(self.layer, spec),
                "target_lift_mm": round(target, 3),
                "lift_kind": "scan",
                "duration_s": round(lift_duration_s(target, spec), 3),
                "lower_camera_y_mm": round(spec.lower_cam_y_initial_mm + self.lift_mm, 1),
                "fork_under_y_mm": round(spec.fork_under_initial_mm + self.lift_mm, 1),
                "tote_bottom_y_mm": round(spec.tote_bottom_initial_mm + self.lift_mm, 1),
                "top_camera_y_mm": round(spec.top_cam_y_initial_mm + self.lift_mm, 1),
                "actuator": act,
            }
            if ok:
                reason = "托台升至目标层扫码/伸叉位（lift_scan=H−470）"
            elif not (spec.lift_min_mm <= target <= spec.lift_max_mm
                      and spec.top_cam_y_initial_mm + target <= spec.mast_height_mm):
                reason = "托台举升超程或顶部相机超门架"
            else:
                reason = "托台举升执行器拒绝（超程/急停/卡滞）"
            code = None if ok else ("E_LIFT_RANGE" if not (
                spec.lift_min_mm <= target <= spec.lift_max_mm) else "E_ACTUATOR")
            return self._record(p, ok, reason, detail, code)

        if p == "IDENTIFY":
            dock_ok, dock_reason, dock_detail = self.docking_gate()
            cargo_res = self._check_cargo_identity()
            cargo_ok = True if cargo_res is None else bool(cargo_res.get("ok"))
            scan_ok = abs(self.lift_mm - self.target_lift_scan_mm) <= 1e-6
            self.scan_position_checked = bool(scan_ok)
            self.position_checked = bool(scan_ok)
            ok = bool(self.expected_qr) and cargo_ok and dock_ok and scan_ok
            if not self.expected_qr:
                code = "E_QR"
                reason = "缺少到站目标货物码 expected_qr（AGV-BIN-*）"
            elif not scan_ok:
                code = "E_SCAN_POS"
                reason = (f"识码时托台 lift={self.lift_mm:.1f} mm 不在扫码位 "
                          f"{self.target_lift_scan_mm:.1f} mm，无法校验层口码位置")
            elif not cargo_ok:
                code = "E_QR"
                reason = (f"朝内货物相机校验未通过：{cargo_res.get('reason')}"
                          f"（期望 {self.expected_qr} / cargo）")
            elif not dock_ok:
                code = dock_detail["reason_code"]
                reason = f"识码通过但对接门控拒绝：{dock_reason}"
            else:
                code = None
                reason = "到站货物码内容与扫码位位置校验通过且 C3 对接门控放行"
                if cargo_res is not None:
                    reason = "朝内货物相机货物码校验通过、扫码位位置校验通过且 C3 对接门控放行"
            detail = {
                "expected_qr": self.expected_qr,
                "policy": ("success && content==expected_qr && category=='cargo'（朝内货物相机，"
                           "货叉 0 mm）" if self.camera_feed is not None
                           else "success && content == expected_qr（expected_category='cargo'），错码重试 ≤3"),
                "camera_feed": "configured" if self.camera_feed is not None else "not_configured",
                "cargo_identity": cargo_res,
                "scan_position_mm": round(self.target_lift_scan_mm, 3),
                "current_lift_mm": round(self.lift_mm, 3),
                "scan_position_checked": self.scan_position_checked,
                "position_checked": self.position_checked,
                "docking": dock_detail,
            }
            return self._record(p, ok, reason, detail, code)

        if p == "ALIGN":
            err = abs(self.lateral_error_mm)
            within_max = err <= spec.lateral_max_error_mm
            align = lateral_align_solve(self.lateral_error_mm, spec)
            self.lateral_iterations = align["iterations"]
            self.lateral_trace_mm = list(align["trace_mm"])
            self.lateral_converged = bool(align["converged"])
            if within_max:
                self.lateral_residual_mm = align["residual_error_mm"]
                if abs(self.lateral_residual_mm) <= spec.lateral_tolerance_mm:
                    self.lateral_residual_mm = 0.0
            vy = max(-spec.max_lateral_speed_mps,
                     min(spec.max_lateral_speed_mps,
                         spec.lateral_gain * self.lateral_error_mm / 1000.0))
            wheels = track_result_to_mecanum(0.0, 0.0, spec, lateral_mps=vy)
            detail = {
                "initial_error_mm": round(self.lateral_error_mm, 3),
                "slot_offset_mm": round(self.slot_offset_mm, 3),
                "residual_error_mm": round(self.lateral_residual_mm, 4),
                "tolerance_mm": spec.lateral_tolerance_mm,
                "max_error_mm": spec.lateral_max_error_mm,
                "decay": spec.lateral_decay,
                "iterations": self.lateral_iterations,
                "max_iterations": spec.lateral_max_iterations,
                "trace_mm": self.lateral_trace_mm,
                "converged": self.lateral_converged,
                "lateral_speed_mps": round(vy, 4),
                "mecanum_wheels_mps": {k: round(v, 4) for k, v in wheels.items()},
            }
            ok = within_max and self.lateral_converged and (
                abs(self.lateral_residual_mm) <= spec.lateral_tolerance_mm)
            reason = ("麦轮横移精对准达标（≤±3 mm）" if ok
                      else ("初始横偏超允许上限 ±100 mm，禁止伸叉" if not within_max
                            else "叉槽横向对准迭代未收敛，禁止伸叉"))
            return self._record(p, ok, reason, detail, "E_LATERAL" if not ok else None)

        if p == "FORK":
            geom = handoff_geometry_audit(spec)
            lift_before = self.lift_mm
            layer_res = self._check_layer_plate()   # B4：先读层口牌 RACK-*（shelf）再决定是否伸叉
            layer_ok = True if layer_res is None else bool(layer_res.get("ok"))
            base_ok = (abs(self.lateral_residual_mm) <= spec.lateral_tolerance_mm
                       and (self.last_lidar is None or self.last_lidar["lidar_clear"])
                       and geom["slot_clear"] and geom["tote_inside_shelf"]
                       and (self.docking_detail is None or self.docking_detail["ok"]))
            ok = bool(base_ok and layer_ok)
            act = None
            if ok and self.mode == "retrieve":
                # 取箱：伸叉前由扫码位 H−470 降 34 mm 到叉唇让位位 H−504（叉唇顶低于层板顶 2 mm），
                # 空叉才能从料箱底（H）下方通过；叉仍收拢在架外，不碰料箱
                reached, act = self._drive_lift(self.target_lift_clear_mm)
                ok = bool(reached)
            if ok:
                reached, act = self._drive_fork(spec.fork_stroke_mm, gate_open=True)
                ok = bool(reached)
            if not ok:
                # 门控拒绝时执行器保持不伸叉；记录 gate_open=False 状态（B4→B5 联动）
                self.actuator.command_fork(self.actuator.fork_mm, float(spec.dt_s), gate_open=False)
                self.fork_extended_mm = float(self.actuator.fork_mm)
            if ok and self.mode == "deposit":
                self.tote_on_fork = True
            detail = {
                "stroke_mm": spec.fork_stroke_mm,
                "stage1_mm": spec.fork_stage1_mm,
                "stage2_mm": spec.fork_stage2_mm,
                "speed_mps": spec.fork_speed_mps,
                "duration_s": round(fork_duration_s(spec.fork_stroke_mm, spec), 3),
                "lift_before_fork_mm": round(lift_before, 3),
                "fork_lift_mm": round(self.lift_mm, 3),
                "approach_lower_mm": round(lift_before - self.lift_mm, 3) if self.mode == "retrieve" else 0.0,
                "fork_lift_kind": "slot_clear_insert" if self.mode == "retrieve" else "scan",
                "fork_under_y_mm": round(spec.fork_under_initial_mm + self.lift_mm, 1),
                "tote_bottom_y_mm": round(spec.tote_bottom_initial_mm + self.lift_mm, 1),
                "lip_top_y_mm": round(geom["fork_lip_top_initial_mm"] + self.lift_mm, 1),
                "lip_top_above_shelf_mm": round(geom["fork_lip_top_initial_mm"] + self.lift_mm
                                                - layer_height_mm(self.layer, spec), 1),
                "tote_on_fork": self.tote_on_fork,
                "slot_clear": geom["slot_clear"],
                "single_side_margin_mm": geom["single_side_margin_mm"],
                "layer_code": self.layer_code,
                "layer_code_check": layer_res,
                "actuator": act,
            }
            if ok:
                reason = (f"货叉前伸 {spec.fork_stroke_mm:.0f} mm 到位"
                          "（放箱载料箱 / 取箱降至让位位后空叉入槽）")
                code = None
            elif not layer_ok:
                reason = (f"层口码校验未通过（期望 {self.layer_code} / shelf，"
                          f"实际 {layer_res.get('reason')}），拒绝伸叉")
                code = "E_LAYER_CODE"
            elif not base_ok:
                if self.last_lidar is not None and not self.last_lidar["lidar_clear"]:
                    reason, code = "横移未对准、LiDAR 遮挡或叉槽包络不满足，拒绝伸叉", "E_LIDAR"
                elif abs(self.lateral_residual_mm) > spec.lateral_tolerance_mm:
                    reason, code = "横移未对准、LiDAR 遮挡或叉槽包络不满足，拒绝伸叉", "E_LATERAL"
                else:
                    reason, code = "横移未对准、LiDAR 遮挡或叉槽包络不满足，拒绝伸叉", "E_SLOT_GEOM"
            elif self.mode == "retrieve" and abs(self.lift_mm - self.target_lift_clear_mm) > 1e-6:
                reason, code = "取箱伸叉前降至叉唇让位位 H−504 失败（执行器未到位）", "E_ACTUATOR"
            else:
                reason, code = "伸叉执行器未到位（门控已放行但未到行程）", "E_ACTUATOR"
            return self._record(p, ok, reason, detail, code)

        if p == "LOWER":
            ok = (self.mode == "deposit"
                  and abs(self.fork_extended_mm - spec.fork_stroke_mm) <= 1e-6
                  and self.tote_on_fork)
            act = None
            if ok:
                reached, act = self._drive_lift(self.target_lift_release_mm)
                ok = bool(reached)
            if ok:
                self.tote_on_shelf = True
                self.tote_on_fork = False   # 料箱底落到 H，空叉脱开
            detail = {
                "mode": self.mode,
                "drop_mm": spec.drop_clearance_mm,
                "lift_mm": round(self.lift_mm, 3),
                "tote_bottom_y_mm": round(spec.tote_bottom_initial_mm + self.lift_mm, 1),
                "layer_height_mm": layer_height_mm(self.layer, spec),
                "lip_top_above_shelf_mm": round(handoff_geometry_audit(spec)["fork_lip_top_initial_mm"]
                                                + self.lift_mm - layer_height_mm(self.layer, spec), 1),
                "tote_on_shelf": self.tote_on_shelf,
                "tote_on_fork": self.tote_on_fork,
                "actuator": act,
            }
            return self._record(p, ok,
                                "下降 20 mm 落箱，料箱留在层板、空叉脱开" if ok
                                else "落箱前置门控失败（未伸叉到位或未载箱）",
                                detail, "E_HANDOFF" if not ok else None)

        if p == "PICKUP":
            ok = (self.mode == "retrieve"
                  and abs(self.fork_extended_mm - spec.fork_stroke_mm) <= 1e-6
                  and abs(self.lift_mm - self.target_lift_clear_mm) <= 1e-6
                  and not self.tote_on_fork)
            lift_before = self.lift_mm
            act = None
            rise_mm = (spec.drop_clearance_mm + spec.fork_lip_height_mm
                       + spec.fork_lip_clear_margin_mm)
            if ok:
                # 取箱：由让位位 H−504 升 34 mm 到托举/伸叉位 H−470——
                # 前 14 mm 走完叉唇/叉齿与层板顶的让位间隙，后 20 mm 托起料箱
                reached, act = self._drive_lift(self.target_lift_scan_mm)
                ok = bool(reached)
            if ok:
                self.tote_on_fork = True
                self.tote_on_shelf = False
            detail = {
                "mode": self.mode,
                "lift_rise_mm": round(rise_mm, 3),
                "lift_before_mm": round(lift_before, 3),
                "lift_mm": round(self.lift_mm, 3),
                "actual_rise_mm": round(self.lift_mm - lift_before, 3),
                "tote_pickup_lift_mm": spec.drop_clearance_mm,
                "tote_on_fork": self.tote_on_fork,
                "tote_on_shelf": self.tote_on_shelf,
                "actuator": act,
            }
            return self._record(p, ok,
                                "升 34 mm（14 mm 让位间隙 + 20 mm 托起料箱），准备收叉" if ok
                                else "取箱前置门控失败（空叉未入槽、未在让位位或已载箱）",
                                detail, "E_HANDOFF" if not ok else None)

        if p == "RETRACT":
            if self.mode == "deposit":
                ok = (not self.tote_on_fork and self.tote_on_shelf
                      and abs(self.lift_mm - self.target_lift_release_mm) <= 1e-6)
                reason = ("先降 14 mm 至叉唇让位位 H−504（叉唇顶低于层板顶 2 mm），"
                          "空叉沿叉槽收回 670 mm（两级 390+280）至 0 mm，料箱留在层板" if ok
                          else "禁止带箱收叉、落箱未完成或未在落箱位，拒绝收叉")
            else:
                ok = bool(self.tote_on_fork)
                reason = "已托起料箱，载箱收叉至 0 mm" if ok else "取箱未托起料箱，拒绝收叉"
            lift_before_retract = self.lift_mm
            act = None
            if ok and self.mode == "deposit":
                # 叉唇高出叉齿顶 12 mm：落箱位叉唇顶仍在层板顶上方 12 mm，
                # 先降到让位位 H−504 把叉唇/叉齿脱离料箱底，空叉才能平移收回
                reached, act = self._drive_lift(self.target_lift_clear_mm)
                ok = bool(reached)
            if ok:
                reached, act = self._drive_fork(0.0, gate_open=True)   # 收叉方向不受 gate_open 限制
                ok = bool(reached)
            geom = handoff_geometry_audit(spec)
            detail = {"fork_extended_mm": self.fork_extended_mm,
                      "stroke_mm": spec.fork_stroke_mm,
                      "stage1_mm": spec.fork_stage1_mm,
                      "stage2_mm": spec.fork_stage2_mm,
                      "speed_mps": spec.fork_speed_mps,
                      "duration_s": round(fork_duration_s(spec.fork_stroke_mm, spec), 3),
                      "lift_before_retract_mm": round(lift_before_retract, 3),
                      "retract_lift_mm": round(self.lift_mm, 3),
                      "lip_top_above_shelf_mm": round(
                          geom["fork_lip_top_initial_mm"] + self.lift_mm
                          - layer_height_mm(self.layer, spec), 1),
                      "tote_on_fork": self.tote_on_fork,
                      "tote_on_shelf": self.tote_on_shelf,
                      "actuator": act}
            return self._record(p, ok, reason, detail, "E_HANDOFF" if not ok else None)

        if p == "RESET":
            ok = (abs(self.fork_extended_mm) <= 1e-6
                  and (self.last_lidar is None or self.last_lidar["lidar_clear"])
                  and (self.tote_on_shelf if self.mode == "deposit" else self.tote_on_fork))
            # 以控制器当前位置为实际托台位置（允许外部注入卡滞），再由执行器限幅回 STOW
            self.actuator.lift_mm = float(self.lift_mm)
            self.actuator.fork_mm = float(self.fork_extended_mm)
            act = None
            if ok and not self.actuator.estop:
                reached, act = self._drive_lift(0.0)
                ok = bool(reached)
            elif ok:
                # 急停已锁：先回 STOW 才允许复位急停（B5 estop 恢复规则），本次不再驱动
                self.lift_mm = float(self.actuator.lift_mm)
                ok = False
            else:
                self.lift_mm = 0.0
            stow_ok, _, stow_detail = check_a04_stow(A04StowState(
                fork_extended_mm=self.fork_extended_mm, lift_mm=self.lift_mm,
                lidar_clear=(self.last_lidar is None or self.last_lidar["lidar_clear"]),
                carrying_tote=self.tote_on_fork,
            ), spec)
            ok = ok and stow_ok
            detail = {"lift_mm": self.lift_mm, "fork_extended_mm": self.fork_extended_mm,
                      "stow": stow_detail, "tote_on_fork": self.tote_on_fork,
                      "tote_on_shelf": self.tote_on_shelf,
                      "actuator": act,
                      "estop_recover": (self.actuator.reset_estop()
                                        if self.actuator.estop and self.actuator.stowed
                                        else None)}
            return self._record(p, ok,
                                "复位回 STOW（货叉 0、托台行驶位），交接闭环成立" if ok
                                else "复位未回到 STOW 或交接状态不合法，禁止恢复行驶",
                                detail, "E_STOW" if not ok else None)

        raise ValueError(f"未知 A04 相位：{phase}")

    def recover(self, reason_code: str = None, phase: str = None,
                pose=None, ped_poses=None, grid=None, inflated=None) -> dict:
        """C5 故障应急处置入口：按原因码分级处置并给出是否允许重试相位/恢复行驶。

        由 ``run_mission(fault_recovery=True)`` 或上层显式调用；不改写既有门控判定
        与 timeline，处置过程单独记入 ``recovery_history``。
        """
        code = reason_code or self.reason_code
        last_fail = next((f for f in reversed(self.failures)
                          if f.get("reason_code") == code), None)
        detail = (last_fail or {}).get("detail")
        if detail is None and self.timeline and not self.timeline[-1].get("ok"):
            detail = self.timeline[-1].get("detail")
        decision = self.recovery.plan(code, phase or self.last_failed_phase, detail)
        execution = self.recovery.execute(self, decision, pose=pose,
                                          ped_poses=ped_poses, grid=grid,
                                          inflated=inflated)
        resume_ok, resume_reason, resume_detail = self.recovery.can_resume(self)
        record = {
            "decision": decision.to_dict(),
            "execution": execution,
            "retry_phase": execution.get("retry_phase", ""),
            "resume": {"ok": resume_ok, "reason": resume_reason, "detail": resume_detail},
        }
        self.recovery_history.append(record)
        return record

    def audit(self) -> dict:
        """汇总 A04 交接相位门控、对接/交接状态与能力边界。"""
        half_diag = math.hypot(self.spec.stowed_length_mm, self.spec.stowed_width_mm) / 2.0
        geom = handoff_geometry_audit(self.spec)
        handoff_ok = (self.tote_on_shelf if self.mode == "deposit" else self.tote_on_fork)
        return {
            "robot": "AGV-A04",
            "source": "A04货架分层存取_分工改动清单.docx §0.3/§0.4/C1–C5 + A_Cainiao_AGV/parameters_tote.json (A Rev.2)",
            "mode": self.mode,
            "phases": list(self.phases),
            "layer": self.layer,
            "target_lift_mm": round(self.target_lift_scan_mm, 3),
            "target_lift_scan_mm": round(self.target_lift_scan_mm, 3),
            "target_lift_release_mm": round(self.target_lift_release_mm, 3),
            "target_lift_clear_mm": round(self.target_lift_clear_mm, 3),
            "lift_range_mm": [self.spec.lift_min_mm, self.spec.lift_max_mm],
            "fork_stroke_mm": self.spec.fork_stroke_mm,
            "stage1_mm": self.spec.fork_stage1_mm,
            "stage2_mm": self.spec.fork_stage2_mm,
            "fork_speed_mps": self.spec.fork_speed_mps,
            "fork_duration_s": round(fork_duration_s(self.spec.fork_stroke_mm, self.spec), 3),
            "docking_heading_tol_deg": self.spec.docking_heading_tol_deg,
            "docking": self.docking_detail,
            "actual_docking": self.actual_docking,
            "position_checked": bool(self.position_checked),
            "scan_position_checked": bool(self.scan_position_checked),
            "handoff": {
                "mode": self.mode,
                "layer": self.layer,
                "drop_clearance_mm": self.spec.drop_clearance_mm,
                "fork_clear_drop_mm": round(self.spec.fork_lip_height_mm
                                            + self.spec.fork_lip_clear_margin_mm, 3),
                "lip_clear_margin_mm": self.spec.fork_lip_clear_margin_mm,
                "tote_on_fork": self.tote_on_fork,
                "tote_on_shelf": self.tote_on_shelf,
                "handoff_ok": bool(handoff_ok),
                "geometry": geom,
                "criteria": [
                    "车停在距货架面 500 mm 且车头正对货架的合规对接格",
                    "伸叉前目标格口码内容校验通过",
                    "料箱完整落在目标层层板、叉齿与层板/叉槽零碰撞",
                    "空叉收回后料箱留在层板上，取箱逆过程可复现",
                ],
            },
            "gates": dict(self.gates),
            "all_gates_pass": all(self.gates.get(p, False) for p in self.phases)
                              and bool(handoff_ok),
            "reason_code": self.reason_code,
            "timeline": list(self.timeline),
            "failures": list(self.failures),
            "fault_recovery": {
                "version": self.recovery.VERSION,
                "planned_actions": list(self.recovery_log),
                "executions": list(self.recovery_history),
                "can_resume": self.recovery.can_resume(self)[:2],
                "attempts": dict(self.recovery.attempts),
            },
            "lateral_tolerance_mm": self.spec.lateral_tolerance_mm,
            "lateral_max_error_mm": self.spec.lateral_max_error_mm,
            "lateral_iterations": self.lateral_iterations,
            "lateral_trace_mm": list(self.lateral_trace_mm),
            "lateral_residual_mm": round(self.lateral_residual_mm, 4),
            "docking_distance_tol_mm": self.spec.docking_distance_tol_mm,
            "slot_length_mm": self.spec.slot_length_mm,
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
            "code_gate": {
                "gate_enabled": bool(self.camera_feed is not None or self.layer_gate is not None),
                "camera_feed": ("configured" if self.camera_feed is not None else "not_configured"),
                "cargo_target_code": self.expected_qr,
                "cargo_check": self.cargo_check,
                "layer_plate_code": self.layer_code,
                "layer_check": self.layer_check,
                "safe_stop_required": bool(self.safe_stop_required),
                "policy": ("IDENTIFY 用朝内货物相机校验货物码 AGV-BIN-*（cargo，等于 D 订单 target_qr）；"
                           "FORK 前用下层相机校验层口牌 RACK-<排><组>-L<层>（shelf，仅对准与伸叉前校验，不作投递目标）"),
            },
            "actuator": self.actuator.status(),
            "boundaries": [
                "C 侧按清单与 A Rev.2 参数实现放箱/取箱交接时序与解析门控；"
                "A 侧 Rev.2 已给料箱解耦、层板叉槽与 Motion 参数，D 侧需同步 Rev.2 参数重跑 30 单",
                "无质量/质心、门架屈曲、货叉挠度、防坠制动与整机倾覆校核",
                "相机帧与识别率为 B 侧投影仿真口径（data/b_sensor_spec.json:a04、data/qr_dataset_a04），非实物相机实测",
                "软件门控与解析包络校核不等于实物交接验证或安全认证",
            ],
        }


if __name__ == "__main__":
    """PyCharm 直接运行：A04 改后几何、逐层行程、放箱/取箱交接门控与 LiDAR 自检。"""
    from .contracts import cell_to_pose
    from .d_a03_planning import GOAL, START, load_world_map
    from .map_model import map_inflate

    grid, _ = load_world_map()
    audit = inflation_audit(grid, A04_SPEC, START, GOAL)
    assert audit["geometry_covered"] and audit["reachable"], "A04 R=2 覆盖或可达性不成立"
    print(f"A04 收拢 {audit['stowed_mm']} mm，半对角线 {audit['half_diagonal_mm']} mm，"
          f"R={audit['inflation_radius_cells']}（{audit['radius_m']} m）覆盖={audit['geometry_covered']}，"
          f"A*={audit['astar_steps']} 步")

    g0 = handoff_geometry_audit(A04_SPEC)
    assert g0["lip_top_above_shelf_at_release_mm"] == 12.0
    assert g0["lip_top_above_shelf_at_clear_mm"] == -2.0
    assert g0["fork_clear_drop_mm"] == 14.0 and g0["lip_clear_ok"]
    for layer in A04_SPEC.layers:
        scan = lift_to_scan_mm(layer)
        release = lift_to_release_mm(layer)
        clear = lift_to_fork_clear_mm(layer)
        print(f"  {layer}: H={layer_height_mm(layer):.0f} mm -> 扫码/伸叉 lift={scan:.0f} mm, "
              f"落箱 lift={release:.0f} mm, 叉唇让位 lift={clear:.0f} mm, 举升 {lift_duration_s(scan):.2f} s")
    assert lift_to_scan_mm("L6") == 1330.0 and lift_to_release_mm("L6") == 1310.0
    assert lift_to_fork_clear_mm("L6") == 1296.0
    assert lift_to_scan_mm("L1") == -170.0 and lift_to_release_mm("L1") == -190.0
    assert lift_to_fork_clear_mm("L1") == -204.0 and A04_SPEC.lift_min_mm == -210.0
    assert A04_SPEC.slot_length_mm == 500.0 and A04_SPEC.shelf_depth_mm == 500.0
    assert A04_SPEC.docking_distance_tol_mm == 80.0
    assert A04_SPEC.docking_heading_tol_deg == 3.0
    assert A04_SPEC.lateral_max_error_mm == 100.0
    assert A04_SPEC.fork_stroke_mm == 670.0
    assert A04_SPEC.fork_stage1_mm + A04_SPEC.fork_stage2_mm == A04_SPEC.fork_stroke_mm
    assert A04_SPEC.fork_penetration_mm == 390.0 and A04_SPEC.tote_penetration_mm == 102.0
    assert A04_SPEC.stowed_length_mm == 672.0 and A04_SPEC.extended_length_mm == 1010.0
    assert abs(audit["half_diagonal_mm"] - 395.70) < 0.01
    assert abs(fork_duration_s() - 3.0) < 1e-6
    assert abs(A04_SPEC.fork_speed_mps - 0.335) < 1e-9
    assert abs(A04_SPEC.fork_accel_mps2 - 0.335) < 1e-9
    assert abs(A04_SPEC.lift_speed_mps - 0.3305) < 1e-9
    assert abs(A04_SPEC.lift_accel_mps2 - 0.50) < 1e-9
    assert abs(lift_duration_s(1330.0) - (1.330 / 0.3305 + 0.3305 / 0.50)) < 1e-6
    assert A04_SPEC.shelf_support_mm == 126.0
    assert A04_SPEC.shelf_depth_mm == 500.0 and A04_SPEC.slot_length_mm == 500.0
    assert A04_SPEC.docking_heading_tol_deg == 3.0
    print(f"Fork_X 0..{A04_SPEC.fork_stroke_mm:.0f} mm（390+280），"
          f"v={A04_SPEC.fork_speed_mps:.4f} m/s，全程 {fork_duration_s():.3f} s；"
          f"航向门控 ±{A04_SPEC.docking_heading_tol_deg:.0f}°")
    align = lateral_align_solve(100.0)
    assert align["converged"] and align["iterations"] == 2
    print(f"横移迭代 err×0.05^n：100 -> {align['trace_mm']}，{align['iterations']} 步收敛 ≤3 mm")

    inflated = map_inflate(grid, A04_SPEC.inflation_radius_cells)
    for mode, phases in (("deposit", A04_PHASES), ("retrieve", A04_RETRIEVE_PHASES)):
        ctrl = A04TaskController(layer="L6", expected_qr="AGV-BIN-001",
                                 lateral_error_mm=42.0, mode=mode)
        ctrl.lidar_feedback(grid, cell_to_pose(START, A04_SPEC.resolution_m),
                            inflated=inflated)
        for phase in phases:
            ok, reason, _ = ctrl.step(phase)
            print(f"  [{mode}] {phase}: {'PASS' if ok else 'FAIL'} - {reason}")
            assert ok, reason
        rep = ctrl.audit()
        assert rep["all_gates_pass"] and rep["handoff"]["handoff_ok"]
        assert ctrl.lateral_residual_mm == 0.0
        assert rep["scan_position_checked"] and rep["position_checked"]
        raise_ev = rep["timeline"][0]["detail"]
        assert raise_ev["target_lift_mm"] == rep["target_lift_scan_mm"]
        fork_ev = [t["detail"] for t in rep["timeline"] if t["phase"] == "FORK"][0]
        assert fork_ev["stage1_mm"] == 390.0 and fork_ev["stage2_mm"] == 280.0
        retract_ev = [t["detail"] for t in rep["timeline"] if t["phase"] == "RETRACT"][0]
        assert retract_ev["stage1_mm"] == 390.0 and retract_ev["stage2_mm"] == 280.0
        if mode == "retrieve":
            # 让位 14 引入后，retrieve 的 FORK 从扫码位 H−470 降 34 mm
            # （14 让位间隙 + 20 落箱间隙）停在叉唇让位位 H−504，
            # 不再是旧口径的 H−490 / 降 20 mm
            assert fork_ev["fork_lift_mm"] == rep["target_lift_clear_mm"]
            assert fork_ev["approach_lower_mm"] == (
                rep["target_lift_scan_mm"] - rep["target_lift_clear_mm"])
    assert check_a04_stow(A04StowState())[0]
    assert not check_a04_stow(A04StowState(fork_extended_mm=100.0))[0]
    print("AGV-A04 货架分层放箱/取箱交接控制层自检通过")
