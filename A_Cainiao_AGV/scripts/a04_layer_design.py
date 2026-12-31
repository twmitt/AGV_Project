# -*- coding: utf-8 -*-
"""AGV-A04-L（货架分层存取改造）A 侧唯一设计参数源。

本模块不依赖 SolidWorks/COM，供建模、Motion、绘图、核算和对外交接共用。
坐标：X 向前，Y 向上，Z 向右；长度 mm，时间 s，质量 kg。

设计状态：Rev.2（2026-12-31）。目标是在 ±75 mm 纵向停靠偏差内完成
L1–L6 层板的放箱/取箱运动学闭环。本文不是结构强度或动力学认证。
"""
from __future__ import annotations

from typing import Dict, Iterable, List, Sequence, Tuple

SCHEMA = "A04-LAYER-REV2-2026.12.31"

# ---------------------------------------------------------------------------
# 车辆与地图
# ---------------------------------------------------------------------------
ROBOT_ID = "AGV-A04-L"
ROBOT_NAME = "高料箱升降与两级伸缩货叉分层存取移动机器人（缩比教学版）"
BASE_LENGTH_MM = 640.0
BASE_WIDTH_MM = 418.0
MAST_HEIGHT_MM = 2136.0
MAST_GUIDE_TOP_Y_MM = 2120.0
CARRIAGE_DECK_TOP_Y_MM = 462.0
LIFT_MIN_MM = -200.0
LIFT_MAX_MM = 1340.0
RADIUS_M = 0.40
RADIUS_CELLS = 2
MAP_RESOLUTION_M = 0.20

# 新增固定式地面下视相机后，车辆静止外廓变为 -318..+352 (X)。
# 半对角线 sqrt(335^2 + 209^2)=394.9 mm < 400 mm，仍是 R=2。
GROUND_CAMERA_FRONT_X_MM = 352.0
OVERALL_X_MIN_MM = -318.0
OVERALL_X_MAX_MM = GROUND_CAMERA_FRONT_X_MM

# ---------------------------------------------------------------------------
# 层高、落箱余量和行程
# ---------------------------------------------------------------------------
LAYER_NAMES = ("L1", "L2", "L3", "L4", "L5", "L6")
LAYER_HEIGHTS_MM = (300.0, 600.0, 900.0, 1200.0, 1500.0, 1800.0)
TOTE_BOTTOM_INITIAL_Y_MM = 490.0
LOWER_DELTA_MM = 20.0
LIFT_DEFAULT_LAYER = "L3"


def raise_lift_mm(layer_height_mm: float) -> float:
    """伸叉前托台高度：料箱底 = H + 20。"""
    return float(layer_height_mm) + LOWER_DELTA_MM - TOTE_BOTTOM_INITIAL_Y_MM


def lower_lift_mm(layer_height_mm: float) -> float:
    """落箱后托台高度：料箱底 = H。"""
    return float(layer_height_mm) - TOTE_BOTTOM_INITIAL_Y_MM


def reset_lift_mm() -> float:
    return 0.0


# ---------------------------------------------------------------------------
# 货架与叉槽
# ---------------------------------------------------------------------------
SHELF_FRONT_X_MM = 500.0
SHELF_DEPTH_MM = 500.0
BOARD_THICKNESS_MM = 20.0
BOARD_WIDTH_MM = 340.0
BOARD_Z_MIN_MM = -BOARD_WIDTH_MM / 2.0
BOARD_Z_MAX_MM = BOARD_WIDTH_MM / 2.0
SHELF_HEIGHT_MM = 2000.0
SLOT_CENTER_Z_MM = 80.0
SLOT_WIDTH_MM = 34.0
SLOT_THROUGH = True
SLOT_LENGTH_MM = SHELF_DEPTH_MM                  # 贯通槽：等于层板深度 500
SLOT_Z_LEFT_INNER_MM = -SLOT_CENTER_Z_MM - SLOT_WIDTH_MM / 2.0   # -97
SLOT_Z_LEFT_OUTER_MM = -SLOT_CENTER_Z_MM + SLOT_WIDTH_MM / 2.0   # -63
SLOT_Z_RIGHT_INNER_MM = SLOT_CENTER_Z_MM - SLOT_WIDTH_MM / 2.0   # 63
SLOT_Z_RIGHT_OUTER_MM = SLOT_CENTER_Z_MM + SLOT_WIDTH_MM / 2.0   # 97
CODE_PLATE_CENTER_X_MM = 480.0
CODE_PLATE_CENTER_Z_MM = -147.0
CODE_PLATE_HALF_Y_MM = 25.0


def slot_solid_support_under_tote_mm() -> float:
    """料箱底宽 184 mm 中真正压在实体上的中间条宽度。

    槽中心 ±80、宽 34，中心实体条为 z=-63..+63；料箱底 z=-92..+92。
    因此支承是 126 mm，不是按“184-2*34=116”这种做法得到的值。
    """
    return (SLOT_Z_RIGHT_INNER_MM - SLOT_Z_LEFT_OUTER_MM)


# ---------------------------------------------------------------------------
# 两级伸缩货叉与解耦料箱
# ---------------------------------------------------------------------------
FORK_TOTAL_STROKE_MM = 670.0
FORK_STAGE1_STROKE_MM = 390.0
FORK_STAGE2_STROKE_MM = 280.0
FORK_TIP_LOCAL_X_MM = 220.0
FORK_CROSSBAR_BACK_X_MM = -310.0
FORK_CROSSBAR_FRONT_X_MM = -280.0
FORK_RAIL_Y_MM = 473.0
FORK_PRIMARY_RAIL_Z_MM = 112.0
FORK_SECONDARY_RAIL_Y_MM = 463.0
FORK_SECONDARY_RAIL_Z_MM = 80.0
FORK_CARGO_CAMERA_CENTER_MM = (-280.0, 537.0, 0.0)
FORK_CARGO_CAMERA_LENS_MM = (-263.0, 537.0, 0.0)

TOTE_LENGTH_MM = 276.0
TOTE_WIDTH_MM = 184.0
TOTE_HEIGHT_MM = 210.0
TOTE_X_MIN_MM = -68.0
TOTE_X_MAX_MM = 208.0
TOTE_BOTTOM_Y_MIN_MM = 490.0
TOTE_TOP_Y_MM = 700.0
TOTE_Z_MIN_MM = -92.0
TOTE_Z_MAX_MM = 92.0
TOTE_FRONT_FACE_X_MM = 208.0                 # 与叉唇内侧面 x=208 接触
TOTE_REAR_FACE_X_MM = -68.0
TOTE_FULL_EXT_X_MIN_MM = TOTE_X_MIN_MM + FORK_TOTAL_STROKE_MM   # 602
TOTE_FULL_EXT_X_MAX_MM = TOTE_X_MAX_MM + FORK_TOTAL_STROKE_MM   # 878

TINE_WIDTH_MM = 28.0
TINE_Z_CENTER_MM = 80.0
TINE_Z_MIN_MM = 66.0
TINE_Z_MAX_MM = 94.0
TINE_HEIGHT_MM = 12.0
TINE_LOCAL_X_MIN_MM = -310.0
TINE_LOCAL_X_MAX_MM = 220.0
FORK_LIP_LOCAL_X_MIN_MM = 208.0
FORK_LIP_LOCAL_X_MAX_MM = 220.0
FORK_LIP_Y_MIN_MM = 490.0
FORK_LIP_Y_MAX_MM = 502.0

DOCK_ERROR_MM = 75.0

# 相机：下层/顶部仍随托台，载货识别相机随叉，地面下视固定于车头
LOWER_CAMERA_MARKER_INITIAL_MM = (210.0, 486.0, -147.0)
TOP_CAMERA_MARKER_INITIAL_MM = (210.0, 776.0, -147.0)
GROUND_CAMERA_CENTER_MM = (338.0, 317.0, 0.0)
GROUND_CAMERA_LENS_MM = (338.0, 300.0, 0.0)
GROUND_CAMERA_WORKING_DISTANCE_M = 0.300


# ---------------------------------------------------------------------------
# 顺序运动时间轴
# ---------------------------------------------------------------------------
FPS = 10.0
DURATION_S = 14.0
PHASES: Tuple[Tuple[str, float, float, str], ...] = (
    ("RAISE", 0.0, 3.2, "升到目标层扫码位（料箱底 H+20）"),
    ("IDENTIFY", 3.2, 4.0, "保持；目标码校验通过才允许伸叉"),
    ("FORK", 4.0, 7.0, "两级同步前伸，总行程 670 mm"),
    ("LOWER", 7.0, 7.6, "托台下降 20 mm，料箱落到层板"),
    ("RETRACT", 7.6, 10.6, "空叉两级同步收回，料箱留在层板"),
    ("RESET", 10.6, 14.0, "托台降到行驶位"),
)
FORK_EXTEND_START_S = 4.0
FORK_EXTEND_END_S = 7.0
FORK_RETRACT_START_S = 7.6
FORK_RETRACT_END_S = 10.6


def smoothstep(x: float) -> float:
    x = max(0.0, min(1.0, float(x)))
    return x * x * (3.0 - 2.0 * x)


def profile_value(t: float, keys: Sequence[Tuple[float, float]]) -> float:
    """分段 smoothstep 位移曲线。keys 必须按时间递增，首尾覆盖整个时长。"""
    if t <= keys[0][0]:
        return float(keys[0][1])
    for (t0, v0), (t1, v1) in zip(keys, keys[1:]):
        if t <= t1:
            return float(v0) + (float(v1) - float(v0)) * smoothstep((t - t0) / max(1e-9, t1 - t0))
    return float(keys[-1][1])


def motion_keys(layer_name: str = LIFT_DEFAULT_LAYER) -> Dict[str, List[Tuple[float, float]]]:
    """返回五条独立运动曲线的 (t, displacement) 关键点，单位 mm。

    曲线：
      lift_y / tote_y：托台与料箱的升、降、复位/留层；
      stage1_x：一级叉相对托台；stage2_x：二级叉相对一级；
      tote_x：料箱相对固定车架；只随伸叉前移，空叉收回时不动。
    一级与二级前伸曲线同步，合计等于 Fork_X=670 mm。
    """
    h = LAYER_HEIGHTS_MM[LAYER_NAMES.index(layer_name)]
    up = raise_lift_mm(h)
    low = lower_lift_mm(h)
    t_raise, t_ident_end, t_ext, t_low, t_ret, t_reset = 3.2, 4.0, 7.0, 7.6, 10.6, 14.0
    return {
        "lift_y": [(0.0, 0.0), (t_raise, up), (t_ext, up), (t_low, low), (t_ret, low), (DURATION_S, 0.0)],
        "stage1_x": [(0.0, 0.0), (t_ident_end, 0.0), (t_ext, FORK_STAGE1_STROKE_MM),
                     (t_low, FORK_STAGE1_STROKE_MM), (t_ret, 0.0), (DURATION_S, 0.0)],
        "stage2_x": [(0.0, 0.0), (t_ident_end, 0.0), (t_ext, FORK_STAGE2_STROKE_MM),
                     (t_low, FORK_STAGE2_STROKE_MM), (t_ret, 0.0), (DURATION_S, 0.0)],
        "tote_x": [(0.0, 0.0), (t_ident_end, 0.0), (t_ext, FORK_TOTAL_STROKE_MM),
                   (DURATION_S, FORK_TOTAL_STROKE_MM)],
        "tote_y": [(0.0, 0.0), (t_raise, up), (t_ext, up), (t_low, low), (DURATION_S, low)],
    }


def sample_schedule(layer_name: str = LIFT_DEFAULT_LAYER, step_s: float = 0.05) -> List[Dict[str, float]]:
    keys = motion_keys(layer_name)
    n = int(round(DURATION_S / step_s))
    rows: List[Dict[str, float]] = []
    for i in range(n + 1):
        t = min(DURATION_S, i * step_s)
        row = {"t_s": round(t, 3)}
        row.update({name: round(profile_value(t, k), 3) for name, k in keys.items()})
        row["fork_total_mm"] = round(row["stage1_x"] + row["stage2_x"], 3)
        rows.append(row)
    return rows


# ---------------------------------------------------------------------------
# 几何裁决（不依赖 CAD 的解析计算）
# ---------------------------------------------------------------------------
def envelope_checks() -> Dict[str, float]:
    import math
    half_diagonal_mm = math.hypot((OVERALL_X_MAX_MM - OVERALL_X_MIN_MM) / 2.0,
                                  BASE_WIDTH_MM / 2.0)
    return {
        "base_length_mm": BASE_LENGTH_MM,
        "base_width_mm": BASE_WIDTH_MM,
        "ground_camera_front_x_mm": GROUND_CAMERA_FRONT_X_MM,
        "overall_length_with_camera_mm": OVERALL_X_MAX_MM - OVERALL_X_MIN_MM,
        "overall_width_mm": BASE_WIDTH_MM,
        "overall_half_diagonal_mm": round(half_diagonal_mm, 2),
        "radius_mm": RADIUS_M * 1000.0,
        "required_radius_cells": RADIUS_CELLS,
    }


def tolerance_checks() -> Dict[str, float]:
    nominal_front = SHELF_FRONT_X_MM
    shelf_back_nominal = nominal_front + SHELF_DEPTH_MM
    tote_rear = TOTE_FULL_EXT_X_MIN_MM
    tote_front = TOTE_FULL_EXT_X_MAX_MM
    tip = FORK_TIP_LOCAL_X_MM + FORK_TOTAL_STROKE_MM
    crossbar_front = FORK_CROSSBAR_FRONT_X_MM + FORK_TOTAL_STROKE_MM
    cargo_lens = FORK_CARGO_CAMERA_LENS_MM[0] + FORK_TOTAL_STROKE_MM
    # e>0：停得偏远（后溜），货架在车体系内整体后移；e<0：前冲。
    lag_front = nominal_front + DOCK_ERROR_MM
    lag_back = lag_front + SHELF_DEPTH_MM
    over_front = nominal_front - DOCK_ERROR_MM
    over_back = over_front + SHELF_DEPTH_MM
    return {
        "dock_error_mm": DOCK_ERROR_MM,
        "nominal_shelf_front_mm": nominal_front,
        "nominal_shelf_back_mm": shelf_back_nominal,
        "nominal_tote_x_min_mm": tote_rear,
        "nominal_tote_x_max_mm": tote_front,
        "tote_length_mm": TOTE_LENGTH_MM,
        "nominal_tote_rear_inside_shelf_mm": tote_rear - nominal_front,
        "nominal_fork_tip_mm": tip,
        "nominal_fork_tip_to_back_mm": shelf_back_nominal - tip,
        "lag75_shelf_front_mm": lag_front,
        "lag75_tote_rear_inside_shelf_mm": tote_rear - lag_front,
        "lag75_tote_front_to_shelf_back_mm": lag_back - tote_front,
        "over75_shelf_back_mm": over_back,
        "over75_tote_rear_inside_shelf_mm": tote_rear - over_front,
        "over75_tote_front_to_shelf_back_mm": over_back - tote_front,
        "over75_fork_tip_to_back_mm": over_back - tip,
        "over75_crossbar_front_to_shelf_front_clearance_mm": over_front - crossbar_front,
        "over75_cargo_camera_lens_to_shelf_front_clearance_mm": over_front - cargo_lens,
        "slot_through": 1.0,
        "slot_length_mm": SLOT_LENGTH_MM,
        "slot_width_mm": SLOT_WIDTH_MM,
        "slot_center_abs_z_mm": SLOT_CENTER_Z_MM,
        "tine_width_mm": TINE_WIDTH_MM,
        "tine_side_clearance_mm": (SLOT_WIDTH_MM - TINE_WIDTH_MM) / 2.0,
        "tote_support_width_mm": slot_solid_support_under_tote_mm(),
    }


def layer_table() -> List[Dict[str, float]]:
    rows = []
    for name, h in zip(LAYER_NAMES, LAYER_HEIGHTS_MM):
        up = raise_lift_mm(h)
        low = lower_lift_mm(h)
        lower_cam_raise = LOWER_CAMERA_MARKER_INITIAL_MM[1] + up
        top_cam_raise = TOP_CAMERA_MARKER_INITIAL_MM[1] + up
        rows.append({
            "layer": name,
            "shelf_surface_y_mm": h,
            "raise_lift_mm": up,
            "lower_lift_mm": low,
            "reset_lift_mm": reset_lift_mm(),
            "tote_bottom_raised_y_mm": TOTE_BOTTOM_INITIAL_Y_MM + up,
            "tote_bottom_landed_y_mm": TOTE_BOTTOM_INITIAL_Y_MM + low,
            "fork_total_stroke_mm": FORK_TOTAL_STROKE_MM,
            "lower_camera_y_at_scan_mm": lower_cam_raise,
            "top_camera_y_at_scan_mm": top_cam_raise,
            "code_plate_center_mm": [CODE_PLATE_CENTER_X_MM, h, CODE_PLATE_CENTER_Z_MM],
        })
    return rows


def camera_checks() -> Dict[str, object]:
    import math
    # 对每层扫码位，下层相机与层口码面中心的几何关系
    lower = []
    for name, h in zip(LAYER_NAMES, LAYER_HEIGHTS_MM):
        up = raise_lift_mm(h)
        cam = (LOWER_CAMERA_MARKER_INITIAL_MM[0],
               LOWER_CAMERA_MARKER_INITIAL_MM[1] + up,
               LOWER_CAMERA_MARKER_INITIAL_MM[2])
        qr = (CODE_PLATE_CENTER_X_MM, h, CODE_PLATE_CENTER_Z_MM)
        dx, dy = qr[0] - cam[0], qr[1] - cam[1]
        lower.append({
            "layer": name,
            "camera_mm": [round(v, 2) for v in cam],
            "qr_mm": qr,
            "horizontal_distance_mm": round(dx, 2),
            "vertical_offset_mm": round(dy, 2),
            "axis_down_deg": round(math.degrees(math.atan2(cam[1] - qr[1], dx)), 3),
            "slant_distance_mm": round(math.hypot(dx, dy), 2),
        })
    up6 = raise_lift_mm(LAYER_HEIGHTS_MM[-1])
    top = (TOP_CAMERA_MARKER_INITIAL_MM[0], TOP_CAMERA_MARKER_INITIAL_MM[1] + up6,
           TOP_CAMERA_MARKER_INITIAL_MM[2])
    qr6 = (CODE_PLATE_CENTER_X_MM, LAYER_HEIGHTS_MM[-1], CODE_PLATE_CENTER_Z_MM)
    dx, dy = qr6[0] - top[0], qr6[1] - top[1]
    cargo_center = FORK_CARGO_CAMERA_CENTER_MM
    cargo_lens = FORK_CARGO_CAMERA_LENS_MM
    return {
        "lower_layer_camera": lower,
        "top_camera_example_L6": {
            "camera_mm": [round(v, 2) for v in top],
            "target_mm": qr6,
            "horizontal_distance_mm": round(dx, 2),
            "vertical_offset_mm": round(dy, 2),
            "axis_down_deg": round(math.degrees(math.atan2(top[1] - qr6[1], dx)), 3),
            "slant_distance_mm": round(math.hypot(dx, dy), 2),
            "reads_layer_qr": False,
        },
        "cargo_camera": {
            "mount": "两级伸缩货叉二级滑架上，随叉移动；镜头朝 +X 看料箱后向码面",
            "center_local_mm": list(cargo_center),
            "lens_local_mm": list(cargo_lens),
            "tote_rear_face_local_x_mm": TOTE_REAR_FACE_X_MM,
            "lens_to_tote_rear_face_mm": round(TOTE_REAR_FACE_X_MM - cargo_lens[0], 2),
            "nominal_extended_lens_x_mm": round(cargo_lens[0] + FORK_TOTAL_STROKE_MM, 2),
        },
        "ground_camera": {
            "mount": "ToteFrame 前部，固定，镜头朝 -Y",
            "center_mm": list(GROUND_CAMERA_CENTER_MM),
            "lens_mm": list(GROUND_CAMERA_LENS_MM),
            "working_distance_m": GROUND_CAMERA_WORKING_DISTANCE_M,
        },
    }


def as_handoff() -> Dict[str, object]:
    """D/B/C 可直接读取的 A 侧交接字典。"""
    return {
        "schema": SCHEMA,
        "robot": ROBOT_ID,
        "maps_and_radius": {
            "map_cells": "50x40 (frozen)", "resolution_m": MAP_RESOLUTION_M,
            "radius_cells": RADIUS_CELLS, "radius_m": RADIUS_M,
            "base_envelope_mm": [BASE_LENGTH_MM, BASE_WIDTH_MM],
            "envelope_with_ground_camera_mm": [OVERALL_X_MAX_MM - OVERALL_X_MIN_MM, BASE_WIDTH_MM, MAST_HEIGHT_MM],
        },
        "shelf": {
            "layer_names": list(LAYER_NAMES), "layer_heights_mm": list(LAYER_HEIGHTS_MM),
            "front_face_x_mm": SHELF_FRONT_X_MM, "depth_mm": SHELF_DEPTH_MM,
            "board_thickness_mm": BOARD_THICKNESS_MM, "board_width_mm": BOARD_WIDTH_MM,
            "slot_center_z_mm": [SLOT_CENTER_Z_MM, -SLOT_CENTER_Z_MM],
            "slot_width_mm": SLOT_WIDTH_MM, "slot_through": SLOT_THROUGH,
            "slot_length_mm": SLOT_LENGTH_MM,
            "slot_z_ranges_mm": [[SLOT_Z_LEFT_INNER_MM, SLOT_Z_LEFT_OUTER_MM],
                                 [SLOT_Z_RIGHT_INNER_MM, SLOT_Z_RIGHT_OUTER_MM]],
            "physical_footprint_over_map": "层板深500 mm超过旧2格/400 mm图示；D须按3格/600 mm的物理占位或等效实体碰撞几何复核，不能仍按400 mm障碍投影宣称为无碰。R=2在内存敏感性中仍可达（52步），但123个对接格必须重枚举。",
        },
        "lift": {
            "min_mm": LIFT_MIN_MM, "max_mm": LIFT_MAX_MM, "default_height_at_zero_mm": TOTE_BOTTOM_INITIAL_Y_MM,
            "raise_formula_mm": "H + 20 - 490", "lower_formula_mm": "H - 490",
            "raise_targets_mm": {n: raise_lift_mm(h) for n, h in zip(LAYER_NAMES, LAYER_HEIGHTS_MM)},
            "lower_targets_mm": {n: lower_lift_mm(h) for n, h in zip(LAYER_NAMES, LAYER_HEIGHTS_MM)},
            "important_correction": "A3旧表下限-180不足：L1落箱到-190；本方案机械下限取-200，给10 mm余量。",
        },
        "fork": {
            "total_stroke_mm": FORK_TOTAL_STROKE_MM,
            "stages_mm": [FORK_STAGE1_STROKE_MM, FORK_STAGE2_STROKE_MM],
            "tip_local_x_mm": FORK_TIP_LOCAL_X_MM,
            "crossbar_local_x_mm": [FORK_CROSSBAR_BACK_X_MM, FORK_CROSSBAR_FRONT_X_MM],
            "tine_z_mm": [TINE_Z_MIN_MM, TINE_Z_MAX_MM], "tine_width_mm": TINE_WIDTH_MM,
            "lid_local_x_mm": [FORK_LIP_LOCAL_X_MIN_MM, FORK_LIP_LOCAL_X_MAX_MM],
            "tote_local_x_mm": [TOTE_X_MIN_MM, TOTE_X_MAX_MM],
            "tote_full_extension_x_mm": [TOTE_FULL_EXT_X_MIN_MM, TOTE_FULL_EXT_X_MAX_MM],
            "tote_support": "两只货叉叉齿顶面 y=490 支承料箱底；叉唇内侧面 x=208 与料箱前面接触；无锁止",
        },
        "shelf_interface_checks": tolerance_checks(),
        "layers": layer_table(),
        "cameras": camera_checks(),
        "motion": {
            "duration_s": DURATION_S, "fps": FPS, "frames": int(round(DURATION_S * FPS)) + 1,
            "phases": [{"phase": p, "start_s": a, "end_s": b, "note": n} for p, a, b, n in PHASES],
            "profile_keys": motion_keys(LIFT_DEFAULT_LAYER),
            "motors": ["Lift_Y 托台（相对 MastFrame）", "Stage1_X 一级叉（相对 LiftCarriage）",
                       "Stage2_X 二级叉（相对 ForkStage1）", "Tote_X 料箱横向随动（相对 MastFrame）",
                       "Tote_Y 料箱竖向随动（相对 MastFrame）"],
            "note": "顺序运动学；Tote 的 X/Y 由独立曲线驱动以表达脱叉，Parcel Lock 在 Tote 内。没有接触、重力、摩擦、力控或碰撞求解。",
        },
        "moving_envelope": {
            "drive_envelope_mm": [-318.0, GROUND_CAMERA_FRONT_X_MM],
            "working_tip_full_extension_x_mm": FORK_TIP_LOCAL_X_MM + FORK_TOTAL_STROKE_MM,
            "working_tote_full_extension_x_mm": [TOTE_FULL_EXT_X_MIN_MM, TOTE_FULL_EXT_X_MAX_MM],
        },
    }
