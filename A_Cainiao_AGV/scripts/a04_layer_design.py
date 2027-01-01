# -*- coding: utf-8 -*-
"""AGV-A04-L（货架分层存取改造）A 侧唯一设计参数源。

本模块不依赖 SolidWorks/COM，供建模、Motion、绘图、核算和对外交接共用。
坐标：X 向前，Y 向上，Z 向右；长度 mm，时间 s，质量 kg。

设计状态：Rev.2（2026-12-31，D接口回填版）。目标是在 ±80 mm 纵向停靠偏差内完成
L1–L6 层板的放箱/取箱运动学闭环。本文不是结构强度或动力学认证。
"""
from __future__ import annotations

import math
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
LIFT_MIN_MM = -210.0
LIFT_MAX_MM = 1340.0
RADIUS_M = 0.40
RADIUS_CELLS = 2
MAP_RESOLUTION_M = 0.20

# 新增固定式地面下视相机后，后侧Accent到相机前缘的静止外廓为 -320..+352 (X)。
# 车体含后侧Accent -320 与车头下视相机 +352，总长672；半对角线
# sqrt(336^2 + 209^2)=395.70 mm < 400 mm，仍是 R=2。
GROUND_CAMERA_FRONT_X_MM = 352.0
OVERALL_X_MIN_MM = -320.0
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
    """落箱位托台高度：料箱底 = H（叉齿顶 = H，叉唇顶 = H+12 仍高出层板顶）。"""
    return float(layer_height_mm) - TOTE_BOTTOM_INITIAL_Y_MM


def clear_lift_mm(layer_height_mm: float) -> float:
    """叉唇让位位托台高度：落箱位再降 14 mm（叉唇高 12 + 余量 2），叉唇顶 = H − 2。

    放箱空叉收回前、取货空叉伸入前必须先到此位，否则叉唇（顶 502）高出层板顶 12 mm，
    会钩住层板上的料箱。料箱底仍在 H（料箱留在层板不动）。
    """
    return lower_lift_mm(layer_height_mm) - FORK_CLEAR_DROP_MM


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
# 叉唇高出叉齿顶（490）12 mm；水平动叉时叉唇顶须低于层板顶，故落箱位之后再降 唇高+余量
FORK_LIP_HEIGHT_MM = FORK_LIP_Y_MAX_MM - TOTE_BOTTOM_INITIAL_Y_MM   # 12
FORK_LIP_CLEAR_MARGIN_MM = 2.0
FORK_CLEAR_DROP_MM = FORK_LIP_HEIGHT_MM + FORK_LIP_CLEAR_MARGIN_MM    # 14

DOCK_ERROR_MM = 80.0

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
    ("LOWER", 7.0, 7.6, "托台下降 34 mm：20 mm 料箱落到层板，再 14 mm 至叉唇让位位（叉唇顶低于层板顶 2 mm）"),
    ("RETRACT", 7.6, 10.6, "空叉两级同步收回，料箱留在层板"),
    ("RESET", 10.6, 14.0, "托台降到行驶位"),
)
FORK_EXTEND_START_S = 4.0
FORK_EXTEND_END_S = 7.0
FORK_RETRACT_START_S = 7.6
FORK_RETRACT_END_S = 10.6
FORK_EXTEND_DURATION_S = FORK_EXTEND_END_S - FORK_EXTEND_START_S
FORK_RETRACT_DURATION_S = FORK_RETRACT_END_S - FORK_RETRACT_START_S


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
    clr = clear_lift_mm(h)
    t_raise, t_ident_end, t_ext, t_low, t_ret, t_reset = 3.2, 4.0, 7.0, 7.6, 10.6, 14.0
    return {
        "lift_y": [(0.0, 0.0), (t_raise, up), (t_ext, up), (t_low, clr), (t_ret, clr), (DURATION_S, 0.0)],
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
        "lag_shelf_front_mm": lag_front,
        "lag_tote_rear_inside_shelf_mm": tote_rear - lag_front,
        "lag_tote_front_to_shelf_back_mm": lag_back - tote_front,
        "over_shelf_back_mm": over_back,
        "over_tote_rear_inside_shelf_mm": tote_rear - over_front,
        "over_tote_front_to_shelf_back_mm": over_back - tote_front,
        "over_fork_tip_to_back_mm": over_back - tip,
        "over_crossbar_front_to_shelf_front_clearance_mm": over_front - crossbar_front,
        "over_cargo_camera_lens_to_shelf_front_clearance_mm": over_front - cargo_lens,
        "geometric_lag_limit_mm": 102.0,
        "geometric_forward_limit_mm": 110.0,
        "geometric_limit_note": "纯层板承托与叉尖/横梁硬极限：后溜102 mm时料箱后壁到达层口；前冲110 mm时叉尖与后板、横梁与层板前缘同时到零。工程门控取±80 mm，保留22/30 mm结构余量（载货相机保守投影余13 mm）。",
        "slot_through": 1.0,
        "slot_length_mm": SLOT_LENGTH_MM,
        "slot_width_mm": SLOT_WIDTH_MM,
        "slot_center_abs_z_mm": SLOT_CENTER_Z_MM,
        "tine_width_mm": TINE_WIDTH_MM,
        "tine_side_clearance_mm": (SLOT_WIDTH_MM - TINE_WIDTH_MM) / 2.0,
        "tote_support_width_mm": slot_solid_support_under_tote_mm(),
        "tine_thickness_mm": TINE_HEIGHT_MM,
        "fork_lip_top_initial_mm": FORK_LIP_Y_MAX_MM,
        "fork_lip_height_above_tine_mm": FORK_LIP_HEIGHT_MM,
        "fork_lip_clear_margin_mm": FORK_LIP_CLEAR_MARGIN_MM,
        "fork_clear_drop_mm": FORK_CLEAR_DROP_MM,
        "lip_top_above_shelf_at_release_mm": FORK_LIP_HEIGHT_MM,
        "lip_top_above_shelf_at_clear_mm": -FORK_LIP_CLEAR_MARGIN_MM,
        "lip_clear_ok": bool(FORK_LIP_HEIGHT_MM > 0.0 and FORK_LIP_CLEAR_MARGIN_MM > 0.0),
        "lip_clear_note": "落箱位叉唇顶=H+12，会钩住层板上的料箱；放箱收回/取货伸入前须到让位位 lift_clear=H-504（再降14），叉唇顶=H-2",
    }


def rack_layout() -> Dict[str, object]:
    """6组货架Rev.2最终占位、前立面和接近方向（供D重枚举）。

    选择 center_out：
      A排前立面朝南（中央主通道侧），层板向背侧/北侧加厚；
      B排前立面朝北（中央主通道侧），层板向背侧/南侧加厚。
    两个前立面之间仍是原有1.40 m中央主通道；500 mm板深向中央通道外侧延长。
    仅designated front为层口对接面；W/E端面不是层口，不能枚举成分层存取对接格。
    """
    x_spans = {"A1": (1, 15), "A2": (23, 33), "A3": (41, 48),
               "B1": (1, 15), "B2": (23, 33), "B3": (41, 48)}
    front_heading = {"A": math.pi / 2.0, "B": -math.pi / 2.0}
    front_side = {"A": "south", "B": "north"}
    front_world_y_m = {"A": 5.6, "B": 4.2}
    image_y = {"A": (9, 11), "B": (19, 21)}       # A向北扩1格；B向南扩1格
    racks = []
    for row in ("A", "B"):
        for group in (1, 2, 3):
            key = row + str(group)
            x0, x1 = x_spans[key]
            y0, y1 = image_y[row]
            # D的load_shelf_blocks口径：镜像到y向上的世界格行（闭区间）。
            y0_w = 40 - 1 - y1
            y1_w = 40 - 1 - y0
            racks.append({
                "id": "RACK_" + key, "row": row, "group": group,
                "image_cells_inclusive": {"x0": x0, "x1": x1, "y0": y0, "y1": y1},
                "world_cells_inclusive": {"x0": x0, "x1": x1, "y0": y0_w, "y1": y1_w},
                "world_rect_m": {"x0": round(x0 * MAP_RESOLUTION_M, 3),
                                 "x1": round((x1 + 1) * MAP_RESOLUTION_M, 3),
                                 "y0": round(y0_w * MAP_RESOLUTION_M, 3),
                                 "y1": round((y1_w + 1) * MAP_RESOLUTION_M, 3)},
                "front_side": front_side[row],
                "front_edge_world_m": {"axis": "y", "value": front_world_y_m[row]},
                "front_edge_image_boundary": {"axis": "y",
                                               "value": float(y1 + 1 if row == "A" else y0)},
                "approach_heading_rad": front_heading[row],
                "board_depth_extension": ("north/back (+world_y, image_y0-1)"
                                          if row == "A" else "south/back (-world_y, image_y1+1)"),
                "front_dock_candidates_precheck": {"A1": 13, "A2": 11, "A3": 6,
                                                    "B1": 13, "B2": 11, "B3": 6}[key],
            })
    return {
        "resolution": "Rev.2 / 2026-12-31 D接口回填",
        "mode_alias_in_A_direction_study": "center_out",
        "decision": "A1–A3前立面朝南；B1–B3前立面朝北；两排均朝中央主通道。500 mm层板向背侧（A北/B南）加深到3格/600 mm占位。",
        "front_faces": "仅指定前立面是层口对接面。W/E端面及背面不是层口，不得作为分层存取对接格；如用于行驶/临时停靠须另列，不能混入层口码枚举。",
        "central_aisle_front_to_front_m": 1.4,
        "official_A_parameters_synced": True,
        "official_A_parameters_note": "A_Cainiao_AGV/parameters.json的6组shelf障碍已更新为A y0=9..11、B y0=19..21（图像坐标）；总货架格204（原136+新增68）。R仍为2格，3格只是物理占位向上取整。",
        "mainline_raw_map_synced": True,
        "mainline_raw_map_note": "config/a03_map_raw.json的6组shelf障碍已同步为A y=9..11、B y=19..21，x范围不变；差异68格。C/B的load_world_map()自动读取3格图；D的load_world_map_rev2()幂等（相对raw差异0格、不再扩格）。R仍为2格，主路径（至B1前对接位）27步。",
        "coordinate_conventions": {
            "image_cells": "50×40栅格，原点西北角，x向右、y向下；范围闭区间。",
            "world_cells": "D的load_shelf_blocks/d_a03_planning口径：y翻转为向上，格索引闭区间；世界矩形为[x0*0.2,(x1+1)*0.2]×[y0*0.2,(y1+1)*0.2] m。",
            "heading": "D的cell_to_pose/face_distance口径：A朝南，车从南侧接近、+X指向北，theta=+π/2；B朝北，车从北侧接近、+X指向南，theta=-π/2。",
        },
        "racks": racks,
        "dock_enumeration_note": "A前立面预校核候选数：A1/A2/A3=13/11/6，B1/B2/B3=13/11/6，共60（R=2、500 mm面距、起点可达、单前立面口径）。这是A侧预检，最终以D按3格最终地图重枚举为准。D在旧400投影上枚举的136个全朝向格不作为最终数；旧136→3格后仅前立面约60，不得再把W/E端面算入。",
    }


def layer_table() -> List[Dict[str, float]]:
    rows = []
    for name, h in zip(LAYER_NAMES, LAYER_HEIGHTS_MM):
        up = raise_lift_mm(h)
        low = lower_lift_mm(h)
        clr = clear_lift_mm(h)
        lower_cam_raise = LOWER_CAMERA_MARKER_INITIAL_MM[1] + up
        top_cam_raise = TOP_CAMERA_MARKER_INITIAL_MM[1] + up
        rows.append({
            "layer": name,
            "shelf_surface_y_mm": h,
            "raise_lift_mm": up,
            "lower_lift_mm": low,
            "clear_lift_mm": clr,
            "reset_lift_mm": reset_lift_mm(),
            "tote_bottom_raised_y_mm": TOTE_BOTTOM_INITIAL_Y_MM + up,
            "tote_bottom_landed_y_mm": TOTE_BOTTOM_INITIAL_Y_MM + low,
            "lip_top_y_at_release_mm": FORK_LIP_Y_MAX_MM + low,
            "lip_top_y_at_clear_mm": FORK_LIP_Y_MAX_MM + clr,
            "fork_total_stroke_mm": FORK_TOTAL_STROKE_MM,
            "lower_camera_y_at_scan_mm": lower_cam_raise,
            "top_camera_y_at_scan_mm": top_cam_raise,
            "code_plate_center_mm": [CODE_PLATE_CENTER_X_MM, h, CODE_PLATE_CENTER_Z_MM],
        })
    return rows


def camera_checks() -> Dict[str, object]:
    import math
# 对每层扫码位，层口相机（朝前，非下视，随托台）与层口码面中心的几何关系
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
            "code_center_on_tote_rear_recommended_local_mm": [-69.0, 537.0, 0.0],
            "tote_rear_wall_y_bounds_mm": [500.0, 700.0],
            "tote_rear_wall_z_bounds_mm": [-92.0, 92.0],
            "max_centered_code_total_height_at_y537_mm": 74.0,
            "b_cargo_code_total_side_mm": 69.05,
            "code_at_y537_fits_tote_rear_wall": True,
            "b_cargo_code_fits_y537": True,
            "fork_obstruction": False,
            "sightline_note": "镜头(-263,537,0)朝+X到Tote后壁码面；叉齿顶490、叉唇顶502、一级横梁顶477、二级滑套最高486，均在光轴下方。光轴y537与码面中心同高；码高69.05时y502.5..571.5，距后壁下缘500仍余2.5 mm。",
            "placeholder_note": "当前CAD白色贴码示意块位于x=-70..-68,y540..660,z±50、中心600；它只是示意，不构成遮挡。若B定稿码心y537，应把示意块/贴码下移到y≈502.5..571.5（总边69.05）；后壁平面本身可贴。",
        },
        "ground_camera": {
            "mount": "ToteFrame 前部，固定，镜头朝 -Y",
            "center_mm": list(GROUND_CAMERA_CENTER_MM),
            "lens_mm": list(GROUND_CAMERA_LENS_MM),
            "working_distance_m": GROUND_CAMERA_WORKING_DISTANCE_M,
            "height_m": 0.300,
            "ground_coverage_m": {"z": 0.420, "x": 0.315},
            "full_view_x_mm": [180.5, 495.5],
            "occlusion_boundary_x_mm": 304.0,
            "visible_x_after_occlusion_mm": [304.0, 495.5],
            "occlusion_basis": "前保险杠下沿(318,125)视线极限；镜头(338,300)朝-Y",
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
            "physical_footprint_over_map": "官方A_Cainiao_AGV/parameters.json已同步Rev.2最终3格/600占位（A y=9..11、B y=19..21；原136格+新增68格=204）；R仍为2格。136（400投影）→3格定稿后D回填用于对接格口径。仅指定前立面为层口，D须过滤背面/端面；A预检正面60。",
            "rack_layout": rack_layout(),
        },
        "lift": {
            "min_mm": LIFT_MIN_MM, "max_mm": LIFT_MAX_MM, "default_height_at_zero_mm": TOTE_BOTTOM_INITIAL_Y_MM,
            "raise_formula_mm": "H + 20 - 490", "lower_formula_mm": "H - 490",
            "clear_formula_mm": "H - 490 - 14 = H - 504（落箱位再降：叉唇高12 + 余量2）",
            "raise_targets_mm": {n: raise_lift_mm(h) for n, h in zip(LAYER_NAMES, LAYER_HEIGHTS_MM)},
            "lower_targets_mm": {n: lower_lift_mm(h) for n, h in zip(LAYER_NAMES, LAYER_HEIGHTS_MM)},
            "clear_targets_mm": {n: clear_lift_mm(h) for n, h in zip(LAYER_NAMES, LAYER_HEIGHTS_MM)},
            "fork_clear_drop_mm": FORK_CLEAR_DROP_MM,
            "fork_lip_height_mm": FORK_LIP_HEIGHT_MM,
            "fork_lip_clear_margin_mm": FORK_LIP_CLEAR_MARGIN_MM,
            "important_correction": "L1落箱-190、让位-204；下限统一-210，给6 mm余量。旧-180、首版-200均作废。",
        },
        "fork": {
            "total_stroke_mm": FORK_TOTAL_STROKE_MM,
            "stages_mm": [FORK_STAGE1_STROKE_MM, FORK_STAGE2_STROKE_MM],
            "tip_local_x_mm": FORK_TIP_LOCAL_X_MM,
            "crossbar_local_x_mm": [FORK_CROSSBAR_BACK_X_MM, FORK_CROSSBAR_FRONT_X_MM],
            "tine_z_mm": [TINE_Z_MIN_MM, TINE_Z_MAX_MM], "tine_width_mm": TINE_WIDTH_MM,
            "tine_y_mm": [TOTE_BOTTOM_INITIAL_Y_MM - TINE_HEIGHT_MM, TOTE_BOTTOM_INITIAL_Y_MM],
            "tine_height_mm": TINE_HEIGHT_MM,
            "lid_local_x_mm": [FORK_LIP_LOCAL_X_MIN_MM, FORK_LIP_LOCAL_X_MAX_MM],
            "lip_y_mm": [FORK_LIP_Y_MIN_MM, FORK_LIP_Y_MAX_MM],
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
            "fork_stage_motion": {
                "type": "两级同时伸出/同时缩回，不是串行",
                "extend_start_s": FORK_EXTEND_START_S, "extend_end_s": FORK_EXTEND_END_S,
                "extend_duration_s": FORK_EXTEND_DURATION_S,
                "retract_start_s": FORK_RETRACT_START_S, "retract_end_s": FORK_RETRACT_END_S,
                "retract_duration_s": FORK_RETRACT_DURATION_S,
                "stage1_relative_stroke_mm": FORK_STAGE1_STROKE_MM,
                "stage2_relative_stroke_mm": FORK_STAGE2_STROKE_MM,
                "total_stroke_mm": FORK_TOTAL_STROKE_MM,
                "profile": "smoothstep(3t²-2t³)，起止速度为0",
                "stage1_peak_speed_mm_s": round(1.5 * FORK_STAGE1_STROKE_MM / FORK_EXTEND_DURATION_S, 3),
                "stage2_relative_peak_speed_mm_s": round(1.5 * FORK_STAGE2_STROKE_MM / FORK_EXTEND_DURATION_S, 3),
                "fork_tip_total_peak_speed_mm_s": round(1.5 * FORK_TOTAL_STROKE_MM / FORK_EXTEND_DURATION_S, 3),
                "fork_total_average_speed_mm_s": round(FORK_TOTAL_STROKE_MM / FORK_EXTEND_DURATION_S, 3),
                "controller_limit_note": "若C/D只发一个Fork_X总位移，按0→+670 mm/3.0 s平滑曲线限速，峰值速度须≥335 mm/s；若分两级驱动，一级须≥195 mm/s、二级相对须≥140 mm/s，二者同时动。",
            },
            "note": "顺序运动学；Tote 的 X/Y 由独立曲线驱动以表达脱叉，Parcel Lock 在 Tote 内。没有接触、重力、摩擦、力控或碰撞求解。",
        },
        "moving_envelope": {
        "drive_envelope_mm": [OVERALL_X_MIN_MM, GROUND_CAMERA_FRONT_X_MM],
            "working_tip_full_extension_x_mm": FORK_TIP_LOCAL_X_MM + FORK_TOTAL_STROKE_MM,
            "working_tote_full_extension_x_mm": [TOTE_FULL_EXT_X_MIN_MM, TOTE_FULL_EXT_X_MAX_MM],
        },
    }
