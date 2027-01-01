"""A04 六层货架分层对接：对接格枚举、逐层举升与取放闭环门控（D 侧）。

基线：A 包 50×40 格、0.20 m/格、R=2 格（0.40 m）、六组六层货架
（0.30~1.80 m）；仓储参数来自 ``A_Cainiao_AGV/parameters.json``。

A04 机构核算口径（Rev.2，见 A_Cainiao_AGV/docs/AGV-A04L_货架分层存取改造说明.md）：
- 料箱底初始 y=490 mm，落箱余量 δ=20 mm，故 ``lift_scan = 层高 + 20 − 490``、``lift_release = 层高 − 490``；
- 叉唇高出叉齿顶 12 mm：落箱位叉唇顶 = 层高 + 12（会钩住层板上的料箱），水平动叉须再到
  「叉唇让位位」``lift_clear = 层高 − 504``（再降 14 mm，叉唇顶低于层板顶 2 mm）；
- ``Lift_Y`` 行程 −210..+1340 mm（覆盖 L1 让位位 −204），``Fork_X`` 行程 0..670 mm（两级 390+280）；
- 层板深 500 mm（前缘 x=500 名义停靠），叉槽贯通 500 mm（中心 z=±80、宽 34）；
- 料箱局部 x −68..208、叉齿局部 x −310..220（全伸叉尖 x=890）；
- 货架按 3 格 = 600 mm 占位：每排向背面外扩 1 格（A 排向北、B 排向南），
  正面（朝中央通道）不变；对接格只取正面（车头从通道正对层口牌）；
- R=2 行驶态最小停靠面距 = (R+0.5)×0.20 = 500 mm，车头正对货架面。

本模块只做软件门控与证据生成；不改动四项 D4 冻结接口，也不依赖 A/B/C
尚未落地的三维/控制改动。配置未启用 ``a04_shelf_access`` 时主线行为完全不变。
"""
import json
import math
from collections import deque
from pathlib import Path

from .astar import astar_search
from .contracts import cell_to_pose
from .d_a03_planning import (A03_IMAGE_HEIGHT, START, a03_image_cell_to_world,
                             a03_world_cell_to_image, load_world_map)
from .map_model import map_inflate

ROOT = Path(__file__).resolve().parents[1]
A_PARAMS_FILE = ROOT / "A_Cainiao_AGV" / "parameters.json"

A04_SPEC = {
    "tote_bottom_y0_mm": 490.0,
    "drop_clearance_mm": 20.0,
    "fork_lip_height_mm": 12.0,        # 叉唇高出叉齿顶 12 mm（490..502）
    "fork_lip_clear_margin_mm": 2.0,   # 让位位再降 唇高+余量 = 14 mm
    "lift_min_mm": -210.0,            # 与 C 侧 A04Structure 一致：L1 落箱位 -190、叉唇让位位 -204 需下限 -210
    "lift_max_mm": 1340.0,
    "fork_max_mm": 670.0,             # Rev.2：两级伸缩 390+280（旧 600 单级作废）
    "fork_stage1_mm": 390.0,
    "fork_stage2_mm": 280.0,
    "tote_x0_min_mm": -68.0,          # Rev.2：料箱整体前移 32 mm 到叉唇
    "tote_x0_max_mm": 208.0,
    "tine_x0_min_mm": -310.0,         # Rev.2：两级叉齿局部 x（全伸叉尖 x=890）
    "tine_x0_max_mm": 220.0,
    "lip_x0_min_mm": 208.0,
    "lip_x0_max_mm": 220.0,
    "tine_bottom_offset_mm": -12.0,   # 叉齿底相对料箱底
    "tine_width_mm": 28.0,
    "slot_width_mm": 34.0,
    "slot_length_min_mm": 500.0,       # Rev.2：层板深 500，叉槽贯通 500
    "shelf_depth_m": 0.50,
    "shelf_occupy_cells": 3,          # Rev.2：500 层板按 3 格=600 mm 占位（向背面外扩 1 格）
    "dock_face_m": 0.50,
    "dock_enum_tol_m": 0.005,        # 对接格枚举：只取名义面距 500 mm 的格
    "dock_face_tol_m": 0.08,         # 到位门控：覆盖 T2 ±0.10 m 中的前冲误差，后溜由几何校核挡住
    "heading_tol_deg": 3.0,
    "max_qr_retries": 3,
}

# Rev.2 货架占位：每组货架背面方向（+1 = 世界 +y / 北，-1 = 世界 -y / 南）。
# A 排（世界 y 28..29）正面朝南对中央通道，背面向北外扩；B 排（世界 y 19..20）
# 正面朝北，背面向南外扩。正面留空给对接车停靠，面距 500 mm 不变。
SHELF_BACK_SIDE = {"RACK_A": +1, "RACK_B": -1}


def load_shelf_blocks(path=A_PARAMS_FILE, height=A03_IMAGE_HEIGHT):
    """读取 A 包六组货架，换算为世界坐标矩形 (x0, x1, y0, y1, id)。

    世界矩形表示格占据区间 [x0*res,(x1+1)*res] × [y0*res,(y1+1)*res]。
    """
    data = json.loads(Path(path).read_text(encoding="utf-8-sig"))
    blocks = []
    for ob in data.get("obstacles", []):
        if ob.get("type") != "shelf":
            continue
        y0_w = height - 1 - int(ob["y1"])
        y1_w = height - 1 - int(ob["y0"])
        blocks.append((int(ob["x0"]), int(ob["x1"]), y0_w, y1_w, ob.get("id", ob.get("name", ""))))
    return blocks


def shelf_back_side(shelf_id):
    """货架背面方向：+1 = 世界 +y（北），-1 = 世界 -y（南）。"""
    for prefix, sign in SHELF_BACK_SIDE.items():
        if str(shelf_id).startswith(prefix):
            return sign
    raise KeyError(f"未知货架编号：{shelf_id}")


def shelf_blocks_for_spec(blocks=None, spec=A04_SPEC):
    """Rev.2 货架占位：500 mm 层板按 ``shelf_occupy_cells`` 格（默认 3 格=600 mm）
    向背面外扩，正面（中央通道侧）不变。返回 (扩展后的 blocks, 新增占用格集合)。"""
    blocks = load_shelf_blocks() if blocks is None else blocks
    cells = int(spec.get("shelf_occupy_cells", 3))
    out, added = [], set()
    for (x0, x1, y0, y1, sid) in blocks:
        # 逐块按实际占位宽度计算：A 包官方 parameters.json 若已改成 3 格，
        # 则 extra=0（不会重复外扩）；仍是 2 格/400 投影时向背面补 1 格。
        extra = max(0, cells - (y1 - y0 + 1))
        if shelf_back_side(sid) > 0:
            new = (x0, x1, y0, y1 + extra, sid)
            for dy in range(1, extra + 1):
                for x in range(x0, x1 + 1):
                    added.add((x, y1 + dy))
        else:
            new = (x0, x1, y0 - extra, y1, sid)
            for dy in range(1, extra + 1):
                for x in range(x0, x1 + 1):
                    added.add((x, y0 - dy))
        out.append(new)
    return out, added


def shelf_occupied_cells(blocks):
    """货架块覆盖的全部栅格（世界坐标）集合。"""
    cells = set()
    for (x0, x1, y0, y1, _sid) in blocks:
        for x in range(int(x0), int(x1) + 1):
            for y in range(int(y0), int(y1) + 1):
                cells.add((x, y))
    return cells


def load_world_map_rev2(spec=A04_SPEC, path=None):
    """D 侧 Rev.2 地图：A 包 50×40 栅格 + 按货架块实际占位（3 格）标障碍。

    统一按 ``shelf_blocks_for_spec`` 的 3 格占位结果标记货架覆盖格：
    - A 包 ``parameters.json`` 仍是 2 格/400 投影时：背面补 1 格（68 格）；
    - A 包已改成 3 格/600 而主线栅格 ``config/a03_map_raw.json`` 仍 2 格时：
      同样把这 68 个背面格标成障碍（避免漏标）。
    主路线（至 B1 前对接位 27 步）不受影响；货架占用格不再可驶入，避免撞 500 mm 实体层板。
    """
    grid, res = load_world_map(path) if path is not None else load_world_map()
    grid = [row[:] for row in grid]
    blocks = shelf_blocks_for_spec(spec=spec)[0]
    for (x, y) in sorted(shelf_occupied_cells(blocks)):
        if 0 <= y < len(grid) and 0 <= x < len(grid[0]):
            grid[y][x] = 1
    return grid, res


def _ray_box_entry(ox, oy, dx, dy, box):
    """射线 (ox,oy)+t*(dx,dy) 进入世界矩形 box 的最小正 t（米），未命中返回 None。"""
    x0, x1, y0, y1 = box[:4]
    tmin, tmax = -float("inf"), float("inf")
    bx = (x0 * 0.20, (x1 + 1) * 0.20)
    by = (y0 * 0.20, (y1 + 1) * 0.20)
    for o, d, (lo, hi) in ((ox, dx, bx), (oy, dy, by)):
        if abs(d) < 1e-12:
            if o < lo - 1e-9 or o > hi + 1e-9:
                return None
            continue
        t1, t2 = (lo - o) / d, (hi - o) / d
        if t1 > t2:
            t1, t2 = t2, t1
        tmin, tmax = max(tmin, t1), min(tmax, t2)
        if tmin > tmax + 1e-9:
            return None
    if tmax < 0 or tmin < -1e-9:
        return None
    return max(0.0, tmin)


def face_distance(pose, theta_rad, blocks=None, res=0.20):
    """沿车头方向到最近货架前立面的距离（米），返回 (距离, shelf_id, 命中格)。"""
    blocks = blocks if blocks is not None else shelf_blocks_for_spec()[0]
    dx, dy = math.cos(theta_rad), math.sin(theta_rad)
    best = (float("inf"), None, None)
    for blk in blocks:
        t = _ray_box_entry(pose.x_m, pose.y_m, dx, dy, blk)
        if t is None or t >= best[0]:
            continue
        hx = pose.x_m + dx * (t + 1e-6)
        hy = pose.y_m + dy * (t + 1e-6)
        hit = (int(hx // res), int(hy // res))
        best = (t, blk[4], hit)
    return best if best[1] is not None else (float("inf"), None, None)


def enumerate_dock_cells(grid, res=0.20, radius_cells=2, start=START,
                         spec=A04_SPEC, blocks=None, front_only=True):
    """枚举合规对接格：R=2 自由、起点可达、面距 500 mm、车头正对层口牌一侧。

    ``front_only=True``（默认，Rev.2 口径）：只保留从中央通道正对货架正面
    （层口牌所在面）的对接格，剔除货架背面格（背面无层口牌、背离 500 mm 层板
    可入叉面）。``blocks`` 默认按 Rev.2 的 3 格占位（``shelf_blocks_for_spec``）。
    返回按 (shelf_id, y, x) 排序的 dict 列表，含世界/图像坐标、朝向、层口格。
    """
    blocks = blocks if blocks is not None else shelf_blocks_for_spec(spec=spec)[0]
    inflated = map_inflate(grid, radius_cells)
    H, W = len(inflated), len(inflated[0])
    # 一次 BFS 求起点可达集合与最短步数，避免逐格调用 A*
    reach = {start: 0}
    queue = deque([start])
    while queue:
        x, y = queue.popleft()
        for nx, ny in ((x + 1, y), (x - 1, y), (x, y + 1), (x, y - 1)):
            p = (nx, ny)
            if (0 <= nx < W and 0 <= ny < H and inflated[ny][nx] == 0
                    and p not in reach):
                reach[p] = reach[(x, y)] + 1
                queue.append(p)
    docks = []
    target = spec["dock_face_m"]
    tol = spec["dock_enum_tol_m"]
    for y in range(H):
        for x in range(W):
            if inflated[y][x] or (x, y) not in reach:
                continue
            steps = reach[(x, y)]
            pose = cell_to_pose((x, y), res)
            for theta in (0.0, math.pi / 2, math.pi, -math.pi / 2):
                dist, shelf_id, hit = face_distance(pose, theta, blocks, res)
                if abs(dist - target) > tol or hit is None:
                    continue
                if front_only:
                    # 正面格：车头沿货架背面反方向（即从中央通道朝货架正面），
                    # A 排背面 +y -> 车头 +y（theta=+90°）；B 排背面 -y -> theta=-90°
                    back = shelf_back_side(shelf_id)
                    want = math.pi / 2 if back > 0 else -math.pi / 2
                    if abs(theta - want) > 1e-9:
                        continue
                docks.append({
                    "cell_world": [x, y],
                    "cell_image": list(a03_world_cell_to_image((x, y), H)),
                    "theta_rad": theta,
                    "shelf_id": shelf_id,
                    "face_m": round(dist, 4),
                    "shelf_cell_world": list(hit),
                    "shelf_cell_image": list(a03_world_cell_to_image(hit, H)),
                    "steps_from_start": steps,
                })
    docks.sort(key=lambda d: (d["shelf_id"], d["cell_world"][1], d["cell_world"][0]))
    return docks


def lift_mm_for_layer(height_m, spec=A04_SPEC):
    """逐层举升量：lift = 层高(mm) + 落箱余量 − 料箱底初始高度。"""
    return round(height_m * 1000.0 + spec["drop_clearance_mm"]
                 - spec["tote_bottom_y0_mm"], 3)


def frame_sequence(lift_mm, spec=A04_SPEC):
    """A04 分层存取逐帧动作指令（放下流程；取箱为逆过程）。"""
    delta = spec["drop_clearance_mm"]
    fork = spec["fork_max_mm"]
    return [
        {"phase": "RAISE", "lift_z_m": round(lift_mm / 1000.0, 4), "fork_x_mm": 0.0},
        {"phase": "IDENTIFY", "lift_z_m": round(lift_mm / 1000.0, 4), "fork_x_mm": 0.0},
        {"phase": "FORK", "lift_z_m": round(lift_mm / 1000.0, 4), "fork_x_mm": fork},
        {"phase": "LOWER", "lift_z_m": round((lift_mm - delta) / 1000.0, 4), "fork_x_mm": fork},
        {"phase": "RETRACT", "lift_z_m": round((lift_mm - delta) / 1000.0, 4), "fork_x_mm": 0.0},
        {"phase": "RESET", "lift_z_m": 0.0, "fork_x_mm": 0.0},
    ]


def docking_audit(pose, theta_rad, height_m, spec=A04_SPEC, blocks=None, res=0.20):
    """A04 对接几何与逐层取放门控：返回 (ok, reason, detail)。"""
    blocks = blocks if blocks is not None else shelf_blocks_for_spec(spec=spec)[0]
    dist, shelf_id, hit = face_distance(pose, theta_rad, blocks, res)
    if shelf_id is None:
        return False, "no_shelf_in_heading", {"face_m": None, "shelf_id": None}
    if abs(dist - spec["dock_face_m"]) > spec["dock_face_tol_m"]:
        return False, "dock_face_distance_out_of_range", {
            "face_m": round(dist, 4), "expected_face_m": spec["dock_face_m"],
            "shelf_id": shelf_id}
    lift_mm = lift_mm_for_layer(height_m, spec)
    if not (spec["lift_min_mm"] <= lift_mm <= spec["lift_max_mm"]):
        return False, "lift_out_of_range", {"lift_mm": lift_mm, "shelf_id": shelf_id}
    face_mm = dist * 1000.0
    fork = spec["fork_max_mm"]
    tote_in = (fork + spec["tote_x0_min_mm"] - face_mm,
               fork + spec["tote_x0_max_mm"] - face_mm)
    tine_in = (fork + spec["tine_x0_min_mm"] - face_mm,
               fork + spec["tine_x0_max_mm"] - face_mm)
    shelf_depth_mm = spec["shelf_depth_m"] * 1000.0
    if tote_in[0] < -1e-6 or tote_in[1] > shelf_depth_mm + 1e-6:
        return False, "tote_not_fully_on_shelf", {
            "tote_in_mm": [round(v, 1) for v in tote_in], "shelf_depth_mm": shelf_depth_mm}
    if tine_in[1] > shelf_depth_mm + 1e-6:
        return False, "fork_tip_hits_shelf_back", {
            "tine_in_mm": [round(v, 1) for v in tine_in],
            "shelf_depth_mm": shelf_depth_mm}
    # 落箱后：叉齿底 = 层板 + tine_bottom_offset_mm（在槽内），叉唇底 = 层板（不穿入）
    tine_bottom_after_lower = spec["tine_bottom_offset_mm"]
    lip_bottom_after_lower = 0.0
    slot_side_margin = (spec["slot_width_mm"] - spec["tine_width_mm"]) / 2.0
    if slot_side_margin <= 0 or tine_bottom_after_lower >= 0 or lip_bottom_after_lower < 0:
        return False, "slot_collision", {
            "slot_side_margin_mm": slot_side_margin,
            "tine_bottom_after_lower_mm": tine_bottom_after_lower}
    if tine_in[1] > spec["slot_length_min_mm"] + 1e-6:
        return False, "slot_length_insufficient", {
            "slot_need_mm": round(tine_in[1], 1),
            "slot_limit_mm": spec["slot_length_min_mm"]}
    # 伸叉到位时叉齿底高于层板 8 mm（不碰架）
    tine_bottom_extended = spec["drop_clearance_mm"] + tine_bottom_after_lower
    return True, "a04_docking_ok", {
        "shelf_id": shelf_id,
        "shelf_cell_world": list(hit) if hit else None,
        "face_m": round(dist, 4),
        "height_m": height_m,
        "lift_mm": lift_mm,
        "fork_x_mm": fork,
        "tote_in_mm": [round(v, 1) for v in tote_in],
        "tine_in_mm": [round(v, 1) for v in tine_in],
        "tine_tip_margin_mm": round(shelf_depth_mm - tine_in[1], 1),
        "tote_tip_margin_mm": round(shelf_depth_mm - tote_in[1], 1),
        "tine_bottom_extended_mm": tine_bottom_extended,
        "tine_bottom_after_lower_mm": tine_bottom_after_lower,
        "lip_bottom_after_lower_mm": lip_bottom_after_lower,
        "slot_side_margin_mm": slot_side_margin,
        "frames": frame_sequence(lift_mm, spec),
    }


def make_pickplace_executor(order, spec=A04_SPEC):
    """生成 run_mission(pickplace_executor=...) 回调：(pose, last_cmd, ped_poses) -> (ok, reason, detail)。"""
    theta = float(order["goal_theta_rad"])
    height_m = float(order["height_m"])

    def executor(pose, last_cmd, ped_poses):
        if abs(last_cmd.v_mps) > 1e-6 or abs(last_cmd.omega_radps) > 1e-6:
            return False, "未停稳禁止伸叉", {"phase": "IDLE"}
        head_err = abs((pose.theta_rad - theta + math.pi) % (2 * math.pi) - math.pi)
        if math.degrees(head_err) > spec["heading_tol_deg"]:
            return False, "航向未对准货架面禁止伸叉", {"heading_error_deg": round(math.degrees(head_err), 3)}
        ok, reason, detail = docking_audit(pose, theta, height_m, spec)
        return ok, reason, detail

    return executor


def make_a04_docking_auditor(goal_pose, theta_rad, height_m, spec=A04_SPEC,
                             blocks=None, res=0.20):
    """生成注入 C 侧 A04TaskController 的实际到位门控：pose -> dict。

    合并口径（方案一：C 七相位为主控，D 以实际停靠位补对接门控）：
    - 面距按实际车头方向射线量到最近货架前立面，公差取 D 侧 ±0.08 m；
    - 航向偏差取实际停靠航向与目标朝向之差，公差取 D 侧 ±3°；
    - 横向偏移为实际停靠点相对目标对接格中心沿货架面方向的偏差（mm），
      交给 C 侧 ALIGN 麦轮横移消解；
    - 叉槽/层板包络（叉尖不顶槽底、料箱完整落层板、叉齿不压层板）沿用
      docking_audit，判据与 pickplace_executor 通道完全一致。
    """
    blocks = blocks if blocks is not None else shelf_blocks_for_spec(spec=spec)[0]
    if hasattr(goal_pose, "x_m"):
        gx, gy = float(goal_pose.x_m), float(goal_pose.y_m)
    else:
        gx, gy = float(goal_pose[0]), float(goal_pose[1])

    def auditor(pose):
        dist, shelf_id, _ = face_distance(pose, theta_rad, blocks, res)
        face_mm = dist * 1000.0 if math.isfinite(dist) else 0.0
        heading_deg = math.degrees((pose.theta_rad - theta_rad + math.pi)
                                   % (2 * math.pi) - math.pi)
        lateral_mm = (-(pose.x_m - gx) * math.sin(theta_rad)
                      + (pose.y_m - gy) * math.cos(theta_rad)) * 1000.0
        ok, reason, detail = docking_audit(pose, theta_rad, height_m, spec,
                                           blocks, res)
        code = None
        if not ok:
            code = {"dock_face_distance_out_of_range": "E_FACE_DIST",
                    "no_shelf_in_heading": "E_FACE_DIST",
                    "lift_out_of_range": "E_LIFT_RANGE"}.get(reason, "E_SLOT_GEOM")
        elif abs(heading_deg) > spec["heading_tol_deg"]:
            ok = False
            reason = f"航向偏差 {heading_deg:.2f}° 超出 ±{spec['heading_tol_deg']:.0f}°"
            code = "E_HEADING"
        return {
            "ok": bool(ok),
            "reason": "actual_docking_ok" if ok else reason,
            "reason_code": code,
            "face_distance_mm": round(face_mm, 2),
            "heading_error_deg": round(heading_deg, 3),
            "lateral_error_mm": round(lateral_mm, 2),
            "shelf_id": shelf_id,
            "lift_mm": detail.get("lift_mm") if isinstance(detail, dict) else None,
            "tine_tip_margin_mm": (detail.get("tine_tip_margin_mm")
                                   if isinstance(detail, dict) else None),
            "tote_tip_margin_mm": (detail.get("tote_tip_margin_mm")
                                   if isinstance(detail, dict) else None),
            "tine_in_mm": (detail.get("tine_in_mm")
                           if isinstance(detail, dict) else None),
        }

    return auditor


def remap_orders(config, grid=None, res=0.20, radius_cells=2, spec=A04_SPEC):
    """把订单表的 goal_cell/goal_theta_rad 重映射到合规对接格，并补层位字段。

    返回 (新配置, 映射摘要)；不修改传入的 config。
    """
    import copy
    grid = grid if grid is not None else load_world_map_rev2(spec)[0]
    blocks = shelf_blocks_for_spec(spec=spec)[0]
    docks = enumerate_dock_cells(grid, res, radius_cells, START, spec,
                                 blocks=blocks, front_only=True)
    out = copy.deepcopy(config)
    levels = json.loads(
        A_PARAMS_FILE.read_text(encoding="utf-8-sig"))["shelf_system"]["layer_levels_m"]
    # 按货架轮转均衡覆盖 6 组，组内按到起点最短步数优先，避免全部堆在同一货架
    shelf_order = ["RACK_B1", "RACK_B2", "RACK_A1", "RACK_B3", "RACK_A2", "RACK_A3"]
    # 端部格（列 x 落在该货架首/末列）优先度低于内部格：给 ALIGN 横向校正留余量，
    # 也避免料箱贴层板侧缘；A3 正面仅 6 格（内部 4 格），第 5 单仍需落到端部格。
    bounds = {b[4]: (b[0], b[1]) for b in shelf_blocks_for_spec(spec=spec)[0]}
    by_shelf = {}
    for sid in shelf_order:
        pool = [d for d in docks if d["shelf_id"] == sid]
        lo, hi = bounds.get(sid, (-1, -1))
        pool.sort(key=lambda d: (0 if lo < d["cell_world"][0] < hi else 1,
                                 d["steps_from_start"], d["cell_world"][0],
                                 d["cell_world"][1]))
        if pool:
            by_shelf[sid] = pool
    active = [sid for sid in shelf_order if sid in by_shelf]
    used = {sid: 0 for sid in active}
    mapped = []
    for idx, (cargo, order) in enumerate(out.get("orders", {}).items()):
        sid = active[idx % len(active)]
        pool = by_shelf[sid]
        dock = pool[used[sid] % len(pool)]
        used[sid] += 1
        height_m = float(order.get("height_m", levels[0]))
        layer = levels.index(height_m) + 1 if height_m in levels else None
        order["goal_cell"] = dock["cell_image"]
        order["goal_theta_rad"] = dock["theta_rad"]
        order["shelf_id"] = dock["shelf_id"]
        # B 侧 B4 层口牌口径：rack = 排+组（RACK_B1 -> B1），层口码 RACK-<rack>-L<层>
        # （category=shelf，仅伸叉前对准/校验用，不作投递目标）
        rack = dock["shelf_id"].split("_", 1)[-1]
        order["rack"] = rack
        order["shelf_cell"] = dock["shelf_cell_image"]
        order["dock_face_m"] = dock["face_m"]
        if layer is not None:
            order["layer"] = layer
            order["layer_height_m"] = height_m
            order["layer_code"] = f"RACK-{rack}-L{layer}"
        order["lift_mm"] = lift_mm_for_layer(height_m, spec)
        order["fork_x_mm"] = spec["fork_max_mm"]
        mapped.append({"cargo": cargo, "shelf_id": dock["shelf_id"],
                       "rack": rack, "layer_code": order.get("layer_code"),
                       "goal_cell": dock["cell_image"], "theta_rad": dock["theta_rad"],
                       "height_m": height_m, "lift_mm": order["lift_mm"]})
    out["a04_shelf_access"] = {
        "enabled": True,
        "spec_source": "A_Cainiao_AGV/docs/AGV-A04L_货架分层存取改造说明.md Rev.2（Fork_X 670 两级 390+280、层板深 500、3 格占位）",
        "geometry_rev": "Rev.2",
        "dock_face_m": spec["dock_face_m"],
        "fork_x_mm": spec["fork_max_mm"],
        "fork_stages_mm": [spec["fork_stage1_mm"], spec["fork_stage2_mm"]],
        "shelf_depth_m": spec["shelf_depth_m"],
        "slot_length_mm": spec["slot_length_min_mm"],
        "shelf_occupy_cells": spec["shelf_occupy_cells"],
        "dock_side": "front_only",
        "dock_face_tol_m": spec["dock_face_tol_m"],
        "heading_tol_deg": spec["heading_tol_deg"],
        "lift_range_mm": [spec["lift_min_mm"], spec["lift_max_mm"]],
    }
    return out, {"dock_count": len(docks), "order_count": len(mapped), "mapped": mapped}
