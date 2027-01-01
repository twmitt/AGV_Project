"""C 负责控制结果可视化：AGV-A04 轨迹、误差收敛、分层交接门控与动态避障中文高清图。

只依赖项目已有的 Pillow + numpy，不新增第三方库；不修改 A/B/D 任何模块。
默认使用 AGV-A04 改后方案（《A04货架分层存取_分工改动清单》§0.3/§0.4/C1–C5）
与官方世界坐标地图（50×40，0.20 m/格，R=2）。
PyCharm 中右键直接运行本文件即可一键输出三张中文图：
- outputs/controller_result_dashboard.png：综合仪表盘（地图轨迹 + 误差 + 速度 + 状态机）
- outputs/controller_a04_result.png：A04 放/取箱交接门控、机构侧视、LiDAR 扇区与动态避障
- outputs/controller_random_targets.png：固定种子随机目标多轨迹验证
"""
import math
import random
import sys
from pathlib import Path as _FsPath

try:
    from PIL import Image, ImageDraw, ImageFont
except ImportError as exc:  # pragma: no cover - 项目 .venv 已安装 Pillow
    raise RuntimeError("可视化需要 Pillow，请使用项目 .venv 解释器运行") from exc

try:
    from .actuator import limit_velocity
    from .astar import astar_plan
    from .contracts import Velocity, cell_to_pose
    from .controller import integrate_pose, track_step
    from .controller_a04 import A04_SPEC, a04_params
    from .map_model import map_inflate
except ImportError:  # 在 PyCharm 中直接右键运行本文件时无父包，回退为绝对导入
    sys.path.insert(0, str(_FsPath(__file__).resolve().parent.parent))
    from modules.actuator import limit_velocity
    from modules.astar import astar_plan
    from modules.contracts import Velocity, cell_to_pose
    from modules.controller import integrate_pose, track_step
    from modules.controller_a04 import A04_SPEC, a04_params
    from modules.map_model import map_inflate

# 统一配色（浅色背景，打印/投屏均清晰）
_BG = (246, 248, 252)
_CARD = (255, 255, 255)
_BORDER = (216, 224, 234)
_INK = (30, 41, 59)
_SUB = (100, 116, 139)
_GRID = (232, 237, 243)
_OBSTACLE = (71, 85, 105)
_INFLATE = (191, 219, 254)
_FREE = (255, 255, 255)
_PATH = (234, 124, 45)      # A* 路径：橙
_TRACK = (37, 99, 235)      # 实际轨迹：蓝
_ERR_POS = (220, 38, 38)    # 位置误差：红
_ERR_HEAD = (234, 124, 45)  # 航向误差：橙
_VEL = (5, 150, 105)        # 线速度：绿
_OMEGA = (124, 58, 237)     # 角速度：紫
_WHEEL_L = (37, 99, 235)
_WHEEL_R = (217, 70, 239)
_TOL = (22, 163, 74)        # 容差线：绿
_INNER = (148, 163, 184)    # 内控线：灰
_STATE_COLORS = {
    "START": (148, 163, 184), "PLAN": (59, 130, 246), "DRIVE": (37, 99, 235),
    "RAISE": (14, 165, 233), "IDENTIFY": (234, 124, 45), "ALIGN": (124, 58, 237),
    "FORK": (217, 70, 239), "RETRACT": (59, 130, 246), "LOWER": (5, 150, 105),
    "ARM_DEPLOY": (234, 124, 45), "DROP": (5, 150, 105), "DONE": (22, 163, 74),
    "SAFE_STOP": (220, 38, 38),
}
_ACTION_COLORS = {
    "DRIVE": (37, 99, 235), "WAIT": (234, 179, 8),
    "REPLAN": (124, 58, 237), "RESUME": (5, 150, 105), "SAFE_STOP": (220, 38, 38),
}

_FONT_REG = "C:/Windows/Fonts/msyh.ttc"
_FONT_BOLD = "C:/Windows/Fonts/msyhbd.ttc"
_FONT_CACHE = {}


def _font(size, bold=False):
    key = (size, bold)
    if key not in _FONT_CACHE:
        path = _FONT_BOLD if bold else _FONT_REG
        try:
            _FONT_CACHE[key] = ImageFont.truetype(path, size)
        except OSError:
            _FONT_CACHE[key] = ImageFont.load_default()
    return _FONT_CACHE[key]


def _text(draw, xy, value, size=15, color=_INK, bold=False, anchor=None):
    draw.text(xy, str(value), font=_font(size, bold), fill=color, anchor=anchor)


def _wrap_angle(angle_rad):
    return (angle_rad + math.pi) % (2.0 * math.pi) - math.pi


def _panel(draw, box, title, subtitle=""):
    """画一张带标题的白色卡片，返回内部绘图区 (x, y, w, h)。"""
    x, y, w, h = box
    draw.rounded_rectangle([x, y, x + w, y + h], radius=10, fill=_CARD,
                           outline=_BORDER, width=1)
    _text(draw, (x + 16, y + 12), title, 17, _INK, True)
    if subtitle:
        _text(draw, (x + w - 16, y + 15), subtitle, 12, _SUB, anchor="ra")
    draw.line([(x + 14, y + 42), (x + w - 14, y + 42)], fill=_GRID, width=1)
    return x + 14, y + 50, w - 28, h - 62


def _a04_defaults():
    """AGV-A04 默认地图与参数（世界坐标）。"""
    from modules.d_a03_planning import GOAL, START, load_world_map

    grid, _ = load_world_map()
    params = a04_params(A04_SPEC)
    inflated = map_inflate(grid, params["inflation_radius_cells"])
    return grid, inflated, params, START, GOAL


def _draw_map(draw, box, result, grid, inflated, params, start, goal):
    """面板：室内地图 + R=2 膨胀带 + A* 路径 + 实际轨迹 + 行人轨迹 + 重规划路径。"""
    x, y, w, h = _panel(draw, box, "① 室内地图与轨迹跟踪",
                        "橙=A*规划路径  蓝=实际轨迹  紫=行人")
    H, W = len(grid), len(grid[0])
    res = params["resolution_m"]
    cell = max(8, min((w - 16) // W, (h - 38) // H))
    ox = x + (w - cell * W) // 2
    oy = y + (h - 38 - cell * H) // 2

    def px_of_cell(gx, gy):
        return ox + (gx + 0.5) * cell, oy + (H - 1 - gy + 0.5) * cell

    def px_of_meter(x_m, y_m):
        return ox + (x_m / res) * cell, oy + (H - y_m / res) * cell

    for gy in range(H):
        for gx in range(W):
            x0, y0 = ox + gx * cell, oy + (H - 1 - gy) * cell
            color = _OBSTACLE if grid[gy][gx] else (_INFLATE if inflated[gy][gx] else _FREE)
            draw.rectangle([x0, y0, x0 + cell - 1, y0 + cell - 1], fill=color)

    path = result.get("path") or []
    track = result.get("track") or []
    avoidance = result.get("avoidance") or {}
    if len(path) >= 2:
        draw.line([px_of_cell(*c) for c in path], fill=_PATH, width=2, joint="curve")
    for rp in avoidance.get("replanned_paths", []):
        pts = rp.get("path", []) if isinstance(rp, dict) else rp
        if len(pts) >= 2:
            draw.line([px_of_cell(*c) for c in pts], fill=_OMEGA, width=2)
    if len(track) >= 2:
        draw.line([px_of_meter(r["x_m"], r["y_m"]) for r in track],
                  fill=_TRACK, width=3, joint="curve")
    for hist in avoidance.get("pedestrian_tracks", []):
        pts = [px_of_meter(p["x_m"], p["y_m"]) for p in hist]
        if len(pts) >= 2:
            draw.line(pts, fill=(168, 85, 247), width=2)
        if pts:
            ex, ey = pts[-1]
            draw.ellipse([ex - 5, ey - 5, ex + 5, ey + 5], fill=(168, 85, 247))
    for cell_xy, color, label in ((start, (22, 163, 74), "起点"),
                                  (goal, (220, 38, 38), "终点")):
        cx, cy = px_of_cell(*cell_xy)
        r = max(4, cell // 3)
        draw.ellipse([cx - r, cy - r, cx + r, cy + r], fill=color, outline=_CARD, width=2)
        _text(draw, (cx, cy - r - 14), label, 11, color, True, anchor="mm")
    for r in track:
        if r.get("collision"):
            cx, cy = px_of_meter(r["x_m"], r["y_m"])
            draw.ellipse([cx - 5, cy - 5, cx + 5, cy + 5], fill=_ERR_POS)
    _text(draw, (ox, oy + cell * H + 6),
          f"AGV-A04 收拢 670×418 mm · 半对角线 394.85 mm · R={params['inflation_radius_cells']}"
          f"({params['inflation_radius_cells'] * res:.2f} m) · A* {len(path)-1 if path else 0} 步",
          11, _SUB)


def _tick_labels(values, fallback_fmt="{:.2f}"):
    """等分刻度用最少小数位显示：0.075 不再被写成 0.07。"""
    for d in (0, 1, 2, 3):
        if all(abs(v - round(v, d)) < 1e-6 for v in values):
            out = []
            for v in values:
                s = f"{v:.{d}f}"
                if "." in s:
                    s = s.rstrip("0").rstrip(".")
                out.append("0" if s in ("", "-0") else s)
            return out
    return [fallback_fmt.format(v) for v in values]


def _draw_series_panel(draw, box, title, subtitle, ts, series,
                       y_min, y_max, tol=None, inner=None, y_fmt="{:.2f}", unit="",
                       tol_label="任务书容差", inner_label="内部控制线", tol_neg=None):
    """折线面板：图例置于标题行右侧，绘图区只放曲线与容差/限幅虚线，避免重叠。"""
    x, y, w, h = _panel(draw, box, title, "")
    legend = [f"● {name} {values[-1]:.3f}{unit}" for name, _, values in series if values]
    total_w = sum(draw.textlength(s, font=_font(11, True)) + 14 for s in legend)
    lx = x + w - 16 - total_w
    for (_, color, _), label in zip([s for s in series if s[2]], legend):
        _text(draw, (lx, y + 15), label, 11, color, True)
        lx += draw.textlength(label, font=_font(11, True)) + 14
    if subtitle:
        # 副标题跟在标题右侧的标题行内（分隔线上方），不再压住绘图区顶部的刻度与曲线
        sx = x + draw.textlength(title, font=_font(17, True)) + 12
        if sx + draw.textlength(subtitle, font=_font(10)) < x + w - 16 - total_w - 12:
            _text(draw, (sx, y - 33), subtitle, 10, _SUB)

    pad_l, pad_r, pad_t, pad_b = 56, 16, 14, 26
    ax, ay, aw, ah = x + pad_l, y + pad_t, w - pad_l - pad_r, h - pad_t - pad_b
    t_max = max(ts[-1], 1e-6) if ts else 1.0
    draw.rectangle([ax, ay, ax + aw, ay + ah], fill=(252, 253, 255), outline=_BORDER, width=1)

    def px(t, v):
        return (ax + (t / max(t_max, 1e-6)) * aw,
                ay + ah - ((v - y_min) / max(y_max - y_min, 1e-6)) * ah)

    tick_vals = [y_min + (y_max - y_min) * k / 4 for k in range(5)]
    tick_txt = _tick_labels(tick_vals, y_fmt)
    for val, lab in zip(tick_vals, tick_txt):
        _, py = px(0, val)
        draw.line([(ax, py), (ax + aw, py)], fill=_GRID, width=1)
        _text(draw, (ax - 7, py), lab, 11, _SUB, anchor="rm")
    for k in range(5):
        t = t_max * k / 4
        tx, _ = px(t, y_min)
        draw.line([(tx, ay), (tx, ay + ah)], fill=_GRID, width=1)
        _text(draw, (tx, ay + ah + 5), f"{t:.1f}s", 11, _SUB, anchor="mt")

    refs = [(tol, _TOL, f"{tol_label} {tol:g}{unit}" if tol is not None else ""),
            (tol_neg, _TOL, f"-{abs(tol_neg):g}{unit}" if tol_neg is not None else ""),
            (inner, _INNER, f"{inner_label} {inner:g}{unit}" if inner is not None else "")]
    for level, color, tag in refs:
        if level is None or not tag or not (y_min <= level <= y_max):
            continue
        _, py = px(0, level)
        for sx in range(int(ax), int(ax + aw), 12):
            draw.line([(sx, py), (min(sx + 6, ax + aw), py)], fill=color, width=2)
        tw = draw.textlength(tag, font=_font(10)) + 8
        ty = py - 15 if py > ay + 24 else py + 3
        draw.rectangle([ax + aw - tw - 3, ty - 1, ax + aw - 1, ty + 13], fill=(252, 253, 255))
        _text(draw, (ax + aw - 5, ty), tag, 10, color, anchor="ra")

    for _, color, values in series:
        pts = [px(t, min(max(v, y_min), y_max)) for t, v in zip(ts, values)]
        if len(pts) >= 2:
            draw.line(pts, fill=color, width=2, joint="curve")
    return x, y, w, h


def _draw_state_timeline(draw, box, logs, t_max):
    """状态机流转时间轴，按连续状态段着色并标持续时长。"""
    x, y, w, h = _panel(draw, box, "⑤ 状态机流转（START→…→DONE / SAFE_STOP）",
                        "按 state_log.csv 连续状态段绘制")
    if not logs:
        _text(draw, (x + 20, y + 80), "无状态日志", 14, _SUB)
        return
    segments = []
    for row in logs:
        st, t = row["state"], row["time_s"]
        if segments and segments[-1][0] == st:
            segments[-1][2] = t
        else:
            segments.append([st, t, t])
    total = max(segments[-1][2] - segments[0][1], 1e-6)
    ax, ay, aw, bar_h = x + 16, y + 64, w - 32, 46
    draw.rounded_rectangle([ax, ay, ax + aw, ay + bar_h], radius=6, fill=_GRID)
    cursor = ax
    for st, t0, t1 in segments:
        seg_w = max(3, (t1 - t0) / total * aw)
        color = _STATE_COLORS.get(st, _SUB)
        draw.rectangle([cursor, ay, cursor + seg_w - 1, ay + bar_h], fill=color)
        if seg_w > 50:
            _text(draw, (cursor + seg_w / 2, ay + bar_h / 2), st, 11, _CARD, True, anchor="mm")
        cursor += seg_w
    counts = {}
    for st, t0, t1 in segments:
        counts.setdefault(st, [0, 0.0])
        counts[st][0] += 1
        counts[st][1] += t1 - t0
    lx, ly = ax, ay + bar_h + 16
    for st, (cnt, dur) in counts.items():
        color = _STATE_COLORS.get(st, _SUB)
        draw.rounded_rectangle([lx, ly + 2, lx + 12, ly + 14], radius=3, fill=color)
        _text(draw, (lx + 18, ly), f"{st} ×{cnt}  {dur:.2f}s", 11, _INK)
        lx += 150
        if lx > x + w - 160:
            lx, ly = ax, ly + 22
    zero_states = [st for st, (_, dur) in counts.items() if dur <= 1e-9]
    note = (f"  |  {len(zero_states)} 个状态为单步内瞬时切换（记 0.00s，见色条右端细条）"
            if len(zero_states) >= 3 else "")
    _text(draw, (ax, y + h - 20),
          f"总仿真时长 {total:.2f}s  |  日志条目 {len(logs)}  |  终态 {logs[-1]['next']}{note}", 11, _SUB)


def render_dashboard(result, out_png, grid=None, inflated=None, params=None,
                     start=None, goal=None):
    """综合仪表盘：地图轨迹、位置/航向误差、速度与状态机，返回指标字典。"""
    _g, _inf, _p, _s, _goal_default = _a04_defaults()
    params = params if params is not None else _p
    grid = grid if grid is not None else _g
    inflated = inflated if inflated is not None else map_inflate(
        grid, params["inflation_radius_cells"])
    if start is None or goal is None:
        start, goal = _s, _goal_default

    res = params["resolution_m"]
    track = result.get("track") or []
    logs = result.get("logs") or []
    path = result.get("path") or []
    state = result.get("state", "UNKNOWN")
    goal_pose = cell_to_pose(goal, res)
    # 与 render_a04_result 同口径：A04 任务目标航向为 −π/2（朝南正对 B 排货架），
    # 存在 a04_mission.goal_theta_rad 时优先读取，避免按默认 0° 误判 ~90° 航向误差。
    goal_theta = float((result.get("a04_mission") or {}).get(
        "goal_theta_rad", result.get("goal_theta_rad", 0.0)))
    ts = [r["time_s"] for r in track]
    pos_err = [math.hypot(r["x_m"] - goal_pose.x_m, r["y_m"] - goal_pose.y_m) for r in track]
    head_err = [abs(math.degrees(_wrap_angle(goal_theta - r["theta_rad"]))) for r in track]
    v_list = [r["v_mps"] for r in track]
    om_list = [r["omega_radps"] for r in track]
    left = [r["left_mps"] for r in track]
    right = [r["right_mps"] for r in track]
    av_stats = (result.get("avoidance") or {}).get("stats", {})
    collisions = av_stats.get("total_collisions", sum(bool(r["collision"]) for r in track))
    elapsed = ts[-1] if ts else 0.0
    p_err, h_err = (pos_err[-1], head_err[-1]) if track else (0.0, 0.0)
    ok = state == "DONE" and collisions == 0 and p_err <= 0.10 and h_err <= 5.0

    W, H = 1800, 1260
    img = Image.new("RGB", (W, H), _BG)
    draw = ImageDraw.Draw(img)
    draw.rectangle([0, 0, W, 66], fill=(30, 41, 59))
    _text(draw, (28, 16), "AGV-A04 控制模块 · 运行结果可视化", 24, _CARD, True)
    _text(draw, (W - 28, 24), "C 陈席熠 | R=2 收拢包络 · 分层放箱/取箱交接 | 数据源：outputs/a04_mission.json",
          13, (203, 213, 225), anchor="ra")

    cards = [
        ("任务终态", state, (22, 163, 74) if ok else (220, 38, 38)),
        ("A* 路径点", f"{len(path)} 点", _INK),
        ("轨迹步数", f"{len(track)} 步", _INK),
        ("碰撞次数", f"{collisions}", (22, 163, 74) if collisions == 0 else (220, 38, 38)),
        ("行驶耗时", f"{elapsed:.2f} s", _INK),
        ("位置误差", f"{p_err:.4f} m", _TOL if p_err <= 0.10 else _ERR_POS),
        ("航向误差", f"{h_err:.3f}°", _TOL if h_err <= 5.0 else _ERR_POS),
        ("对接精度", "PASS" if ok else "FAIL", (22, 163, 74) if ok else (220, 38, 38)),
    ]
    cw = (W - 56 - 7 * 12) / 8
    for i, (label, val, color) in enumerate(cards):
        cx = 28 + i * (cw + 12)
        draw.rounded_rectangle([cx, 82, cx + cw, 152], radius=8, fill=_CARD,
                               outline=_BORDER, width=1)
        _text(draw, (cx + 14, 92), label, 12, _SUB)
        _text(draw, (cx + 14, 112), val, 20 if len(str(val)) <= 8 else 17, color, True)

    _draw_map(draw, (28, 168, 860, 560), result, grid, inflated, params, start, goal)
    vmax = params["max_linear_speed_mps"]
    wmax = params["max_angular_speed_radps"]
    _draw_series_panel(draw, (904, 168, 868, 268), "② 位置误差收敛", "目标格中心 → 终点",
                       ts, [("位置误差", _ERR_POS, pos_err)], 0.0, 0.30,
                       tol=0.10, inner=0.05, y_fmt="{:.2f}", unit=" m",
                       tol_label="任务书", inner_label="内控")
    _draw_series_panel(draw, (904, 460, 868, 268), "③ 航向误差收敛", "theta_rad → goal_theta_rad",
                       ts, [("航向误差", _ERR_HEAD, head_err)], 0.0, 180.0,
                       tol=5.0, inner=3.0, y_fmt="{:.0f}", unit="°",
                       tol_label="任务书", inner_label="内控")
    _draw_series_panel(draw, (28, 744, 860, 240), "④ 线速度与左右轮速", "差速执行器输出",
                       ts, [("v", _VEL, v_list), ("左轮", _WHEEL_L, left),
                            ("右轮", _WHEEL_R, right)],
                       0.0, max(0.25, vmax * 1.25), tol=vmax, y_fmt="{:.2f}", unit=" m/s",
                       tol_label="限幅 v_max")
    _draw_series_panel(draw, (28, 1000, 860, 232), "⑤ 角速度与限幅", "K_omega=4.0, 20°转向死区",
                       ts, [("ω", _OMEGA, om_list)],
                       -wmax * 1.25, wmax * 1.25, tol=wmax, tol_neg=-wmax,
                       y_fmt="{:.2f}", unit=" rad/s", tol_label="限幅 +ω_max")
    _draw_state_timeline(draw, (904, 744, 868, 488), logs, elapsed)
    _text(draw, (28, H - 24),
          f"判定标准：DONE、碰撞 0、位置误差 ≤0.10 m、航向误差 ≤5°  |  "
          f"内控余量 0.05 m / 3°  |  参数 res={res:.2f}m  v_max={vmax:.2f}m/s  ω_max={wmax:.1f}rad/s  Δt={params['dt_s']:.2f}s",
          11, _SUB)
    out = _FsPath(out_png)
    out.parent.mkdir(parents=True, exist_ok=True)
    img.save(str(out))
    return {"state": state, "steps": len(track), "path_len": len(path),
            "collisions": collisions, "elapsed_s": elapsed,
            "position_error_m": p_err, "heading_error_deg": h_err, "pass": ok,
            "image": str(out)}


def _draw_a04_mechanism(draw, box, exec_audit):
    """A04 升降托台 + 伸缩货叉落箱交接侧视（清单 §0.3/§0.4 几何）。"""
    x, y, w, h = _panel(draw, box, "④ A04 升降/伸叉落箱交接侧视",
                        "蓝=门架/托台  橙=空叉(已脱开)  灰=层板与叉槽")
    base_y = y + h - 64
    scale = (h - 125) / 2136.0
    mast_x = x + 95
    # 2136 mm 双导柱门架
    draw.rectangle([mast_x - 12, base_y - 2136 * scale, mast_x + 12, base_y],
                   fill=(148, 163, 184))
    draw.rectangle([mast_x - 42, base_y - 2136 * scale, mast_x + 42,
                    base_y - 2136 * scale + 14], fill=(37, 99, 235))
    # 670×418 低底盘与四轮
    draw.rounded_rectangle([mast_x - 90, base_y - 26, mast_x + 200, base_y],
                           radius=8, fill=(37, 99, 235))
    for wx in (mast_x - 55, mast_x + 165):
        draw.ellipse([wx - 18, base_y - 20, wx + 18, base_y + 16], fill=_INK)
    # 叉唇让位规则：落箱 lift=H−490 时叉唇顶 H+12 会钩住层板上料箱，
    # 空叉水平收回前须先降 14 mm 至让位位 lift_clear=H−504（叉唇顶 H−2）
    lift_scan = exec_audit.get("target_lift_scan_mm", 1330.0)
    lift_release = exec_audit.get("target_lift_release_mm", lift_scan - 20.0)
    lift_clear = exec_audit.get("target_lift_clear_mm", lift_release - 14.0)
    shelf_y = base_y - (478.0 + lift_scan - 8.0) * scale  # 层板顶 = H
    fork_y = base_y - (478.0 + lift_clear) * scale        # 叉齿底 = H−26，叉唇顶 = H−2
    shelf_x = mast_x + 195
    # 层板 + 叉槽断面（Rev.2 层深 500 mm，槽长 500 mm 贯通）
    draw.rectangle([shelf_x, shelf_y, shelf_x + 210, shelf_y + 10], fill=_OBSTACLE)
    draw.rectangle([shelf_x + 2, shelf_y + 2, shelf_x + 190, shelf_y + 8],
                   fill=(148, 163, 184))
    _text(draw, (shelf_x + 210, shelf_y - 24),
          f"目标层 {exec_audit.get('layer', 'L6')} · 层板承托", 12, _SUB, anchor="rs")
    # 托台与已脱开的空叉（让位位叉唇顶低于层板顶 2 mm，安全收回）
    draw.rectangle([mast_x - 16, fork_y - 12, mast_x + 66, fork_y + 12], fill=(37, 99, 235))
    draw.rectangle([mast_x + 66, fork_y - 6, shelf_x + 130, fork_y + 6], fill=_PATH)
    # 料箱已落在层板上（底=H），空叉收回后不带动料箱
    draw.rectangle([shelf_x + 100, shelf_y - 62, shelf_x + 185, shelf_y],
                   fill=(59, 130, 246), outline=_INK)
    _text(draw, (shelf_x + 142, shelf_y - 70), "料箱留在层板", 11, _INK, True, anchor="ms")
    _text(draw, (mast_x + 110, fork_y + 16), "先降 14 至让位位 H−504 再收叉",
          11, _PATH, anchor="mt")
    _text(draw, (x + 8, base_y + 22),
          f"扫码/伸叉 lift={lift_scan:.0f} mm · 降 20 落箱 lift={lift_release:.0f} mm · "
          f"再降 14 让位 lift={lift_clear:.0f} mm · "
          f"Fork_X 670 mm（两级 390+280）· 进架 102/390 mm · 槽长 500 贯通 · 槽余量 ±3 mm",
          10, _SUB)


def _draw_lidar_sector(draw, box, lidar):
    """车头 LiDAR 19 射线 / 180° 扇区观测。"""
    x, y, w, h = _panel(draw, box, "⑤ 车头 LiDAR 前向扇区", "19 射线 · FOV 180°")
    cx, cy = x + w // 2, y + h - 34
    radius = min(w // 2 - 60, h - 70)
    max_range = lidar.get("max_range_m") or 2.5
    for frac in (0.25, 0.50, 0.75, 1.0):
        r = radius * frac
        draw.arc([cx - r, cy - r, cx + r, cy + r], 180, 360, fill=_GRID, width=1)
        _text(draw, (cx + 6, cy - r), f"{max_range * frac:.1f}m", 10, _SUB)
    for deg in (-90, -45, 0, 45, 90):
        rad = math.radians(deg)
        draw.line([(cx, cy), (cx + radius * math.sin(rad), cy - radius * math.cos(rad))],
                  fill=_GRID, width=1)
    for ray in lidar.get("rays", []):
        rad = math.radians(ray["angle_deg"])
        rr = radius * min(ray["range_m"], max_range) / max_range
        ex, ey = cx + rr * math.sin(rad), cy - rr * math.cos(rad)
        color = _ERR_POS if ray["hit"] == "pedestrian" else (
            _OBSTACLE if ray["hit"] == "wall" else _INFLATE)
        draw.line([(cx, cy), (ex, ey)], fill=color, width=2)
        if ray["hit"] != "none":
            draw.ellipse([ex - 3, ey - 3, ex + 3, ey + 3], fill=color)
    draw.ellipse([cx - 6, cy - 6, cx + 6, cy + 6], fill=_TRACK)
    _text(draw, (cx, cy + 6), "A04 车头 LiDAR", 10, _SUB, anchor="mt")


def render_a04_result(result, out_png, grid=None, inflated=None, params=None,
                      start=None, goal=None, spec=None, cfg=None):
    """A04 专项结果：分层交接门控、机构侧视、LiDAR 扇区、动态避障与如实边界。"""
    _g, _inf, _p, _s, _goal_default = _a04_defaults()
    params = params if params is not None else _p
    grid = grid if grid is not None else _g
    inflated = inflated if inflated is not None else map_inflate(
        grid, params["inflation_radius_cells"])
    if start is None or goal is None:
        start, goal = _s, _goal_default

    res = params["resolution_m"]
    track = result.get("track") or []
    logs = result.get("logs") or []
    path = result.get("path") or []
    avoidance = result.get("avoidance") or {}
    stats = avoidance.get("stats", {})
    exec_audit = result.get("a04_execution") or {}
    gates = exec_audit.get("gates", {})
    timeline = exec_audit.get("timeline", [])
    lidar = result.get("lidar_check") or {}
    stow = result.get("cargo_stow_check") or {}
    goal_pose = cell_to_pose(goal, res)
    last = track[-1] if track else {"x_m": 0.0, "y_m": 0.0, "theta_rad": 0.0}
    p_err = math.hypot(last["x_m"] - goal_pose.x_m, last["y_m"] - goal_pose.y_m)
    # 终点航向取本次任务目标航向（B1 前对接位为 −π/2 朝南正对 B 排货架），缺省 0
    goal_theta = float((result.get("a04_mission") or {}).get(
        "goal_theta_rad", result.get("goal_theta_rad", 0.0)))
    h_err = abs(math.degrees(_wrap_angle(last["theta_rad"] - goal_theta)))
    collisions = stats.get("total_collisions", sum(bool(r["collision"]) for r in track))
    ok = (result.get("state") == "DONE" and collisions == 0 and p_err <= 0.10
          and h_err <= 5.0 and bool(exec_audit.get("all_gates_pass"))
          and bool(stow.get("ok")) and bool(lidar.get("lidar_clear")))

    W, H = 1800, 1500
    img = Image.new("RGB", (W, H), _BG)
    draw = ImageDraw.Draw(img)
    draw.rectangle([0, 0, W, 88], fill=(30, 58, 95))
    _text(draw, (28, 15), "AGV-A04 升降托台 + 伸缩货叉 · 分层放箱/取箱交接与运行验证", 26, _CARD, True)
    _text(draw, (28, 55),
          "收拢 670×418 mm · R=2 原地图可达 · Lift_Y −210..+1340 mm（含叉唇让位位） · Fork_X 670 mm（390+280）· "
          "降 20 落箱/空叉收叉 · 麦轮横移精对准 ≤±3 mm · LiDAR 19 射线",
          13, (203, 213, 225))
    _text(draw, (W - 28, 34), "C 控制模块 · 对齐 A04 分工改动清单 §0.3/§0.4/C1–C5", 14, (203, 213, 225), anchor="rm")

    cards = [
        ("任务终态", result.get("state", "-"), "DONE 达标" if ok else "需复核",
         _TOL if ok else _ERR_POS),
        ("到位精度", f"{p_err:.4f} m / {h_err:.2f}°", "≤0.10 m / ≤5°", _TRACK),
        ("动态碰撞", str(collisions), "行人 + 静态均 0",
         _TOL if collisions == 0 else _ERR_POS),
        ("最小行人距", f"{stats.get('min_pedestrian_distance_m', '-')} m",
         f"停等 {stats.get('wait_time_s', 0):.2f}s · 重规划 {stats.get('replan_count', 0)} 次", _OMEGA),
        ("收拢姿态门控", "允许行驶" if stow.get("ok") else "禁止/SAFE_STOP",
         "货叉缩回 · 托台低位 · 限幅 · LiDAR 净空", _VEL if stow.get("ok") else _ERR_POS),
        ("分层交接门控", "全部通过" if exec_audit.get("all_gates_pass") else "存在拒绝",
         "降20落箱 → 空叉收叉 → 复位 STOW",
         _VEL if exec_audit.get("all_gates_pass") else _ERR_POS),
    ]
    card_w = (W - 40 - 5 * 12) // 6
    for i, (label, value, sub, color) in enumerate(cards):
        cx = 20 + i * (card_w + 12)
        draw.rounded_rectangle([cx, 102, cx + card_w, 212], radius=10, fill=_CARD,
                               outline=_BORDER, width=1)
        draw.rectangle([cx, 102, cx + card_w, 107], fill=color)
        _text(draw, (cx + 14, 116), label, 12, _SUB, True)
        _text(draw, (cx + 14, 140), value, 18, color, True)
        _text(draw, (cx + 14, 180), sub, 10, _SUB)

    _draw_map(draw, (20, 226, 900, 560), result, grid, inflated, params, start, goal)
    ts = [r["time_s"] for r in track]
    pos_vals = [math.hypot(r["x_m"] - goal_pose.x_m, r["y_m"] - goal_pose.y_m) for r in track]
    head_vals = [abs(math.degrees(_wrap_angle(r["theta_rad"]))) for r in track]
    _draw_series_panel(draw, (936, 226, 844, 270), "② 位置误差收敛", "终点格中心 → 到位",
                       ts, [("位置误差", _ERR_POS, pos_vals)], 0.0, 0.30,
                       tol=0.10, inner=0.05, y_fmt="{:.2f}", unit=" m",
                       tol_label="任务书", inner_label="内控")
    _draw_series_panel(draw, (936, 516, 844, 270), "③ 航向误差收敛", "theta_rad → 0°",
                       ts, [("航向误差", _ERR_HEAD, head_vals)], 0.0, 180.0,
                       tol=5.0, inner=3.0, y_fmt="{:.0f}", unit="°",
                       tol_label="任务书", inner_label="内控")
    _draw_a04_mechanism(draw, (20, 806, 900, 390), exec_audit)
    _draw_lidar_sector(draw, (936, 806, 844, 390), lidar)

    # 七相位交接门控条 + 状态机流转 + 如实边界
    px, py, pw, ph = _panel(draw, (20, 1216, 1760, 250),
                            "⑥ A04 放箱/取箱交接门控核对与如实边界",
                            "任一相位拒绝立即 SAFE_STOP · 输出原因码 · 软件门控不等于安全认证")
    names = ["RAISE", "IDENTIFY", "ALIGN", "FORK", "LOWER", "RETRACT", "RESET"]
    bw = (pw - 20) / len(names)
    for i, name in enumerate(names):
        ok_g = bool(gates.get(name, False))
        bx = px + i * bw
        draw.rounded_rectangle([bx, py + 8, bx + bw - 10, py + 62], radius=8,
                               fill=(220, 252, 231) if ok_g else (254, 226, 226),
                               outline=_TOL if ok_g else _ERR_POS, width=2)
        _text(draw, (bx + (bw - 10) / 2, py + 16), name, 13, _INK, True, anchor="mt")
        _text(draw, (bx + (bw - 10) / 2, py + 38), "PASS" if ok_g else "FAIL", 13,
              _TOL if ok_g else _ERR_POS, True, anchor="mt")
    handoff = exec_audit.get("handoff") or {}
    geom = handoff.get("geometry") or {}
    _text(draw, (px + 4, py + 74),
          f"伸叉 lift {exec_audit.get('target_lift_scan_mm', '-')} mm → 落箱 lift "
          f"{exec_audit.get('target_lift_release_mm', '-')} mm · Fork_X "
          f"{exec_audit.get('fork_stroke_mm', '-')} mm · 横移余差 "
          f"{exec_audit.get('lateral_residual_mm', '-')} mm (≤±3 mm, {exec_audit.get('lateral_iterations', '-')} 步 ×0.05) · "
          f"料箱在层板 {handoff.get('tote_on_shelf', '-')} · LiDAR 净空 {lidar.get('lidar_clear', '-')}",
          12, _INK, True)
    _text(draw, (px + 4, py + 100),
          f"C3 对接与交接：面距 500 mm · 叉槽宽 {geom.get('slot_width_mm', '-')} mm / "
          f"单侧余量 {geom.get('single_side_margin_mm', '-')} mm · 槽长 {geom.get('slot_length_mm', '-')} mm ≥ "
          f"进架 {geom.get('fork_penetration_mm', '-')} mm · 料箱实心支承 "
          f"{geom.get('shelf_support_mm', '-')} mm",
          11, _INK)
    _text(draw, (px + 4, py + 124),
          "关键相位：" + ("；".join(f"{t['phase']} {t['reason']}" for t in timeline[-3:])
                       if timeline else "—"),
          10, _SUB)
    _text(draw, (px + 4, py + 146),
          "边界：C 侧按清单与 A Rev.2 参数实现交接时序与解析门控；质量/质心、门架屈曲、货叉挠度、防坠制动与整机倾覆校核尚未落地；"
          "相机无 FOV/实测标定；D 侧已按 Rev.2 复核 60 个对接格、放箱 30/30、取放往返 60/60（软件门控，非实物取放验证）。",
          10, _SUB)
    _text(draw, (px + 4, py + 168),
          "依据：A04货架分层存取_分工改动清单.docx §0.3/§0.4/C1–C5 + A_Cainiao_AGV/parameters_tote.json；"
          "图源：outputs/a04_mission.json；状态流：" + " → ".join(
              dict.fromkeys(r["state"] for r in logs)),
          10, _SUB)
    out = _FsPath(out_png)
    out.parent.mkdir(parents=True, exist_ok=True)
    img.save(str(out))
    return {"state": result.get("state"), "collisions": collisions, "ok": ok,
            "wait_time_s": stats.get("wait_time_s", 0.0),
            "replan_count": stats.get("replan_count", 0),
            "min_pedestrian_distance_m": stats.get("min_pedestrian_distance_m"),
            "position_error_m": p_err, "image": str(out)}


def _draw_mini_map(draw, box, grid, inflated, start, goal, path, traj,
                   title, subtitle, res):
    x, y, w, h = _panel(draw, box, title, "")
    H, W = len(inflated), len(inflated[0])
    cell = max(5, min((w - 20) // W, (h - 82) // H))
    ox = x + (w - cell * W) // 2
    oy = y + 46
    for gy in range(H):
        for gx in range(W):
            x0, y0 = ox + gx * cell, oy + (H - 1 - gy) * cell
            color = _OBSTACLE if grid[gy][gx] else (_INFLATE if inflated[gy][gx] else _FREE)
            draw.rectangle([x0, y0, x0 + cell - 1, y0 + cell - 1], fill=color)

    def pc(gx, gy):
        return ox + (gx + 0.5) * cell, oy + (H - 1 - gy + 0.5) * cell

    def pm(x_m, y_m):
        return ox + (x_m / res) * cell, oy + (H - y_m / res) * cell

    if len(path) >= 2:
        draw.line([pc(*c) for c in path], fill=_PATH, width=max(2, cell // 3), joint="curve")
    if len(traj) >= 2:
        draw.line([pm(a, b) for a, b in traj], fill=_TRACK, width=max(2, cell // 4), joint="curve")
    for c, color in ((start, (22, 163, 74)), (goal, (220, 38, 38))):
        cx, cy = pc(*c)
        r = max(4, cell // 2)
        draw.ellipse([cx - r, cy - r, cx + r, cy + r], fill=color, outline=_CARD, width=1)
    _text(draw, (x + 16, y + h - 26), subtitle, 12, _SUB)


def render_random_targets(out_png, count=4, seed=20261225, params=None):
    """固定种子随机目标跟踪可视化：2×2 小地图 + 误差汇总，验证 T2 多目标精度。"""
    _g, _inf, _p, start, _ = _a04_defaults()
    params = params if params is not None else _p
    res, dt = params["resolution_m"], params["dt_s"]
    max_v, max_omega = params["max_linear_speed_mps"], params["max_angular_speed_radps"]
    grid = _g
    inflated = map_inflate(grid, params["inflation_radius_cells"])
    H, W = len(inflated), len(inflated[0])
    rng = random.Random(seed)
    candidates = [(x, y) for y in range(H) for x in range(W)
                  if inflated[y][x] == 0 and (x, y) != start]
    goals = []
    for _ in range(400):
        g = rng.choice(candidates)
        if g not in goals:
            goals.append(g)
        if len(goals) >= count:
            break
    panel_size = (430, 430)
    W_img = 28 * 2 + panel_size[0] * 2 + 24
    H_img = 170 + panel_size[1] * 2 + 24 + 70
    img = Image.new("RGB", (W_img, H_img), _BG)
    draw = ImageDraw.Draw(img)
    draw.rectangle([0, 0, W_img, 66], fill=(30, 41, 59))
    _text(draw, (28, 16), "AGV-A04 随机目标多轨迹验证（T2 直观佐证）", 24, _CARD, True)
    _text(draw, (W_img - 28, 24), f"固定种子 seed={seed}，可复现  |  只调用 C 控制模块",
          13, (203, 213, 225), anchor="ra")
    _text(draw, (28, 84), "橙=A* 路径  蓝=实际轨迹  绿=起点  红=随机终点；每个目标单独验证零碰撞与位置/航向精度",
          13, _SUB)

    summaries = []
    for i, goal in enumerate(goals):
        col, row = i % 2, i // 2
        bx = 28 + col * (panel_size[0] + 24)
        by = 112 + row * (panel_size[1] + 16)
        path = astar_plan(inflated, start, goal)
        pose = cell_to_pose(start, res)
        idx, t, col_n = 0, 0.0, 0
        traj = []
        while t < 180.0:
            r = track_step(pose, path, idx, res, dt, max_v, max_omega, 0.0)
            idx = r.waypoint_index
            cmd = limit_velocity(r.velocity, max_v, max_omega)
            if r.arrived:
                cmd = Velocity()
            pose = integrate_pose(pose, cmd.v_mps, cmd.omega_radps, dt)
            gx, gy = int(pose.x_m // res), int(pose.y_m // res)
            if (gx < 0 or gy < 0 or gy >= H or gx >= W or inflated[gy][gx] != 0):
                col_n += 1
            traj.append((pose.x_m, pose.y_m))
            t += dt
            if r.arrived:
                break
        gp = cell_to_pose(goal, res)
        p_err = math.hypot(pose.x_m - gp.x_m, pose.y_m - gp.y_m)
        h_err = abs(math.degrees(_wrap_angle(pose.theta_rad)))
        summaries.append((goal, r.arrived, col_n, p_err, h_err, t))
        _draw_mini_map(draw, (bx, by, panel_size[0], panel_size[1]),
                       grid, inflated, start, goal, path, traj,
                       f"目标{i + 1} {goal}  {'PASS' if (r.arrived and col_n == 0 and p_err <= .10 and h_err <= 5) else 'FAIL'}",
                       f"误差 {p_err:.4f}m / {h_err:.2f}°  碰撞 {col_n}  耗时 {t:.2f}s", res)

    sy = H_img - 58
    _text(draw, (28, sy),
          f"汇总：{sum(1 for s in summaries if s[1] and s[2] == 0 and s[3] <= .10 and s[4] <= 5)}/{len(summaries)} 达标  "
          f"|  最大位置误差 {max(s[3] for s in summaries):.4f} m  "
          f"|  最大航向误差 {max(s[4] for s in summaries):.2f}°  "
          f"|  判定：位置≤0.10m、航向≤5°、零碰撞",
          13, _INK, True)
    out = _FsPath(out_png)
    out.parent.mkdir(parents=True, exist_ok=True)
    img.save(str(out))
    return summaries


if __name__ == "__main__":
    """PyCharm 直接右键运行：生成 A04 端到端实测数据并一键输出三张中文图。"""
    from modules.controller_a04_mission import run_a04_mission

    root = _FsPath(__file__).resolve().parent.parent
    out_dir = root / "outputs"
    result, metrics = run_a04_mission(draw=False)
    grid, inflated, params, start, goal = _a04_defaults()
    dash = render_dashboard(result, out_dir / "controller_result_dashboard.png",
                            grid, inflated, params, start, goal)
    print(f"综合仪表盘：{dash['image']}  判定={'PASS' if dash['pass'] else 'FAIL'}")
    a04 = render_a04_result(result, out_dir / "controller_a04_result.png",
                            grid, inflated, params, start, goal)
    print(f"A04 专项图：{a04['image']}  判定={'PASS' if a04['ok'] else 'FAIL'}")
    summaries = render_random_targets(out_dir / "controller_random_targets.png", params=params)
    print(f"随机目标图：{out_dir / 'controller_random_targets.png'}")
    for i, (goal, arrived, col, pe, he, t) in enumerate(summaries, 1):
        print(f"  随机目标{i} {goal}: 到达={arrived} 碰撞={col} 位置误差={pe:.4f}m "
              f"航向误差={he:.2f}° 耗时={t:.2f}s")
    assert dash["pass"] and a04["ok"], "AGV-A04 正式任务验证未达标"
    assert all(s[1] and s[2] == 0 and s[3] <= 0.10 and s[4] <= 5.0 for s in summaries), \
        "随机目标跟踪未全部达标"
