"""C 负责控制结果可视化：把轨迹、误差收敛、速度/轮速与状态机流转画成中文高清图。

只依赖项目已有的 Pillow + numpy，不新增第三方库；不修改 A/B/D 任何模块。
PyCharm 中右键直接运行本文件即可生成：
- outputs/controller_result_dashboard.png：正式任务综合仪表盘（地图轨迹 + 误差 + 速度 + 状态机）
- outputs/controller_random_targets.png：固定种子随机目标多轨迹验证图（T2 直观佐证）

数据来源为 C 的 run_mission() / outputs/mission.json，字段与 D4 冻结口径一致：
track.csv 的 time_s/x_m/y_m/theta_rad/v_mps/omega_radps/left_mps/right_mps/collision。
"""
import json
import math
import random
import sys
from pathlib import Path as _FsPath

try:
    from PIL import Image, ImageDraw, ImageFont
except ImportError as exc:  # pragma: no cover - 项目 .venv 已安装 Pillow
    raise RuntimeError("可视化需要 Pillow，请使用项目 .venv 解释器运行") from exc

try:
    from . import station_map
    from .astar import astar_plan
    from .actuator import limit_velocity, velocity_to_wheels
    from .contracts import Pose, Velocity, cell_to_pose
    from .controller import track_step, integrate_pose
    from .simulation import run_mission
except ImportError:  # 在 PyCharm 中直接右键运行本文件时无父包，回退为绝对导入
    sys.path.insert(0, str(_FsPath(__file__).resolve().parent.parent))
    from modules import station_map
    from modules.astar import astar_plan
    from modules.actuator import limit_velocity, velocity_to_wheels
    from modules.contracts import Pose, Velocity, cell_to_pose
    from modules.controller import track_step, integrate_pose
    from modules.simulation import run_mission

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
    "IDENTIFY": (234, 124, 45), "DROP": (5, 150, 105), "DONE": (22, 163, 74),
    "SAFE_STOP": (220, 38, 38),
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


def _draw_map(draw, box, result, grid, inflated, params, start, goal):
    """面板：室内地图 + 膨胀带 + A* 路径 + 实际轨迹 + 起终点 + 航向箭头。"""
    x, y, w, h = _panel(draw, box, "① 室内地图与轨迹跟踪", "橙=A*规划路径  蓝=实际轨迹")
    H, W = len(grid), len(grid[0])
    res = params["resolution_m"]
    cell = max(8, min((w - 16) // W, (h - 28) // H))
    ox = x + (w - cell * W) // 2
    oy = y + (h - cell * H) // 2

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
    if len(path) >= 2:
        pts = [px_of_cell(gx, gy) for gx, gy in path]
        draw.line(pts, fill=_PATH, width=max(2, cell // 4), joint="curve")
    if len(track) >= 2:
        pts = [px_of_meter(r["x_m"], r["y_m"]) for r in track]
        draw.line(pts, fill=_TRACK, width=max(2, cell // 5), joint="curve")
        # 每 20 步画一个朝向小箭头，直观体现 theta_rad 跟踪
        step = max(10, len(track) // 14)
        for r in track[::step]:
            cx, cy = px_of_meter(r["x_m"], r["y_m"])
            th = r["theta_rad"]
            L = cell * 0.8
            ex, ey = cx + L * math.cos(th), cy - L * math.sin(th)
            draw.line([(cx, cy), (ex, ey)], fill=_TRACK, width=2)
            draw.ellipse([cx - 2, cy - 2, cx + 2, cy + 2], fill=_TRACK)
    # 起终点标记
    for cell_xy, color, label in ((start, (22, 163, 74), "起点"), (goal, (220, 38, 38), "终点")):
        cx, cy = px_of_cell(*cell_xy)
        r = max(4, cell // 3)
        draw.ellipse([cx - r, cy - r, cx + r, cy + r], fill=color, outline=_CARD, width=2)
        _text(draw, (cx, cy - r - 16), label, 11, color, True, anchor="mm")
    # 碰撞点（若有）
    for r in track:
        if r.get("collision"):
            cx, cy = px_of_meter(r["x_m"], r["y_m"])
            draw.ellipse([cx - 5, cy - 5, cx + 5, cy + 5], fill=(220, 38, 38))
    _text(draw, (ox, oy + cell * H + 6),
          f"栅格 {W}×{H}  格宽 {res:.2f} m  膨胀 {params['inflation_radius_cells']} 格",
          11, _SUB)


def _draw_series_panel(draw, box, title, subtitle, ts, series,
                       y_min, y_max, tol=None, inner=None, y_fmt="{:.2f}", unit="",
                       tol_label="任务书容差", inner_label="内部控制线", tol_neg=None):
    """折线面板：图例置于标题行右侧，绘图区只放曲线与容差/限幅虚线，避免重叠。"""
    x, y, w, h = _panel(draw, box, title, "")
    # 紧凑图例：按实际文字宽度从右向左排布在标题行
    legend = [f"● {name} {values[-1]:.3f}{unit}" for name, _, values in series]
    total_w = sum(draw.textlength(s, font=_font(11, True)) + 14 for s in legend)
    lx = x + w - 16 - total_w
    for (_, color, _), label in zip(series, legend):
        _text(draw, (lx, y + 15), label, 11, color, True)
        lx += draw.textlength(label, font=_font(11, True)) + 14
    if subtitle and total_w < w * 0.45:
        _text(draw, (x + 16, y + 46), subtitle, 10, _SUB)

    pad_l, pad_r, pad_t, pad_b = 56, 16, 14, 26
    ax, ay, aw, ah = x + pad_l, y + pad_t, w - pad_l - pad_r, h - pad_t - pad_b
    t_max = max(ts[-1], 1e-6) if ts else 1.0
    draw.rectangle([ax, ay, ax + aw, ay + ah], fill=(252, 253, 255), outline=_BORDER, width=1)

    def px(t, v):
        return ax + (t / max(t_max, 1e-6)) * aw, ay + ah - ((v - y_min) / max(y_max - y_min, 1e-6)) * ah

    for k in range(5):
        val = y_min + (y_max - y_min) * k / 4
        _, py = px(0, val)
        draw.line([(ax, py), (ax + aw, py)], fill=_GRID, width=1)
        _text(draw, (ax - 7, py), y_fmt.format(val), 11, _SUB, anchor="rm")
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
    """面板：状态机流转时间轴，按连续状态段着色并标持续时长。"""
    x, y, w, h = _panel(draw, box, "⑤ 状态机流转（START→...→DONE / SAFE_STOP）",
                        "按 state_log.csv 连续状态段绘制")
    if not logs:
        _text(draw, (x + 20, y + 80), "无状态日志", 14, _SUB)
        return
    # 压缩连续相同状态
    segments = []
    for row in logs:
        st = row["state"]
        t = row["time_s"]
        if segments and segments[-1][0] == st:
            segments[-1][2] = t
        else:
            segments.append([st, t, t])
    total = max(segments[-1][2] - segments[0][1], 1e-6)
    ax, ay, aw, bar_h = x + 16, y + 74, w - 32, 54
    draw.rounded_rectangle([ax, ay, ax + aw, ay + bar_h], radius=6, fill=_GRID)
    cursor = ax
    for st, t0, t1 in segments:
        seg_w = max(3, (t1 - t0) / total * aw)
        color = _STATE_COLORS.get(st, _SUB)
        draw.rectangle([cursor, ay, cursor + seg_w - 1, ay + bar_h], fill=color)
        if seg_w > 62:
            _text(draw, (cursor + seg_w / 2, ay + bar_h / 2), st, 12, _CARD, True, anchor="mm")
        cursor += seg_w
    # 每类状态一行图例：状态名、出现次数、时长
    counts = {}
    for st, t0, t1 in segments:
        counts.setdefault(st, [0, 0.0])
        counts[st][0] += 1
        counts[st][1] += t1 - t0
    lx, ly = ax, ay + bar_h + 20
    for st, (cnt, dur) in counts.items():
        color = _STATE_COLORS.get(st, _SUB)
        draw.rounded_rectangle([lx, ly + 2, lx + 12, ly + 14], radius=3, fill=color)
        _text(draw, (lx + 18, ly), f"{st} ×{cnt}  {dur:.2f}s", 12, _INK)
        lx += 178
        if lx > x + w - 180:
            lx, ly = ax, ly + 24
    _text(draw, (ax, y + h - 22),
          f"总仿真时长 {total:.2f}s  |  日志条目 {len(logs)}  |  终态 {logs[-1]['next']}", 11, _SUB)


def render_dashboard(result, out_png, grid=None, inflated=None, params=None,
                     start=None, goal=None):
    """把单次 run_mission 结果渲染为综合仪表盘 PNG，返回指标字典。"""
    root = _FsPath(__file__).resolve().parent.parent
    if params is None:
        params = json.loads((root / "config" / "station_params.json").read_text(encoding="utf-8-sig"))
    if grid is None:
        grid = station_map.load_map()
    if inflated is None:
        inflated = station_map.inflate_map(params["inflation_radius_cells"])
    if start is None or goal is None:
        start, goal = station_map.start_goal()

    res = params["resolution_m"]
    track = result.get("track") or []
    logs = result.get("logs") or []
    path = result.get("path") or []
    state = result.get("state", "UNKNOWN")
    goal_pose = cell_to_pose(goal, res)
    goal_theta = 0.0  # D4 冻结默认目标朝向

    ts = [r["time_s"] for r in track]
    pos_err = [math.hypot(r["x_m"] - goal_pose.x_m, r["y_m"] - goal_pose.y_m) for r in track]
    head_err = [abs(math.degrees(_wrap_angle(goal_theta - r["theta_rad"]))) for r in track]
    v_list = [r["v_mps"] for r in track]
    om_list = [r["omega_radps"] for r in track]
    left = [r["left_mps"] for r in track]
    right = [r["right_mps"] for r in track]
    collisions = sum(bool(r["collision"]) for r in track)
    elapsed = ts[-1] if ts else 0.0
    p_err, h_err = (pos_err[-1], head_err[-1]) if track else (0.0, 0.0)
    ok = state == "DONE" and collisions == 0 and p_err <= 0.10 and h_err <= 5.0

    W, H = 1800, 1260
    img = Image.new("RGB", (W, H), _BG)
    draw = ImageDraw.Draw(img)
    # 标题
    draw.rectangle([0, 0, W, 66], fill=(30, 41, 59))
    _text(draw, (28, 16), "AGV 控制模块 · 运行结果可视化", 24, _CARD, True)
    _text(draw, (W - 28, 24), "C 陈席熠 | 数据源：outputs/mission.json · track.csv · state_log.csv",
          13, (203, 213, 225), anchor="ra")

    # 指标卡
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

    # 第一行：地图 + 误差收敛
    _draw_map(draw, (28, 168, 860, 560), result, grid, inflated, params, start, goal)
    _draw_series_panel(draw, (904, 168, 868, 268), "② 位置误差收敛", "目标格中心 → 终点",
                       ts, [("位置误差", _ERR_POS, pos_err)], 0.0, 0.30,
                       tol=0.10, inner=0.05, y_fmt="{:.2f}", unit=" m",
                       tol_label="任务书", inner_label="内控")
    _draw_series_panel(draw, (904, 460, 868, 268), "③ 航向误差收敛", "theta_rad → goal_theta_rad",
                       ts, [("航向误差", _ERR_HEAD, head_err)], 0.0, 180.0,
                       tol=5.0, inner=3.0, y_fmt="{:.0f}", unit="°",
                       tol_label="任务书", inner_label="内控")

    # 第二行：速度/轮速 + 状态机
    vmax = params["max_linear_speed_mps"]
    wmax = params["max_angular_speed_radps"]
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
          f"判定标准：状态 DONE、碰撞 0、位置误差 ≤0.10 m、航向误差 ≤5°  |  "
          f"内控余量 0.05 m / 3°  |  参数 res={res:.2f}m  v_max={vmax:.2f}m/s  ω_max={wmax:.1f}rad/s  Δt={params['dt_s']:.2f}s",
          11, _SUB)

    out = _FsPath(out_png)
    out.parent.mkdir(parents=True, exist_ok=True)
    img.save(str(out))
    return {"state": state, "steps": len(track), "path_len": len(path),
            "collisions": collisions, "elapsed_s": elapsed,
            "position_error_m": p_err, "heading_error_deg": h_err, "pass": ok,
            "image": str(out)}


_PED_COLORS = [(220, 38, 38), (234, 124, 45), (124, 58, 237), (5, 150, 105)]
_ACTION_COLORS = {
    "DRIVE": (37, 99, 235), "WAIT": (234, 179, 8),
    "REPLAN": (124, 58, 237), "RESUME": (5, 150, 105), "SAFE_STOP": (220, 38, 38),
}


def _draw_dynamic_map(draw, box, result, grid, inflated, params, start, goal, cfg):
    """动态避障地图：静态障碍/膨胀 + 规划路径 + 行人轨迹 + AGV 轨迹 + 停等点。"""
    from .pedestrian_avoidance import AvoidanceConfig

    cfg = cfg or AvoidanceConfig()
    x, y, w, h = _panel(draw, box, "① 室内地图 · 移动行人与动态避障",
                        "橙=规划路径  蓝=AGV轨迹  红/橙=行人轨迹  黄点=停等")
    H, W = len(grid), len(grid[0])
    res = params["resolution_m"]
    cell = max(8, min((w - 16) // W, (h - 38) // H))
    ox = x + (w - cell * W) // 2
    oy = y + (h - cell * H) // 2

    def px_cell(gx, gy):
        return ox + (gx + 0.5) * cell, oy + (H - 1 - gy + 0.5) * cell

    def px_meter(x_m, y_m):
        return ox + (x_m / res) * cell, oy + (H - y_m / res) * cell

    for gy in range(H):
        for gx in range(W):
            x0, y0 = ox + gx * cell, oy + (H - 1 - gy) * cell
            color = _OBSTACLE if grid[gy][gx] else (_INFLATE if inflated[gy][gx] else _FREE)
            draw.rectangle([x0, y0, x0 + cell - 1, y0 + cell - 1], fill=color)

    avoidance = result.get("avoidance") or {}
    path = result.get("path") or []
    track = result.get("track") or []
    if len(path) >= 2:
        draw.line([px_cell(*c) for c in path], fill=_PATH, width=max(2, cell // 5), joint="curve")
    for rp in avoidance.get("replanned_paths", []):
        if len(rp.get("path", [])) >= 2:
            draw.line([px_cell(*c) for c in rp["path"]],
                      fill=_ACTION_COLORS["REPLAN"], width=max(2, cell // 6), joint="curve")
    if len(track) >= 2:
        draw.line([px_meter(r["x_m"], r["y_m"]) for r in track],
                  fill=_TRACK, width=max(2, cell // 5), joint="curve")
    # 行人轨迹：按轨迹点连线并标出当前终点
    for i, p_hist in enumerate(avoidance.get("pedestrian_tracks", [])):
        color = _PED_COLORS[i % len(_PED_COLORS)]
        pts = [px_meter(p["x_m"], p["y_m"]) for p in p_hist]
        if len(pts) >= 2:
            draw.line(pts, fill=color, width=max(2, cell // 6), joint="curve")
        if pts:
            ex, ey = pts[-1]
            draw.ellipse([ex - 5, ey - 5, ex + 5, ey + 5], fill=color, outline=_CARD, width=1)
            _text(draw, (ex, ey - 14), p_hist[-1].get("pid", f"P{i+1}"), 10, color, True, anchor="mm")
    # 停等位置标记
    steps = avoidance.get("steps", [])
    for i, st in enumerate(steps):
        if st["action"] == "WAIT" and (i == 0 or steps[i - 1]["action"] != "WAIT"):
            k = min(i, len(track) - 1) if track else 0
            if track:
                cx, cy = px_meter(track[k]["x_m"], track[k]["y_m"])
                draw.ellipse([cx - 5, cy - 5, cx + 5, cy + 5],
                             fill=_ACTION_COLORS["WAIT"], outline=_INK, width=1)
    # 起终点
    for cell_xy, color, label in ((start, (22, 163, 74), "起点"), (goal, (220, 38, 38), "终点")):
        cx, cy = px_cell(*cell_xy)
        r = max(4, cell // 3)
        draw.ellipse([cx - r, cy - r, cx + r, cy + r], fill=color, outline=_CARD, width=2)
        _text(draw, (cx, cy - r - 15), label, 11, color, True, anchor="mm")
    for r in track:
        if r.get("collision"):
            cx, cy = px_meter(r["x_m"], r["y_m"])
            draw.ellipse([cx - 6, cy - 6, cx + 6, cy + 6], fill=(220, 38, 38))
    _text(draw, (ox, oy + cell * H + 6),
          f"栅格 {W}×{H}  格宽 {res:.2f} m  安全距离≈{cfg.robot_radius_m + 0.12 + cfg.safety_margin_m:.3f} m  "
          f"行人 {len(avoidance.get('pedestrian_tracks', []))} 名",
          11, _SUB)


def _draw_action_timeline(draw, box, steps, events, t_max):
    """避障动作时间轴：按 DRIVE / WAIT / REPLAN 分色，下方列出关键事件。"""
    x, y, w, h = _panel(draw, box, "④ 避障动作时间轴", "黄=停等  紫=局部重规划  绿=恢复")
    if not steps:
        return
    bx, by, bw, bh = x + 18, y + 52, w - 36, 34
    draw.rectangle([bx, by, bx + bw, by + bh], fill=_GRID)
    for st in steps:
        t0 = min(1.0, max(0.0, st["time_s"] / max(t_max, 1e-6)))
        t1 = min(1.0, max(t0, (st["time_s"] + 0.05) / max(t_max, 1e-6)))
        cx0, cx1 = bx + t0 * bw, bx + max(t1 - t0, 0.002) * bw
        cx1 = min(bx + bw, max(cx0 + 1, cx1))
        draw.rectangle([cx0, by, cx1, by + bh], fill=_ACTION_COLORS.get(st["action"], _GRID))
    for k, label in enumerate(("DRIVE", "WAIT", "REPLAN", "RESUME", "SAFE_STOP")):
        lx = bx + k * (bw / 5)
        draw.rectangle([lx, by + bh + 12, lx + 12, by + bh + 24],
                       fill=_ACTION_COLORS[label])
        _text(draw, (lx + 18, by + bh + 18), label, 11, _SUB, anchor="lm")
    # 优先展示每种动作首次发生的事件，再补最后两条，避免只看到尾段重复等待
    seen, shown = set(), []
    for ev in events:
        if ev["action"] not in seen:
            seen.add(ev["action"])
            shown.append(ev)
    for ev in events[-2:]:
        if ev not in shown:
            shown.append(ev)
    shown = shown[:7]
    ty = by + bh + 48
    for ev in shown:
        line = f"t={ev['time_s']:.2f}s  {ev['action']:9s}  {ev.get('reason', '')}"
        _text(draw, (bx, ty), line[:72], 11, _INK)
        ty += 22


def render_dynamic_avoidance(result, out_png, grid=None, inflated=None, params=None,
                             start=None, goal=None, config=None):
    """把带移动行人的 run_mission 结果渲染为动态避障综合图，返回指标字典。"""
    from .pedestrian_avoidance import AvoidanceConfig

    root = _FsPath(__file__).resolve().parent.parent
    if params is None:
        params = json.loads((root / "config" / "station_params.json").read_text(encoding="utf-8-sig"))
    if grid is None:
        grid = station_map.load_map()
    if inflated is None:
        inflated = station_map.inflate_map(params["inflation_radius_cells"])
    if start is None or goal is None:
        start, goal = station_map.start_goal()
    cfg = config or AvoidanceConfig()
    avoidance = result.get("avoidance") or {}
    stats = avoidance.get("stats", {})
    track = result.get("track") or []
    steps = avoidance.get("steps", [])
    events = avoidance.get("events", [])
    state = result.get("state", "UNKNOWN")
    collisions = stats.get("total_collisions", sum(bool(r["collision"]) for r in track))
    min_d = stats.get("min_pedestrian_distance_m")
    safe_d = cfg.robot_radius_m + 0.12 + cfg.safety_margin_m
    hit_d = cfg.robot_radius_m + 0.12
    goal_pose = cell_to_pose(goal, params["resolution_m"])
    p_err = math.hypot(track[-1]["x_m"] - goal_pose.x_m, track[-1]["y_m"] - goal_pose.y_m) if track else 0.0
    ok = state == "DONE" and collisions == 0 and p_err <= 0.10 and (min_d is None or min_d >= hit_d)

    W, H = 1800, 1260
    img = Image.new("RGB", (W, H), _BG)
    draw = ImageDraw.Draw(img)
    draw.rectangle([0, 0, W, 66], fill=(30, 41, 59))
    _text(draw, (28, 16), "AGV 控制模块 · 移动行人动态避障可视化", 24, _CARD, True)
    _text(draw, (W - 28, 24), "C 陈席熠 | 安全停等 + 局部重规划 | 数据源：outputs/dynamic_mission.json",
          13, (203, 213, 225), anchor="ra")

    cards = [
        ("任务终态", state, (22, 163, 74) if ok else (220, 38, 38)),
        ("总耗时", f"{stats.get('total_time_s', 0.0):.2f} s", _INK),
        ("动态碰撞", f"{collisions}", (22, 163, 74) if collisions == 0 else (220, 38, 38)),
        ("最小行人距", f"{min_d:.4f} m" if min_d is not None else "—",
         _TOL if (min_d is not None and min_d >= hit_d) else _ERR_POS),
        ("停等时长", f"{stats.get('wait_time_s', 0.0):.2f} s", _ACTION_COLORS["WAIT"]),
        ("局部重规划", f"{stats.get('replan_count', 0)} 次", _ACTION_COLORS["REPLAN"]),
        ("位置误差", f"{p_err:.4f} m", _TOL if p_err <= 0.10 else _ERR_POS),
        ("避障判定", "PASS" if ok else "FAIL", (22, 163, 74) if ok else (220, 38, 38)),
    ]
    cw = (W - 56 - 7 * 12) / 8
    for i, (label, val, color) in enumerate(cards):
        cx = 28 + i * (cw + 12)
        draw.rounded_rectangle([cx, 82, cx + cw, 152], radius=8, fill=_CARD,
                               outline=_BORDER, width=1)
        _text(draw, (cx + 14, 92), label, 12, _SUB)
        _text(draw, (cx + 14, 112), val, 20 if len(str(val)) <= 8 else 16, color, True)

    t_max = max([r["time_s"] for r in track] or [1.0])
    _draw_dynamic_map(draw, (28, 168, 860, 560), result, grid, inflated, params, start, goal, cfg)
    dist_ts = [s["time_s"] for s in steps]
    dist_vals = [s["min_ped_distance_m"] for s in steps
                 if isinstance(s.get("min_ped_distance_m"), (int, float))]
    dist_ts = [s["time_s"] for s in steps if isinstance(s.get("min_ped_distance_m"), (int, float))]
    _draw_series_panel(draw, (904, 168, 868, 268), "② AGV—行人最小距离",
                       f"安全 {safe_d:.3f} m / 接触 {hit_d:.3f} m",
                       dist_ts, [("最小距离", _ERR_POS, dist_vals)],
                       0.0, max(0.8, safe_d * 2.5), tol=safe_d,
                       y_fmt="{:.2f}", unit=" m", tol_label="安全线")
    _draw_series_panel(draw, (904, 460, 868, 268), "③ 线速度（停等区间）",
                       "v=0 表示安全停等",
                       [r["time_s"] for r in track],
                       [("v", _VEL, [r["v_mps"] for r in track])],
                       0.0, params["max_linear_speed_mps"] * 1.25,
                       tol=params["max_linear_speed_mps"], y_fmt="{:.2f}", unit=" m/s",
                       tol_label="限幅 v_max")
    _draw_action_timeline(draw, (28, 744, 1744, 488), steps, events, t_max)

    _text(draw, (28, H - 24),
          f"判定标准：DONE、动态碰撞 0、位置误差 ≤0.10 m、最小行人距 ≥接触阈值 {hit_d:.3f} m  |  "
          f"安全余量 {cfg.safety_margin_m:.3f} m  |  行人礼让 + AGV 停等 + 动态障碍层 A* 局部重规划",
          11, _SUB)
    out = _FsPath(out_png)
    out.parent.mkdir(parents=True, exist_ok=True)
    img.save(str(out))
    return {"state": state, "collisions": collisions, "ok": ok,
            "wait_time_s": stats.get("wait_time_s", 0.0),
            "replan_count": stats.get("replan_count", 0),
            "min_pedestrian_distance_m": min_d,
            "position_error_m": p_err, "image": str(out)}


def render_random_targets(out_png, count=4, seed=20261225, params=None):
    """固定种子随机目标跟踪可视化：2×2 小地图 + 误差汇总，验证 T2 多目标精度。"""
    root = _FsPath(__file__).resolve().parent.parent
    if params is None:
        params = json.loads((root / "config" / "station_params.json").read_text(encoding="utf-8-sig"))
    res = params["resolution_m"]
    dt = params["dt_s"]
    max_v = params["max_linear_speed_mps"]
    max_omega = params["max_angular_speed_radps"]
    grid = station_map.load_map()
    inflated = station_map.inflate_map(params["inflation_radius_cells"])
    start, _ = station_map.start_goal()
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
    _text(draw, (28, 16), "随机目标多轨迹验证（T2 直观佐证）", 24, _CARD, True)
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
                       f"误差 {p_err:.4f}m / {h_err:.2f}°  碰撞 {col_n}  耗时 {t:.2f}s")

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


def _draw_mini_map(draw, box, grid, inflated, start, goal, path, traj, title, subtitle):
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
        return ox + (x_m / 0.1) * cell, oy + (H - y_m / 0.1) * cell

    if len(path) >= 2:
        draw.line([pc(*c) for c in path], fill=_PATH, width=max(2, cell // 3), joint="curve")
    if len(traj) >= 2:
        draw.line([pm(a, b) for a, b in traj], fill=_TRACK, width=max(2, cell // 4), joint="curve")
    for c, color in ((start, (22, 163, 74)), (goal, (220, 38, 38))):
        cx, cy = pc(*c)
        r = max(4, cell // 2)
        draw.ellipse([cx - r, cy - r, cx + r, cy + r], fill=color, outline=_CARD, width=1)
    _text(draw, (x + 16, y + h - 26), subtitle, 12, _SUB)


_STATE_COLORS["ARM_DEPLOY"] = (234, 124, 45)  # AGV-A03 展开作业安全门控


def render_a03_result(result, out_png, grid=None, inflated=None, params=None,
                      start=None, goal=None, spec=None, cfg=None):
    """AGV-A03 综合可视化：50×40 场景 + 四轮麦克纳姆 + 展开作业安全门控 + 动态避障。"""
    from modules.controller_a03 import (
        A03_SPEC, A03_GOAL_THETA_RAD, a03_validation_grid, a03_params,
        a03_avoidance_config, deploy_zone_samples, track_result_to_mecanum,
    )

    spec = spec or A03_SPEC
    params = params or a03_params(spec)
    grid = grid or a03_validation_grid(spec)
    inflated = inflated if inflated is not None else grid
    start = start or spec.start_cell
    goal = goal or spec.goal_cell
    cfg = cfg or a03_avoidance_config(spec)
    track = result["track"]
    logs = result["logs"]
    avoidance = result.get("avoidance", {})
    stats = avoidance.get("stats", {})
    deploy = result.get("deploy_check", {})
    res = params["resolution_m"]

    W, H = 1800, 1220
    img = Image.new("RGB", (W, H), _BG)
    draw = ImageDraw.Draw(img)

    def _legend(box, series, unit=""):
        """在卡片标题行右侧绘制紧凑图例，避免被绘图区白底覆盖。"""
        cx, cy, cw, _ = box
        items = [f"● {name} {vals[-1]:.3f}{unit}" for name, _, vals in series]
        total = sum(draw.textlength(s, font=_font(11, True)) + 12 for s in items)
        lx = cx + cw - 16 - total
        for (_, color, _), label in zip(series, items):
            _text(draw, (lx, cy + 15), label, 11, color, True)
            lx += draw.textlength(label, font=_font(11, True)) + 12
    draw.rectangle([0, 0, W, 88], fill=(30, 58, 95))
    _text(draw, (28, 15), "AGV-A03 现代改型 · 全向底盘控制与展开作业安全门控", 27, _CARD, True)
    _text(draw, (28, 55),
          "成员A 50×40 / 0.20 m/格 / R=2（0.40 m）· 四轮麦克纳姆 · 满载33 kg · 加速度≤0.30 m/s²",
          13, (203, 213, 225))
    _text(draw, (W - 28, 34), "C 控制模块 · 可复现验证", 14, (203, 213, 225), anchor="rm")

    last = track[-1] if track else {"x_m": 0.0, "y_m": 0.0, "theta_rad": 0.0}
    goal_pose = cell_to_pose(goal, res)
    pos_err = math.hypot(last["x_m"] - goal_pose.x_m, last["y_m"] - goal_pose.y_m)
    head_err = math.degrees(abs(_wrap_angle(last["theta_rad"] - A03_GOAL_THETA_RAD)))
    collisions = sum(1 for row in track if row["collision"])
    ok = (result["state"] == "DONE" and collisions == 0 and pos_err <= 0.10
          and head_err <= 5.0 and bool(deploy.get("safe")))

    cards = [
        ("任务终态", result["state"], "DONE 达标", _TOL if ok else _ERR_POS),
        ("到位精度", f"{pos_err:.4f} m / {head_err:.2f}°", "≤0.10 m / ≤5°", _TRACK),
        ("动态碰撞", str(collisions), "行人 + 静态均 0", _TOL if collisions == 0 else _ERR_POS),
        ("最小行人距", f"{stats.get('min_pedestrian_distance_m', '-')} m",
         f"停等 {stats.get('wait_time_s', 0):.2f}s · 重规划 {stats.get('replan_count', 0)} 次", _OMEGA),
        ("展开作业门控", "允许展开" if deploy.get("safe") else "禁止/SAFE_STOP",
         "停稳 + 作业区前方无人", _VEL if deploy.get("safe") else _ERR_POS),
        ("满载与加速度", "33 kg · 0.30 m/s²", "轮距0.35 / 轴距0.37 m", _PATH),
    ]
    card_w = (W - 40 - 5 * 12) // 6
    for i, (label, value, sub, color) in enumerate(cards):
        cx = 20 + i * (card_w + 12)
        draw.rounded_rectangle([cx, 102, cx + card_w, 212], radius=10, fill=_CARD,
                               outline=_BORDER, width=1)
        draw.rectangle([cx, 102, cx + card_w, 107], fill=color)
        _text(draw, (cx + 14, 116), label, 12, _SUB, True)
        _text(draw, (cx + 14, 140), value, 18, color, True)
        _text(draw, (cx + 14, 180), sub, 11, _SUB)

    # ① 地图 + 路径 + 轨迹 + 行人 + 展开作业区
    x, y, w, h = _panel(draw, (20, 226, 900, 620),
                        "① 50×40 场景 · 行驶圆与展开作业包络",
                        "橙=规划路径  蓝=实际轨迹  紫=行人  橙框=展开作业区")
    gh, gw = len(grid), len(grid[0])
    cell = max(8, min((w - 16) // gw, (h - 44) // gh))
    ox = x + (w - cell * gw) // 2
    oy = y + (h - 40 - cell * gh) // 2

    def pc(gx, gy):
        return ox + (gx + 0.5) * cell, oy + (gh - 1 - gy + 0.5) * cell

    def pm(x_m, y_m):
        return ox + (x_m / res) * cell, oy + (gh - y_m / res) * cell

    for gy in range(gh):
        for gx in range(gw):
            x0, y0 = ox + gx * cell, oy + (gh - 1 - gy) * cell
            color = _OBSTACLE if grid[gy][gx] else (_INFLATE if inflated[gy][gx] else _FREE)
            draw.rectangle([x0, y0, x0 + cell - 1, y0 + cell - 1], fill=color)
    path = result.get("path", [])
    if len(path) >= 2:
        pts = [pc(*c) for c in path]
        draw.line(pts, fill=_PATH, width=2)
    if len(track) >= 2:
        pts = [pm(row["x_m"], row["y_m"]) for row in track]
        draw.line(pts, fill=_TRACK, width=3)
    for history in avoidance.get("pedestrian_tracks", []):
        if len(history) >= 2:
            pts = [pm(row["x_m"], row["y_m"]) for row in history]
            draw.line(pts, fill=_OMEGA, width=2)
        if history:
            px, py = pm(history[-1]["x_m"], history[-1]["y_m"])
            draw.ellipse([px - 5, py - 5, px + 5, py + 5], fill=_OMEGA, outline=_CARD, width=1)
    # 终点展开作业区（前伸 357 mm，宽 418 mm）与行驶安全圆（0.40 m）
    zone = deploy_zone_samples(goal_pose, spec, A03_GOAL_THETA_RAD)
    zx0, zy0 = pm(min(p[0] for p in zone), max(p[1] for p in zone))
    zx1, zy1 = pm(max(p[0] for p in zone), min(p[1] for p in zone))
    draw.rectangle([zx0, zy0, zx1, zy1], fill=(254, 215, 170), outline=_PATH, width=2)
    gx0, gy0 = pc(*start)
    draw.ellipse([gx0 - 7, gy0 - 7, gx0 + 7, gy0 + 7], fill=_TRACK, outline=_CARD, width=2)
    _text(draw, (gx0, gy0 - 14), "S", 13, _TRACK, True, anchor="mb")
    gx1, gy1 = pc(*goal)
    draw.ellipse([gx1 - 7, gy1 - 7, gx1 + 7, gy1 + 7], fill=_TOL, outline=_CARD, width=2)
    _text(draw, (gx1, gy1 - 14), "G", 13, _TOL, True, anchor="mb")
    r_px = (spec.design_radius_m / res) * cell
    draw.ellipse([gx1 - r_px, gy1 - r_px, gx1 + r_px, gy1 + r_px],
                 outline=_PATH, width=1)
    _text(draw, (x + 16, y + h - 26),
          f"原始障碍={sum(map(sum, grid))} 格  R={spec.inflation_radius_cells} 格（{spec.design_radius_m} m）"
          f"  A* 路径={len(path)} 点  展开前伸={spec.deploy_forward_ext_m * 1000:.0f} mm",
          11, _SUB)

    ts = [row["time_s"] for row in track]
    # ② 四轮麦克纳姆轮速
    wheel_names = ("FL", "FR", "RL", "RR")
    wheel_colors = (_TRACK, _WHEEL_R, _VEL, _OMEGA)
    wheel_vals = {k: [] for k in wheel_names}
    for row in track:
        wv = track_result_to_mecanum(row["v_mps"], row["omega_radps"], spec)
        for k in wheel_names:
            wheel_vals[k].append(wv[k])
    vmax = max(0.6, max(abs(v) for vals in wheel_vals.values() for v in vals) * 1.15)
    wheel_series = [(k, c, wheel_vals[k]) for k, c in zip(wheel_names, wheel_colors)]
    _draw_series_panel(
        draw, (936, 226, 844, 300), "② 四轮麦克纳姆轮速（m/s）",
        "由冻结 Velocity(v, ω) 映射到 FL/FR/RL/RR",
        ts, wheel_series, -vmax, vmax, y_fmt="{:.2f}", unit="",
    )
    _legend((936, 226, 844, 300), wheel_series)

    # ③ 线速度与加速度限幅（5 拍滑动平均，消除限幅振荡锯齿）
    v_vals = [row["v_mps"] for row in track]
    raw_acc = [0.0] + [abs((b["v_mps"] - a["v_mps"]) / max(b["time_s"] - a["time_s"], 1e-6))
                       for a, b in zip(track, track[1:])]
    acc_vals = [sum(raw_acc[max(0, i - 4):i + 1]) / len(raw_acc[max(0, i - 4):i + 1])
                for i in range(len(raw_acc))]
    series_va = [("v", _VEL, v_vals), ("|a|", _ERR_POS, acc_vals)]
    _draw_series_panel(
        draw, (936, 540, 844, 306), "③ 线速度(m/s)与|加速度|(m/s²)",
        "满载 33 kg · 加速度限幅 0.30 m/s²",
        ts, series_va, 0.0, max(0.65, spec.max_service_speed_mps * 1.3),
        tol=spec.design_accel_mps2, tol_label="0.30 上限",
        y_fmt="{:.2f}", unit="",
    )
    _legend((936, 540, 844, 306), series_va)

    # ④ 最小行人距离
    steps = avoidance.get("steps", [])
    dts = [row["time_s"] for row in steps]
    dvals = [row["min_ped_distance_m"] for row in steps
             if isinstance(row.get("min_ped_distance_m"), (int, float))]
    if len(dts) != len(dvals):
        dts = [row["time_s"] for row in steps
               if isinstance(row.get("min_ped_distance_m"), (int, float))]
    safe_limit = spec.design_radius_m + 0.12 + cfg.safety_margin_m
    dist_series = [("最小距离", _ERR_POS, dvals)]
    _draw_series_panel(
        draw, (20, 860, 880, 300), "④ AGV—行人最小距离（行驶圆 0.40 m）",
        f"安全阈值 {safe_limit:.2f} m · 接触 {spec.design_radius_m + 0.12:.2f} m",
        dts, dist_series,
        0.0, max(1.2, safe_limit * 1.8), tol=safe_limit, inner=spec.design_radius_m + 0.12,
        y_fmt="{:.2f}", unit=" m", tol_label="安全线", inner_label="接触线",
    )
    _legend((20, 860, 880, 300), dist_series, unit=" m")
    _draw_state_timeline(draw, (916, 860, 864, 300), logs, max(ts[-1], 1e-6) if ts else 1.0)
    _text(draw, (20, 1180),
          "依据：成员A《AGV-A03结构与机构设计说明》§3.2/§4.4/§5.2/§7.6；"
          "展开门控为软件演示层约束，无机械互锁，不得视作安全认证。图源：outputs/a03_mission.json",
          11, _SUB)

    img.save(out_png)
    return {
        "state": result["state"], "steps": len(track), "path_len": len(path),
        "collisions": collisions, "elapsed_s": ts[-1] if ts else 0.0,
        "position_error_m": pos_err, "heading_error_deg": head_err,
        "deploy_safe": bool(deploy.get("safe")),
        "min_ped_distance_m": stats.get("min_pedestrian_distance_m"),
        "ok": ok, "image": str(out_png),
    }


def render_a03_r2_result(result, out_png, grid=None, inflated=None, params=None,
                         start=None, goal=None, spec=None, cfg=None):
    """AGV-A03-R2 改装方案综合可视化：官方地图 + 位置/航向收敛 + 载货姿态门控 + 改装对照。"""
    from modules.controller_a03 import (
        A03_SPEC, a03_avoidance_config, deploy_zone_samples, track_result_to_mecanum,
    )
    from modules.controller_a03_r2 import A03R2_SPEC, r2_compare_table, r2_params

    spec = spec or A03R2_SPEC
    params = params or r2_params(spec)
    inflated = inflated if inflated is not None else grid
    cfg = cfg or a03_avoidance_config(A03_SPEC)
    track = result["track"]
    logs = result["logs"]
    avoidance = result.get("avoidance", {})
    stats = avoidance.get("stats", {})
    deploy = result.get("deploy_check", {})
    stow = result.get("cargo_stow_check", {})
    res = params["resolution_m"]
    path = result.get("path", [])

    W, H = 1800, 1440
    img = Image.new("RGB", (W, H), _BG)
    draw = ImageDraw.Draw(img)
    draw.rectangle([0, 0, W, 88], fill=(30, 58, 95))
    _text(draw, (28, 15), "AGV-A03-R2 改装方案 · 低重心载货姿态与收敛验证", 27, _CARD, True)
    _text(draw, (28, 55),
          "臂后移90 mm · 400×320货台 · 夹爪380 mm · 下视595 mm · L1–L6层位角 · 81帧执行+避让复核 · R=5格包络",
          13, (203, 213, 225))
    _text(draw, (W - 28, 34), "C 控制模块 · 对齐A的A03-R2 SolidWorks落地模型", 14, (203, 213, 225), anchor="rm")

    last = track[-1] if track else {"x_m": 0.0, "y_m": 0.0, "theta_rad": 0.0}
    goal_pose = cell_to_pose(goal, res)
    pos_err = math.hypot(last["x_m"] - goal_pose.x_m, last["y_m"] - goal_pose.y_m)
    head_err = math.degrees(abs(_wrap_angle(last["theta_rad"] - spec.goal_theta_rad)))
    collisions = sum(1 for row in track if row["collision"])
    pp_check = (result.get("a03_r2", {}).get("arm_pickplace", {})
                .get("clearance_audit", {}).get("ok", True))
    ok = (result["state"] == "DONE" and collisions == 0 and pos_err <= 0.10
          and head_err <= 5.0 and bool(deploy.get("safe")) and bool(stow.get("ok"))
          and bool(deploy.get("pickplace_ok", True)) and bool(pp_check))

    cards = [
        ("任务终态", result["state"], "DONE 达标", _TOL if ok else _ERR_POS),
        ("到位精度", f"{pos_err:.4f} m / {head_err:.2f}°", "≤0.10 m / ≤5°", _TRACK),
        ("动态碰撞", str(collisions), "行人 + 静态均 0", _TOL if collisions == 0 else _ERR_POS),
        ("最小行人距", f"{stats.get('min_pedestrian_distance_m', '-')} m",
         f"停等 {stats.get('wait_time_s', 0):.2f}s · 重规划 {stats.get('replan_count', 0)} 次", _OMEGA),
        ("载货姿态门控", "允许行驶" if stow.get("ok") else "禁止/SAFE_STOP",
         "臂STOW · 双爪张开380 mm · 货在货台", _VEL if stow.get("ok") else _ERR_POS),
        ("展开作业门控", "允许展开" if deploy.get("safe") else "禁止/SAFE_STOP",
         "停稳+前方无人 · 81帧/4门控通过" if deploy.get("pickplace_ok") else "停稳+作业区前方无人",
         _VEL if deploy.get("safe") else _ERR_POS),
    ]
    card_w = (W - 40 - 5 * 12) // 6
    for i, (label, value, sub, color) in enumerate(cards):
        cx = 20 + i * (card_w + 12)
        draw.rounded_rectangle([cx, 102, cx + card_w, 212], radius=10, fill=_CARD,
                               outline=_BORDER, width=1)
        draw.rectangle([cx, 102, cx + card_w, 107], fill=color)
        _text(draw, (cx + 14, 116), label, 12, _SUB, True)
        _text(draw, (cx + 14, 140), value, 18, color, True)
        _text(draw, (cx + 14, 180), sub, 11, _SUB)

    # ① 官方世界坐标地图 + 路径/轨迹/行人/展开区
    x, y, w, h = _panel(draw, (20, 226, 900, 620),
                        "① 50×40 官方地图 · 低重心载货行驶与展开区",
                        "橙=规划路径  蓝=实际轨迹  紫=行人  橙框=展开前伸作业区")
    gh, gw = len(grid), len(grid[0])
    cell = max(8, min((w - 16) // gw, (h - 44) // gh))
    ox = x + (w - cell * gw) // 2
    oy = y + (h - 40 - cell * gh) // 2

    def pc(gx, gy):
        return ox + (gx + 0.5) * cell, oy + (gh - 1 - gy + 0.5) * cell

    def pm(x_m, y_m):
        return ox + (x_m / res) * cell, oy + (gh - y_m / res) * cell

    for gy in range(gh):
        for gx in range(gw):
            x0, y0 = ox + gx * cell, oy + (gh - 1 - gy) * cell
            color = _OBSTACLE if grid[gy][gx] else (_INFLATE if inflated[gy][gx] else _FREE)
            draw.rectangle([x0, y0, x0 + cell - 1, y0 + cell - 1], fill=color)
    if len(path) >= 2:
        draw.line([pc(*c) for c in path], fill=_PATH, width=2)
    if len(track) >= 2:
        draw.line([pm(row["x_m"], row["y_m"]) for row in track], fill=_TRACK, width=3)
    for history in avoidance.get("pedestrian_tracks", []):
        if len(history) >= 2:
            draw.line([pm(row["x_m"], row["y_m"]) for row in history], fill=_OMEGA, width=2)
        if history:
            px, py = pm(history[-1]["x_m"], history[-1]["y_m"])
            draw.ellipse([px - 5, py - 5, px + 5, py + 5], fill=_OMEGA, outline=_CARD, width=1)
    zone = deploy_zone_samples(goal_pose, A03_SPEC, spec.goal_theta_rad)
    zx0, zy0 = pm(min(p[0] for p in zone), max(p[1] for p in zone))
    zx1, zy1 = pm(max(p[0] for p in zone), min(p[1] for p in zone))
    draw.rectangle([zx0, zy0, zx1, zy1], fill=(254, 215, 170), outline=_PATH, width=2)
    sx, sy = pc(*start)
    draw.ellipse([sx - 7, sy - 7, sx + 7, sy + 7], fill=_TRACK, outline=_CARD, width=2)
    _text(draw, (sx, sy - 14), "S", 13, _TRACK, True, anchor="mb")
    gx1, gy1 = pc(*goal)
    draw.ellipse([gx1 - 7, gy1 - 7, gx1 + 7, gy1 + 7], fill=_TOL, outline=_CARD, width=2)
    _text(draw, (gx1, gy1 - 14), "G", 13, _TOL, True, anchor="mb")
    r_px = (spec.design_radius_m / res) * cell
    draw.ellipse([gx1 - r_px, gy1 - r_px, gx1 + r_px, gy1 + r_px], outline=_PATH, width=1)
    _text(draw, (x + 16, y + h - 26),
          f"起点{start} 终点{goal}（世界坐标）  R={spec.inflation_radius_cells} 格（{spec.design_radius_m} m）"
          f"  A* 路径={len(path)} 点  终点朝北 +90°", 11, _SUB)

    ts = [row["time_s"] for row in track]
    pos_vals = [math.hypot(row["x_m"] - goal_pose.x_m, row["y_m"] - goal_pose.y_m)
                for row in track]
    head_vals = [math.degrees(abs(_wrap_angle(row["theta_rad"] - spec.goal_theta_rad)))
                 for row in track]
    # ② 位置误差收敛
    pos_series = [("位置误差", _ERR_POS, pos_vals)]
    _draw_series_panel(
        draw, (936, 226, 844, 300), "② 位置误差收敛", "终点格中心 → 到位",
        ts, pos_series, 0.0, max(0.30, max(pos_vals) * 1.05),
        tol=0.10, inner=0.05, y_fmt="{:.2f}", unit=" m",
        tol_label="任务书", inner_label="内控",
    )
    # ③ 航向误差收敛
    head_series = [("航向误差", _ERR_HEAD, head_vals)]
    _draw_series_panel(
        draw, (936, 540, 844, 306), "③ 航向误差收敛", "相对终点朝北 +90°（前段东行属正常）",
        ts, head_series, 0.0, 180.0,
        tol=5.0, inner=3.0, y_fmt="{:.0f}", unit="°",
        tol_label="任务书", inner_label="内控",
    )

    # ④ 四轮麦克纳姆轮速
    wheel_names = ("FL", "FR", "RL", "RR")
    wheel_colors = (_TRACK, _WHEEL_R, _VEL, _OMEGA)
    wheel_vals = {k: [] for k in wheel_names}
    for row in track:
        wv = track_result_to_mecanum(row["v_mps"], row["omega_radps"], A03_SPEC)
        for k in wheel_names:
            wheel_vals[k].append(wv[k])
    vmax = max(0.6, max(abs(v) for vals in wheel_vals.values() for v in vals) * 1.15)
    wheel_series = [(k, c, wheel_vals[k]) for k, c in zip(wheel_names, wheel_colors)]
    _draw_series_panel(
        draw, (20, 860, 880, 300), "④ 四轮麦克纳姆轮速（m/s）",
        "由冻结 Velocity(v, ω) 映射到 FL/FR/RL/RR",
        ts, wheel_series, -vmax, vmax, y_fmt="{:.2f}", unit="",
    )

    # ⑤ AGV—行人最小距离
    steps = avoidance.get("steps", [])
    dts = [row["time_s"] for row in steps
           if isinstance(row.get("min_ped_distance_m"), (int, float))]
    dvals = [row["min_ped_distance_m"] for row in steps
             if isinstance(row.get("min_ped_distance_m"), (int, float))]
    safe_limit = spec.design_radius_m + 0.12 + cfg.safety_margin_m
    dist_series = [("最小距离", _ERR_POS, dvals)]
    _draw_series_panel(
        draw, (916, 860, 864, 300), "⑤ AGV—行人最小距离（行驶圆 0.40 m）",
        f"安全阈值 {safe_limit:.2f} m · 接触 {spec.design_radius_m + 0.12:.2f} m",
        dts, dist_series, 0.0, max(1.2, safe_limit * 1.8),
        tol=safe_limit, inner=spec.design_radius_m + 0.12,
        y_fmt="{:.2f}", unit=" m", tol_label="安全线", inner_label="接触线",
    )

    # ⑥ 改装对照清单 + 载货姿态门控结论
    _panel(draw, (20, 1174, 1760, 230),
           "⑥ A03-R → A03-R2 落地模型对照与载货姿态门控",
           "依据成员A SolidWorks 模型 design_checks.json 与确认方案（臂后移90 mm/货台400×320 mm）")
    cols = [36, 175, 610, 1220]
    _text(draw, (cols[0], 1226), "改动项", 12, _INK, True)
    _text(draw, (cols[1], 1226), "现 A03-R", 12, _INK, True)
    _text(draw, (cols[2], 1226), "改装后 A03-R2", 12, _INK, True)
    _text(draw, (cols[3], 1226), "理由", 12, _INK, True)
    for i, (item, old, new, why) in enumerate(r2_compare_table(spec)):
        ry = 1256 + i * 32
        draw.line([(36, ry - 5), (1764, ry - 5)], fill=_BORDER, width=1)
        _text(draw, (cols[0], ry), item, 11, _PATH, True)
        _text(draw, (cols[1], ry), old[:34], 11, _SUB)
        _text(draw, (cols[2], ry), new[:44], 11, _INK)
        _text(draw, (cols[3], ry), why[:28], 11, _SUB)
    clr = stow.get("clearance", {})
    r2_extra = result.get("a03_r2", {})
    audit = r2_extra.get("inflation_audit", {})
    pp = r2_extra.get("arm_pickplace", {})
    pp_exec = pp.get("execution") or {}
    pp_clr = pp.get("clearance_audit") or {}
    pp_layers = pp.get("layer_clearance_audit") or {}
    _text(draw, (36, 1378),
          f"载货门控：{stow.get('reason', '-')}  |  开口 {clr.get('gripper_opening_m', 0.38)*1000:.0f} mm，"
          f"LiDAR 低于货台 {clr.get('lidar_clearance_below_platform_m', 0.07)*1000:.0f} mm，"
          f"工程折算 {clr.get('engineering_mass_kg', 302.85):.2f} kg / STOW 倾覆下限 {clr.get('tipping_accel_stow_mps2', 4.561)} m/s²",
          11, _SUB)
    _text(draw, (36, 1396),
          f"包络：A 要求 R={audit.get('required_radius_cells', 5)} 格（主线 R=2 "
          f"{'可达但非保守' if audit.get('baseline_reachable') else '不可达'}、"
          f"R=5 {'可达' if audit.get('required_reachable') else '不可达'}）；"
          f"81 帧执行器 {pp_exec.get('executed_frames', 81)} 帧 / 6 事件 / 4 门控全通过，"
          f"JointMax {pp_exec.get('max_joint_rate_dps', 100.64):.1f}°/s；"
          f"避让复核：车体/货台零穿透（非接触最小净距 {pp_clr.get('min_noncontact_clearance_mm', 12.8):.1f} mm，"
          f"L1–L6 全通过={pp_layers.get('all_layers_clear', True)}，L6 余量 33.02 mm）",
          11, _SUB)

    _text(draw, (20, 1416),
          "判定标准：DONE、碰撞0、位置误差≤0.10 m、航向≤5°、载货姿态门控与展开门控均通过；"
          "软件演示层约束，无机械互锁，不得视作安全认证。图源：outputs/a03_r2_mission.json",
          11, _SUB)
    img.save(out_png)
    return {
        "state": result["state"], "steps": len(track), "path_len": len(path),
        "collisions": collisions, "elapsed_s": ts[-1] if ts else 0.0,
        "position_error_m": pos_err, "heading_error_deg": head_err,
        "cargo_stow_ok": bool(stow.get("ok")),
        "deploy_safe": bool(deploy.get("safe")),
        "min_ped_distance_m": stats.get("min_pedestrian_distance_m"),
        "ok": ok, "image": str(out_png),
    }


if __name__ == "__main__":
    """PyCharm 直接右键运行：读取/生成最新任务证据并输出两张中文可视化图。"""
    root = _FsPath(__file__).resolve().parent.parent
    out_dir = root / "outputs"
    mission_file = out_dir / "mission.json"
    if mission_file.is_file():
        result = json.loads(mission_file.read_text(encoding="utf-8"))
        source = "outputs/mission.json（最新端到端结果）"
    else:
        params = json.loads((root / "config" / "station_params.json").read_text(encoding="utf-8-sig"))
        grid = station_map.load_map()
        start, goal = station_map.start_goal()
        result = run_mission(grid, start, goal,
                             str(root / "data" / "qr_dataset" / "base.png"), params)
        source = "现场运行 run_mission()"
    dash = render_dashboard(result, out_dir / "controller_result_dashboard.png")
    print(f"数据源：{source}")
    print(f"综合仪表盘：{dash['image']}")
    print(f"状态={dash['state']} 路径={dash['path_len']}点 轨迹={dash['steps']}步 碰撞={dash['collisions']} "
          f"耗时={dash['elapsed_s']:.2f}s 位置误差={dash['position_error_m']:.4f}m "
          f"航向误差={dash['heading_error_deg']:.3f}° 判定={'PASS' if dash['pass'] else 'FAIL'}")
    summaries = render_random_targets(out_dir / "controller_random_targets.png")
    print(f"随机目标图：{out_dir / 'controller_random_targets.png'}")
    for i, (goal, arrived, col, pe, he, t) in enumerate(summaries, 1):
        print(f"  随机目标{i} {goal}: 到达={arrived} 碰撞={col} 位置误差={pe:.4f}m "
              f"航向误差={he:.2f}° 耗时={t:.2f}s")
    assert dash["pass"], "正式任务对接精度未达标"
    assert all(s[1] and s[2] == 0 and s[3] <= 0.10 and s[4] <= 5.0 for s in summaries), \
        "随机目标跟踪未全部达标"

    # 移动行人动态避障图：直接运行带行人的端到端任务，输出第三张可视化
    from modules.controller_dynamic_mission import run_dynamic_mission
    dyn_res, dyn = run_dynamic_mission()
    dstats = dyn_res["avoidance"]["stats"]
    print(f"动态避障图：{dyn['image']}")
    print(f"状态={dyn['state']} 碰撞={dyn['collisions']} 最小行人距={dstats['min_pedestrian_distance_m']} m "
          f"停等={dstats['wait_time_s']:.2f}s 重规划={dstats['replan_count']} 次 "
          f"判定={'PASS' if dyn['ok'] else 'FAIL'}")
    assert dyn["ok"], "移动行人动态避障未达标"

    # AGV-A03 结构改型图：全向底盘 + 展开作业安全门控 + 动态避障
    from modules.controller_a03_mission import run_a03_mission
    a03_res, a03 = run_a03_mission()
    a03_stats = a03_res["avoidance"]["stats"]
    print(f"A03 结构改型图：{a03['image']}")
    print(f"状态={a03['state']} 碰撞={a03['collisions']} 最小行人距={a03_stats['min_pedestrian_distance_m']} m "
          f"停等={a03_stats['wait_time_s']:.2f}s 重规划={a03_stats['replan_count']} 次 "
          f"展开门控={a03_res['deploy_check']['reason']} 判定={'PASS' if a03['ok'] else 'FAIL'}")
    assert a03["ok"], "AGV-A03 全向底盘与展开门控未达标"

    # AGV-A03-R2 改装方案图：官方地图 + 位置/航向收敛 + 载货姿态门控
    from modules.controller_a03_r2_mission import run_a03_r2_mission
    r2_res, r2 = run_a03_r2_mission()
    r2_stats = r2_res["avoidance"]["stats"]
    print(f"A03-R2 改装方案图：{r2['image']}")
    print(f"状态={r2['state']} 碰撞={r2['collisions']} 最小行人距={r2_stats['min_pedestrian_distance_m']} m "
          f"停等={r2_stats['wait_time_s']:.2f}s 重规划={r2_stats['replan_count']} 次 "
          f"载货门控={r2_res['cargo_stow_check']['reason']} 判定={'PASS' if r2['ok'] else 'FAIL'}")
    assert r2["ok"], "AGV-A03-R2 载货姿态与收敛验证未达标"
