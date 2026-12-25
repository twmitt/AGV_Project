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
        params = json.loads((root / "parameters.json").read_text(encoding="utf-8-sig"))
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


def render_random_targets(out_png, count=4, seed=20261225, params=None):
    """固定种子随机目标跟踪可视化：2×2 小地图 + 误差汇总，验证 T2 多目标精度。"""
    root = _FsPath(__file__).resolve().parent.parent
    if params is None:
        params = json.loads((root / "parameters.json").read_text(encoding="utf-8-sig"))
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


if __name__ == "__main__":
    """PyCharm 直接右键运行：读取/生成最新任务证据并输出两张中文可视化图。"""
    root = _FsPath(__file__).resolve().parent.parent
    out_dir = root / "outputs"
    mission_file = out_dir / "mission.json"
    if mission_file.is_file():
        result = json.loads(mission_file.read_text(encoding="utf-8"))
        source = "outputs/mission.json（最新端到端结果）"
    else:
        params = json.loads((root / "parameters.json").read_text(encoding="utf-8-sig"))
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
