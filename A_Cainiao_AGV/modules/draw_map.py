# -*- coding: utf-8 -*-
"""成员A｜把 AGV-A04-L 六组六层货架存取场景栅格地图画成可放进报告/PPT的标注图。

依赖 Pillow（仅用于出图）；地图建模与测试模块仍为零第三方依赖。
坐标、障碍物名称、颜色均从 parameters.json 读取，避免“代码一套、图上另一套”。
"""
from __future__ import annotations

import os
from PIL import Image, ImageDraw, ImageFont

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

PAGE = "#EEF2F6"
CARD = "#FFFFFF"
INK = "#132235"
MUTED = "#607086"
GRID = "#D8E0E9"
FREE = "#FBFCFD"
BAND = "#F8D7D2"
BAND_EDGE = "#D98A82"
START = "#14875A"
GOAL = "#2563C4"
CATEGORY = {
    "wall": "#263547",
    "shelf": "#34699A",
    "counter": "#2F8A86",
    "locker": "#E28C2F",
    "staging": "#6F8E5B",
    "charging": "#7259A6",
}
LEGEND_NAMES = {
    "wall": "墙体（外围护）",
    "shelf": "六层包裹货架（2排6组）",
    "counter": "人工服务台/出库复核",
    "locker": "自提柜投递口",
    "staging": "入库暂存/装车区",
    "charging": "充电桩",
}


def _font(size, bold=False):
    candidates = [
        r"C:\Windows\Fonts\msyhbd.ttc" if bold else r"C:\Windows\Fonts\msyh.ttc",
        r"C:\Windows\Fonts\simhei.ttf",
        r"C:\Windows\Fonts\arial.ttf",
    ]
    for path in candidates:
        try:
            return ImageFont.truetype(path, size)
        except Exception:
            continue
    return ImageFont.load_default()


def _center_text(draw, box, text, font, fill):
    x0, y0, x1, y1 = box
    b = draw.textbbox((0, 0), text, font=font)
    tw, th = b[2] - b[0], b[3] - b[1]
    draw.text((x0 + (x1 - x0 - tw) / 2 - b[0], y0 + (y1 - y0 - th) / 2 - b[1]), text, font=font, fill=fill)


def _category_by_cell(params):
    result = {}
    for ob in params.get("obstacles", []):
        typ = ob.get("type", "shelf")
        for y in range(int(ob["y0"]), int(ob["y1"]) + 1):
            for x in range(int(ob["x0"]), int(ob["x1"]) + 1):
                result[(x, y)] = typ
    return result


def render_scene(params, base, inflated=None, path="map.png", mode="raw", stats=None, route=None):
    """绘制原始地图（mode='raw'）或膨胀后安全地图（mode='inflated'）。"""
    mode = mode.lower()
    if mode not in ("raw", "inflated"):
        raise ValueError("mode 必须为 raw 或 inflated")
    if mode == "inflated" and inflated is None:
        raise ValueError("inflated 模式需要膨胀后的栅格")

    W, H = len(base[0]), len(base)
    cell = 32
    left, top = 104, 164
    map_w, map_h = W * cell, H * cell
    panel_w, bottom = 500, 104
    cw, ch = left + map_w + panel_w, top + map_h + bottom
    img = Image.new("RGB", (cw, ch), PAGE)
    d = ImageDraw.Draw(img)

    # 标题区
    d.text((left, 28), "项目B ｜ 成员A · 结构与机构", font=_font(20, True), fill="#2563C4")
    title = "AGV-A04-L｜六组六层货架存取场景 · 原始栅格地图" if mode == "raw" else "AGV-A04-L｜六组六层货架存取场景 · 安全膨胀地图"
    d.text((left, 60), title, font=_font(38, True), fill=INK)
    sub = "50 × 40 格  ·  0.20 m/格  ·  10.0 m × 8.0 m  ·  六层货架 2排6组  ·  x=列  y=行  ·  0/1 栅格"
    d.text((left, 116), sub, font=_font(19), fill=MUTED)

    # 地图底板与投影
    shadow = (left + 8, top + 9, left + map_w + 8, top + map_h + 9)
    d.rounded_rectangle(shadow, radius=14, fill="#DCE3EB")
    d.rounded_rectangle((left - 4, top - 4, left + map_w + 4, top + map_h + 4), radius=12, fill=CARD, outline="#D5DDE7", width=2)

    cat = _category_by_cell(params)
    for y in range(H):
        for x in range(W):
            x0, y0 = left + x * cell, top + y * cell
            x1, y1 = x0 + cell, y0 + cell
            is_obstacle = base[y][x] == 1
            if is_obstacle:
                if (x, y) in cat:
                    color = CATEGORY.get(cat[(x, y)], CATEGORY["shelf"])
                else:
                    color = CATEGORY["wall"]
            elif mode == "inflated" and inflated[y][x] == 1:
                color = BAND
            else:
                color = FREE
            d.rectangle((x0, y0, x1, y1), fill=color)

    # 格线；障碍与膨胀带仍保持清晰边界
    for x in range(W + 1):
        xx = left + x * cell
        d.line((xx, top, xx, top + map_h), fill=GRID, width=1)
    for y in range(H + 1):
        yy = top + y * cell
        d.line((left, yy, left + map_w, yy), fill=GRID, width=1)

    # 膨胀带小斜线纹理，避免只靠颜色区分
    if mode == "inflated":
        for y in range(H):
            for x in range(W):
                if base[y][x] == 0 and inflated[y][x] == 1:
                    x0, y0 = left + x * cell, top + y * cell
                    for k in range(-cell, cell, 8):
                        ax, ay = x0 + max(0, k), y0 + max(0, -k)
                        bx, by = x0 + min(cell, k + cell), y0 + min(cell, cell - k)
                        if bx > ax and by > ay:
                            d.line((ax, ay, bx, by), fill="#EFC1BA", width=1)

    # 设施标签
    for ob in params.get("obstacles", []):
        label = ob.get("label") or ob.get("name")
        if not label:
            continue
        box = (left + int(ob["x0"]) * cell, top + int(ob["y0"]) * cell,
               left + (int(ob["x1"]) + 1) * cell, top + (int(ob["y1"]) + 1) * cell)
        size = 17 if ob["type"] in ("counter", "locker") else 15
        if ob["type"] == "staging":
            size = 14
        if ob["type"] == "charging":
            size = 14
        if ob["type"] == "shelf":
            size = 16
        _center_text(d, box, label, _font(size, True), "#FFFFFF")

    # 可选：BFS 连通性示意线。只用于证明该地图对起终点可达，不是成员D的 A* 交付。
    if route:
        pts = [(left + (x + 0.5) * cell, top + (y + 0.5) * cell) for x, y in route]
        d.line(pts, fill="#FFFFFF", width=9, joint="curve")
        d.line(pts, fill="#0F766E", width=5, joint="curve")

    # 起点/终点
    for key, color, letter in (("start", START, "S"), ("goal", GOAL, "G")):
        x, y = params[key]
        cx = left + (x + 0.5) * cell
        cy = top + (y + 0.5) * cell
        r = 13
        d.ellipse((cx - r - 3, cy - r - 3, cx + r + 3, cy + r + 3), fill="#FFFFFF")
        d.ellipse((cx - r, cy - r, cx + r, cy + r), fill=color)
        _center_text(d, (cx - r, cy - r, cx + r, cy + r), letter, _font(18, True), "#FFFFFF")

    # 坐标刻度（每 5 格）
    for x in range(0, W, 5):
        cx = left + (x + 0.5) * cell
        _center_text(d, (cx - 24, top + map_h + 10, cx + 24, top + map_h + 34), str(x), _font(14), MUTED)
    d.text((left + map_w - 86, top + map_h + 10), "x / 列 →", font=_font(15), fill=MUTED)
    for y in range(0, H, 5):
        cy = top + (y + 0.5) * cell
        _center_text(d, (left - 58, cy - 14, left - 12, cy + 14), str(y), _font(14), MUTED)
    d.text((left - 90, top - 38), "y / 行 ↓", font=_font(15), fill=MUTED)

    # 指北针
    nx, ny = left + map_w - 44, top + 38
    d.ellipse((nx - 25, ny - 25, nx + 25, ny + 25), fill="#FFFFFF", outline="#C7D1DC", width=2)
    d.polygon([(nx, ny - 17), (nx - 7, ny + 9), (nx, ny + 3), (nx + 7, ny + 9)], fill=INK)
    _center_text(d, (nx - 14, ny + 8, nx + 14, ny + 28), "N", _font(12, True), INK)

    # 右侧图例与参数卡
    px = left + map_w + 44
    py = top + 4
    d.text((px, py), "图例", font=_font(25, True), fill=INK)
    py += 46
    if mode == "raw":
        legend = [
            (FREE, "自由通行区（0）", "#CBD5E1"),
            (CATEGORY["wall"], LEGEND_NAMES["wall"], None),
            (CATEGORY["shelf"], LEGEND_NAMES["shelf"], None),
            (CATEGORY["counter"], LEGEND_NAMES["counter"], None),
            (CATEGORY["locker"], LEGEND_NAMES["locker"], None),
            (CATEGORY["staging"], LEGEND_NAMES["staging"], None),
            (CATEGORY["charging"], LEGEND_NAMES["charging"], None),
        ]
    else:
        legend = [
            (FREE, "安全可通行（膨胀后 0）", "#CBD5E1"),
            (CATEGORY["shelf"], "原始静态障碍（膨胀前 1）", None),
            (BAND, "新增安全膨胀带（不可通行）", BAND_EDGE),
        ]
    for color, text, edge in legend:
        d.rounded_rectangle((px, py, px + 35, py + 28), radius=5, fill=color, outline=edge or "#AEBBCB", width=1)
        d.text((px + 52, py + 1), text, font=_font(18), fill=INK)
        py += 43
    # 起终点图例（名称取 parameters.json 的 landmarks，避免代码与参数两套口径）
    goal_name = params.get("landmarks", {}).get("goal", {}).get("name") or "终点"
    for color, letter, text in ((START, "S", "起点：入库包裹暂存/装车位   " + str(tuple(params["start"]))),
                                (GOAL, "G", "终点：" + goal_name + "   " + str(tuple(params["goal"])))):
        d.ellipse((px + 3, py + 1, px + 31, py + 29), fill=color)
        _center_text(d, (px + 3, py + 1, px + 31, py + 29), letter, _font(15, True), "#FFFFFF")
        d.text((px + 52, py + 2), text, font=_font(17), fill=INK)
        py += 43
    if route:
        d.line((px + 4, py + 15, px + 32, py + 15), fill="#0F766E", width=5)
        d.text((px + 52, py + 2), "BFS 连通性校验示意（非 A*）", font=_font(17), fill=INK)
        py += 43

    # 关键参数卡（数字与 models 的实际计算一致）
    py += 8
    card_top = py
    d.rounded_rectangle((px, py, cw - 42, py + 358), radius=16, fill="#E6EEF8", outline="#D2DDEB", width=1)
    py += 18
    d.text((px + 22, py), "关键参数" if mode == "raw" else "安全边界校核", font=_font(22, True), fill=INK)
    py += 42
    r = params["robot"]
    m = params["map"]
    if mode == "raw":
        rows = [
            ("场景", params["scene"]["name"]),
            ("地图", "%d×%d 格 · %.2f m/格" % (W, H, m["resolution_m_per_cell"])),
            ("地图覆盖", "%.1f m × %.1f m" % (W * m["resolution_m_per_cell"], H * m["resolution_m_per_cell"])),
            ("原始障碍", "%d 格（含墙体）" % stats["raw_blocked"]),
            ("AGV 行驶包络", "%d×%d×%d mm" % (r["overall_length_m"] * 1000, r["overall_width_m"] * 1000, r["overall_height_m"] * 1000)),
            ("外包圆半径", "%.2f m（半对角线 %.4f m）" % (r["radius_m"], r["half_diagonal_m"])),
            ("作业目标", "%s %s" % (goal_name, tuple(params["goal"]))),
        ]
    else:
        rows = [
            ("膨胀半径 R", "%d 格 = %.2f m" % (r["radius_cells"], r["radius_cells"] * m["resolution_m_per_cell"])),
            ("原始障碍", "%d 格" % stats["raw_blocked"]),
            ("不可通行", "%d 格（原障碍 + 膨胀带）" % stats["inf_blocked"]),
            ("新增安全带", "%d 格" % (stats["inf_blocked"] - stats["raw_blocked"])),
            ("剩余可通行", "%d 格（%.1f%%）" % (stats["inf_free"], 100.0 * stats["inf_free"] / stats["total"])),
            ("起点/终点", "均在自由区" if stats["start_free"] and stats["goal_free"] else "异常"),
            ("连通性", "可达 · BFS最短 %d 步 = %.1f m" % (stats["steps"], stats["steps"] * m["resolution_m_per_cell"])),
        ]
    for key, value in rows:
        d.text((px + 22, py), key, font=_font(16), fill=MUTED)
        d.text((px + 148, py), value, font=_font(16, True), fill=INK)
        py += 38

    # 说明与页脚
    note_y = min(card_top + 376, ch - bottom + 20)
    note = "用途：给成员D提供 map_inflated 掩码；给成员C提供分辨率、坐标与包络尺寸。" if mode == "inflated" else "场景约定：南入口 x=21..28；两排共6组货架、每组6层（竖向另见六层示意图）；二维网格按地面投影取值。"
    d.text((left, ch - 58), note, font=_font(17), fill=INK)
    d.text((left, ch - 32), "成员A交付 ｜ 地图 · 机器人外形尺寸与载荷约束 · 障碍膨胀安全边界 ｜ 原始数据与生成代码见交付目录", font=_font(14), fill=MUTED)
    d.text((cw - 310, ch - 32), "A-CAINIAO / map v1.0", font=_font(14, True), fill="#8A98A8")

    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    img.save(path, optimize=True)
    return path


def render_sensitivity(rows, path):
    """绘制膨胀半径单因素敏感性柱状图；rows=[{R,cells,...}]。"""
    cw, ch = 1460, 1010
    img = Image.new("RGB", (cw, ch), PAGE)
    d = ImageDraw.Draw(img)
    d.text((90, 38), "项目B ｜ 成员A · 安全边界敏感性", font=_font(20, True), fill="#2563C4")
    d.text((90, 72), "膨胀半径 R 对可通行区域与连通性的影响", font=_font(38, True), fill=INK)
    d.text((90, 128), "单因素扫描：仅改变 map_inflate 的半径 R；地图、起终点、障碍物保持不变 · 50×40 格 · 0.20 m/格", font=_font(19), fill=MUTED)

    # 绘图区
    px0, py0, px1, py1 = 140, 252, 1340, 684
    d.rounded_rectangle((70, 188, 1390, 900), radius=18, fill=CARD, outline="#D5DDE7", width=2)
    maxv = 2000
    for tick in range(0, 2001, 400):
        yy = py1 - (py1 - py0) * tick / maxv
        d.line((px0, yy, px1, yy), fill="#E3E9F0", width=1)
        d.text((px0 - 70, yy - 12), str(tick), font=_font(16), fill=MUTED)
    d.text((92, 220), "格数", font=_font(16), fill=MUTED)
    n = len(rows)
    slot = (px1 - px0) / n
    bar_w = 118
    names = {1: "偏小", 2: "采用值", 3: "增大保护", 4: "失效边界"}
    for i, row in enumerate(rows):
        cx = px0 + slot * (i + 0.5)
        h = (py1 - py0) * row["inf_free"] / maxv
        color = "#14875A" if row["reachable"] else "#C6504B"
        d.rounded_rectangle((cx - bar_w / 2, py1 - h, cx + bar_w / 2, py1), radius=9, fill=color)
        label = "%d 格" % row["inf_free"]
        b = d.textbbox((0, 0), label, font=_font(22, True))
        d.text((cx - (b[2] - b[0]) / 2, py1 - h - 35), label, font=_font(22, True), fill=INK)
        d.text((cx - 65, py1 + 18), "R = %d" % row["R"], font=_font(24, True), fill=INK)
        d.text((cx - 82, py1 + 52), "%.1f m" % row["R_m"], font=_font(18), fill=MUTED)
        badge = "可达" if row["reachable"] else "不可达"
        bw = 88
        d.rounded_rectangle((cx - bw / 2, py1 + 84, cx + bw / 2, py1 + 116), radius=16, fill="#DDF3E9" if row["reachable"] else "#FBE4E1")
        _center_text(d, (cx - bw / 2, py1 + 84, cx + bw / 2, py1 + 116), badge, _font(16, True), "#126B49" if row["reachable"] else "#A43B35")
        d.text((cx - 32, 214), names.get(row["R"], ""), font=_font(16), fill=INK if row["R"] == 2 else MUTED)
    # 基础障碍、安全带堆叠指示（借用柱顶线的文字说明）
    d.text((94, 838), "绿色 = 膨胀后起终点仍可达；红色 = 起终点被安全带覆盖或通路被切断。", font=_font(17), fill=MUTED)
    # 结论按本次扫描结果动态生成，避免换终点后文案与柱状图不一致
    reach = [row for row in rows if row.get("reachable")]
    fail = [row for row in rows if not row.get("reachable")]

    def _span(items):
        if len(items) == 1:
            return "R=%d 格（%.2f m）" % (items[0]["R"], items[0]["R_m"])
        if all(b["R"] == a["R"] + 1 for a, b in zip(items, items[1:])):
            return "R=%d～%d 格（%.2f～%.2f m）" % (items[0]["R"], items[-1]["R"],
                                                   items[0]["R_m"], items[-1]["R_m"])
        return "、".join("R=%d 格（%.2f m）" % (r["R"], r["R_m"]) for r in items)

    if reach and fail:
        line1 = "结论：%s保持起终点可达；%s起失效（目标格被膨胀带覆盖或主通道被切断）。" % (
            _span(reach), _span(fail))
    elif reach:
        line1 = "结论：%s均保持起终点可达。" % _span(reach)
    else:
        line1 = "结论：所列膨胀半径下起终点均不可达。"
    d.text((90, 925), line1, font=_font(19, True), fill=INK)
    d.text((90, 958), "设计采用 R=2 格（0.40 m）；1.40 m 主通道仍保留 0.20 m 的额外半径余量。", font=_font(19, True), fill=INK)
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    img.save(path, optimize=True)
    return path
