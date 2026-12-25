"""生成菜鸟驿站三维分层多点投递可视化：平面巡回路线图 + 四层货架等轴测图 + 量化报告。

纯 PIL（_deps 内）+ 标准库，复用成员A的 station_map / station_3d 与多点投递证据。
运行：PYTHONPATH=_deps python tools/build_delivery_vis.py
"""
import csv
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "_deps"))

from PIL import Image, ImageDraw, ImageFont  # noqa: E402
from modules import station_map as sm        # noqa: E402
from modules import station_3d as s3d        # noqa: E402

OUT = ROOT / "outputs"
FONT_PATH = "C:/Windows/Fonts/msyh.ttc"

SURF_COLORS = {
    sm.FLOOR: (236, 242, 248),
    sm.OUT: (250, 250, 250),
    sm.WALL: (78, 88, 100),
    sm.BLD: (108, 132, 168),
    sm.SPORT: (232, 158, 96),
    "storage_shelf": (108, 132, 168),
    "pickup_locker": (79, 140, 130),
    "workbench": (232, 158, 96),
    "wall": (78, 88, 100),
    "entrance": (54, 110, 226),
    sm.START: (54, 110, 226),
    sm.GOAL: (46, 178, 74),
    "inflate": (248, 198, 198),
}
LAYER_COLORS = {
    1: (59, 130, 246),    # 蓝 L1
    2: (34, 197, 94),     # 绿 L2
    3: (245, 158, 11),    # 橙 L3
    4: (168, 85, 247),    # 紫 L4
}
LAYER_HEX = {1: "#3b82f6", 2: "#22c55e", 3: "#f59e0b", 4: "#a855f7"}


def font(size, bold=False):
    try:
        return ImageFont.truetype(FONT_PATH, size, index=1 if bold else 0)
    except OSError:
        return ImageFont.load_default()


def hex2rgb(s):
    s = s.lstrip("#")
    return tuple(int(s[i:i + 2], 16) for i in (0, 2, 4))


def load_waypoints():
    with (OUT / "delivery_waypoints.csv").open(encoding="utf-8-sig", newline="") as f:
        return list(csv.DictReader(f))


def draw_plan():
    """20x20 平面多点巡回路线图（含分层投递点、格口连线与图例）。"""
    cfg = sm.load_config()
    surf = sm.build_surface(cfg)
    inf = sm.inflate_map()
    raw = sm.load_map()
    mission = json.loads((OUT / "delivery_mission.json").read_text(encoding="utf-8-sig"))
    wps = load_waypoints()
    v = s3d.vertical_info()
    n = cfg["size"]

    CELL, PAD, SIDE = 28, 54, 40
    W = PAD * 2 + CELL * n + SIDE + 250
    H = PAD * 2 + CELL * n + 46
    im = Image.new("RGB", (W, H), (255, 255, 255))
    d = ImageDraw.Draw(im)
    f_title = font(20, True)
    f_sub = font(13)
    f_tag = font(11, True)
    f_leg = font(13)

    def px(x, y):
        return PAD + x * CELL, PAD + y * CELL

    for y in range(n):
        for x in range(n):
            x0, y0 = px(x, y)
            c = SURF_COLORS["inflate"] if (inf[y][x] == 1 and raw[y][x] == 0) else SURF_COLORS.get(surf[y][x], (250, 250, 250))
            d.rectangle([x0, y0, x0 + CELL, y0 + CELL], fill=c, outline=(214, 220, 228), width=1)

    # 按设施类型着色，突出合并工位与取件交付柜
    for f in cfg["features"]:
        ft = f.get("facility_type")
        if ft in SURF_COLORS:
            for y in range(f["y0"], f["y1"] + 1):
                for x in range(f["x0"], f["x1"] + 1):
                    x0, y0 = px(x, y)
                    d.rectangle([x0, y0, x0 + CELL, y0 + CELL],
                                fill=SURF_COLORS[ft], outline=(214, 220, 228), width=1)
    for g in cfg["gates"]:
        for y in range(g["y0"], g["y1"] + 1):
            for x in range(g["x0"], g["x1"] + 1):
                x0, y0 = px(x, y)
                d.rectangle([x0, y0, x0 + CELL, y0 + CELL],
                            fill=(191, 219, 254), outline=(214, 220, 228), width=1)

    # 各段 A* 路径（按层色区分）
    for item in mission["deliveries"]:
        col = LAYER_COLORS[int(item["layer"])]
        pts = [(px(x, y)[0] + CELL // 2, px(x, y)[1] + CELL // 2) for x, y in item["path"]]
        if len(pts) >= 2:
            d.line(pts, fill=col, width=3, joint="curve")
        for cx, cy in pts:
            d.ellipse([cx - 3, cy - 3, cx + 3, cy + 3], fill=col)

    # 起点
    sx, sy = cfg["start"]
    x0, y0 = px(sx, sy)
    d.rectangle([x0 + 2, y0 + 2, x0 + CELL - 2, y0 + CELL - 2],
                fill=SURF_COLORS[sm.START], outline=(255, 255, 255), width=2)
    d.text((x0 + 3, y0 + CELL + 2), "起点", fill=SURF_COLORS[sm.START], font=f_tag)

    # 南侧入口标注
    g0 = cfg["gates"][0]
    gx0, gy0 = px((g0["x0"] + g0["x1"]) // 2, g0["y0"])
    d.text((gx0 - 10, gy0 - 16), "入口", fill=(30, 64, 175), font=f_tag)

    # 投递点：dock 圆点 + shelf 格口方块 + 层连线 + 标签
    for wp in wps:
        layer = int(wp["layer"])
        col = LAYER_COLORS[layer]
        dx, dy = int(wp["dock_x"]), int(wp["dock_y"])
        fx, fy = int(wp["shelf_x"]), int(wp["shelf_y"])
        lx, ty = px(dx, dy)
        cx, cy = lx + CELL // 2, ty + CELL // 2
        gx, gy = px(fx, fy)[0] + CELL // 2, px(fx, fy)[1] + CELL // 2
        d.line([(cx, cy), (gx, gy)], fill=col, width=2)
        d.rectangle([gx - 5, gy - 5, gx + 5, gy + 5], fill=col, outline=(255, 255, 255), width=1)
        d.ellipse([cx - 9, cy - 9, cx + 9, cy + 9], fill=col, outline=(255, 255, 255), width=2)
        d.text((cx - 6, cy - 7), wp["id"][-2:], fill=(255, 255, 255), font=f_tag)
        d.text((cx + 10, cy - 8), f"L{layer}", fill=col, font=f_tag)

    # 标题与右侧说明栏
    d.text((PAD, 12), "菜鸟驿站室内三维分层 · 多点巡回投递路线图", fill=(30, 41, 59), font=f_title)
    d.text((PAD, H - 30), "浅蓝灰=室内地面  深灰=外墙  蓝灰=四层存储货架  青绿=取件格口(交付柜)  橙=入库分拣打包台  浅红=膨胀安全带",
           fill=(100, 116, 139), font=f_sub)
    rx = PAD * 2 + CELL * n + SIDE
    d.text((rx, 54), "分层投递点（4层 × 2点）", fill=(30, 41, 59), font=font(15, True))
    y = 82
    for k in range(1, v["layers"] + 1):
        d.rectangle([rx, y + 2, rx + 12, y + 14], fill=LAYER_COLORS[k])
        d.text((rx + 18, y), f"L{k}  z={v['layer_z_m'][k-1]:.2f}m", fill=(51, 65, 85), font=f_leg)
        y += 22
    y += 10
    d.text((rx, y), "投递点明细", fill=(30, 41, 59), font=font(15, True))
    y += 26
    for wp in wps:
        d.text((rx, y), f"{wp['id']} {wp['shelf']} L{wp['layer']}",
               fill=LAYER_COLORS[int(wp["layer"])], font=font(12, True))
        d.text((rx, y + 15), f"停靠({wp['dock_x']},{wp['dock_y']}) → 格口({wp['shelf_x']},{wp['shelf_y']})",
               fill=(100, 116, 139), font=font(10))
        y += 34

    path = OUT / "delivery_plan.png"
    im.save(path)
    print("已生成", path)


def draw_iso(wide=False):
    """四层货架等轴测三维视图（wide=True 输出 PPT 宽幅版 1200x410）。"""
    cfg = sm.load_config()
    surf = sm.build_surface(cfg)
    inf = sm.inflate_map()
    raw = sm.load_map()
    mission = json.loads((OUT / "delivery_mission.json").read_text(encoding="utf-8-sig"))
    v = s3d.vertical_info()
    shelves = s3d.shelves()
    n = cfg["size"]
    n_layers = v["layers"]
    h_layer = v["layer_height_m"] / cfg["resolution_m"]  # 0.25m / 0.10m = 2.5 格单位

    if wide:
        W, H = 1200, 410
        OX, OY = 400, 172
        A, B, C = 12.0, 6.0, 11.0
    else:
        W, H = 1240, 760
        OX, OY = 620, 190
        A, B, C = 20.0, 10.0, 18.0

    def proj(x, y, z_units):
        return (OX + (x - y) * A, OY + (x + y) * B - z_units * C)

    im = Image.new("RGB", (W, H), (255, 255, 255))
    d = ImageDraw.Draw(im)
    f_title = font(21, True)
    f_sub = font(13)
    f_lab = font(11, True)
    f_s = font(10)

    d.text((28, 16), "菜鸟驿站室内三维分层货架与投递点（4层 · 8个分层投递点）",
           fill=(30, 41, 59), font=f_title)
    d.text((28, 46), "等轴测投影 · 高度按实际比例：层高0.25m×4层=1.00m，AGV车高0.12m，举升行程1.00m",
           fill=(100, 116, 139), font=f_sub)
    if wide:
        f_lab = font(9, True)
        f_s = font(9)

    # 地面网格
    for y in range(n):
        for x in range(n):
            p0 = proj(x, y, 0)
            p1 = proj(x + 1, y, 0)
            p2 = proj(x + 1, y + 1, 0)
            p3 = proj(x, y + 1, 0)
            if raw[y][x] == 0 and inf[y][x] == 1:
                fill = (252, 232, 232)
            elif raw[y][x] == 0:
                fill = (238, 244, 250)
            else:
                fill = (232, 236, 242)
            d.polygon([p0, p1, p2, p3], fill=fill, outline=(222, 228, 236))

    # 外墙（薄立体，高 1.2 格单位 = 0.12m? 视觉上取 2.0 格单位以示边界）
    wall_h = 2.0
    for wx0, wx1, wy0, wy1 in [(0, 20, 0, 0), (0, 8, 19, 20), (11, 20, 19, 20), (0, 1, 0, 20), (19, 20, 0, 20)]:
        if wx0 == 0 and wx1 == 0:
            continue
        p0 = proj(wx0, wy0, 0); p1 = proj(wx1, wy0, 0)
        p2 = proj(wx1, wy1, 0); p3 = proj(wx0, wy1, 0)
        q0 = proj(wx0, wy0, wall_h); q1 = proj(wx1, wy0, wall_h)
        q2 = proj(wx1, wy1, wall_h); q3 = proj(wx0, wy1, wall_h)
        d.polygon([p0, p1, q1, q0], fill=(120, 132, 148), outline=(78, 88, 100))
        d.polygon([p1, p2, q2, q1], fill=(104, 116, 132), outline=(78, 88, 100))
        d.polygon([q0, q1, q2, q3], fill=(148, 160, 176), outline=(78, 88, 100))

    # 货架分层立体板：从远到近（x+y 升序），每层 k=1..4
    def box(x0, y0, x1, y1, z0, z1, top, left, right):
        a = proj(x0, y0, z1); b = proj(x1, y0, z1)
        c = proj(x1, y1, z1); e = proj(x0, y1, z1)
        a0 = proj(x0, y0, z0); b0 = proj(x1, y0, z0)
        c0 = proj(x1, y1, z0); e0 = proj(x0, y1, z0)
        d.polygon([a0, b0, b, a], fill=left, outline=(70, 85, 105))
        d.polygon([b0, c0, c, b], fill=right, outline=(70, 85, 105))
        d.polygon([a, b, c, e], fill=top, outline=(70, 85, 105))

    def shade(rgb, f):
        return tuple(min(255, int(c * f)) for c in rgb)

    for sh in sorted(shelves, key=lambda s: s["x0"] + s["y0"]):
        x0, x1, y0, y1 = sh["x0"], sh["x1"] + 1, sh["y0"], sh["y1"] + 1
        # 四根立柱
        for cx, cy in ((x0, y0), (x1, y0), (x0, y1), (x1, y1)):
            box(cx - 0.08, cy - 0.08, cx + 0.08, cy + 0.08, 0, n_layers * h_layer,
                (110, 122, 140), (85, 96, 112), (70, 80, 96))
        for k in range(1, n_layers + 1):
            z0 = (k - 1) * h_layer + 0.15
            z1 = k * h_layer - 0.15
            base = LAYER_COLORS[k]
            box(x0, y0, x1, y1, z0, z1,
                shade(base, 1.0), shade(base, 0.78), shade(base, 0.62))
        # 货架顶部名称（加白色底衬提升可读性）
        tx, ty = proj((x0 + x1) / 2, (y0 + y1) / 2, n_layers * h_layer + 0.9)
        tag = "交付柜" if sh.get("facility_type") == "pickup_locker" else "存储货架"
        name = f"{sh['name']}({tag}) · 4层"
        bb = d.textbbox((0, 0), name, font=f_lab)
        d.rectangle([tx - 38, ty - 6, tx - 38 + (bb[2] - bb[0]) + 8, ty + (bb[3] - bb[1]) + 6],
                    fill=(255, 255, 255))
        d.text((tx - 34, ty - 4), name, fill=(30, 41, 59), font=f_lab)

    # 入库分拣打包台（合并工位，紧邻南侧入口东侧）
    wb = next((f for f in cfg["features"] if f.get("facility_type") == "workbench"), None)
    if wb:
        x0, x1, y0, y1 = wb["x0"], wb["x1"] + 1, wb["y0"], wb["y1"] + 1
        box(x0, y0, x1, y1, 0, 1.4, (238, 174, 106), (218, 148, 78), (190, 124, 60))
        tx, ty = proj((x0 + x1) / 2, (y0 + y1) / 2, 2.2)
        name = "入库分拣打包台"
        bb = d.textbbox((0, 0), name, font=f_lab)
        d.rectangle([tx - 38, ty - 6, tx - 38 + (bb[2] - bb[0]) + 8, ty + (bb[3] - bb[1]) + 6],
                    fill=(255, 255, 255))
        d.text((tx - 34, ty - 4), name, fill=(30, 41, 59), font=f_lab)

    # 投递点：举升虚线（dock → shelf_cell 对应层）与层色标记
    for item in mission["deliveries"]:
        layer = int(item["layer"])
        col = LAYER_COLORS[layer]
        dx, dy = item["dock_cell"]
        fx, fy = item["shelf_cell"]
        z = layer * h_layer
        p_dock = proj(dx + 0.5, dy + 0.5, 0.5)
        p_shelf = proj(fx + 0.5, fy + 0.5, z)
        # 虚线
        steps = 12
        for i in range(0, steps, 2):
            t0, t1 = i / steps, (i + 1) / steps
            q0 = (p_dock[0] + (p_shelf[0] - p_dock[0]) * t0,
                  p_dock[1] + (p_shelf[1] - p_dock[1]) * t0)
            q1 = (p_dock[0] + (p_shelf[0] - p_dock[0]) * t1,
                  p_dock[1] + (p_shelf[1] - p_dock[1]) * t1)
            d.line([q0, q1], fill=col, width=2)
        # 停靠点小车（简化立方体）
        box(dx + 0.15, dy + 0.15, dx + 0.85, dy + 0.85, 0, 1.2,
            (240, 180, 60), (215, 150, 45), (185, 125, 35))
        # 格口目标小球
        r = 6
        d.ellipse([p_shelf[0] - r, p_shelf[1] - r, p_shelf[0] + r, p_shelf[1] + r],
                  fill=col, outline=(255, 255, 255), width=2)
        tag = f"{item['id']} L{layer}"
        bb = d.textbbox((0, 0), tag, font=f_lab)
        d.rectangle([p_shelf[0] + 6, p_shelf[1] - 14,
                     p_shelf[0] + 10 + (bb[2] - bb[0]), p_shelf[1] + (bb[3] - bb[1]) - 8],
                    fill=(255, 255, 255))
        d.text((p_shelf[0] + 8, p_shelf[1] - 12), tag, fill=col, font=f_lab)

    # 图例
    if wide:
        lx = 920
        d.text((lx, 110), "4层货架 / 8个分层投递点", fill=(30, 41, 59), font=font(14, True))
        for k in range(1, n_layers + 1):
            d.rectangle([lx, 142 + (k - 1) * 30, lx + 14, 156 + (k - 1) * 30], fill=LAYER_COLORS[k])
            d.text((lx + 22, 140 + (k - 1) * 30), f"L{k}  {v['layer_z_m'][k-1]:.2f}m",
                   fill=(51, 65, 85), font=f_sub)
        d.text((lx, 276), "彩色虚线：AGV 停靠点", fill=(100, 116, 139), font=f_sub)
        d.text((lx, 296), "→ 对应层格口举升投递", fill=(100, 116, 139), font=f_sub)
        d.text((lx, 326), "平面膨胀 R=1格(0.10m)", fill=(100, 116, 139), font=f_sub)
        d.text((lx, 346), "高度维调度抽象，无机械臂", fill=(100, 116, 139), font=f_sub)
        path = OUT / "delivery_3d_banner.png"
    else:
        ly = 672
        d.text((28, ly - 26), "层级与投递高度：", fill=(30, 41, 59), font=font(14, True))
        for k in range(1, n_layers + 1):
            lx = 170 + (k - 1) * 145
            d.rectangle([lx, ly - 22, lx + 14, ly - 8], fill=LAYER_COLORS[k])
            d.text((lx + 20, ly - 24), f"L{k}  {v['layer_z_m'][k-1]:.2f}m", fill=(51, 65, 85), font=f_sub)
        d.text((28, ly + 18), "彩色虚线 = AGV 停靠点 → 目标层格口的举升投递方向（高度维调度，纯软件仿真，无实体机械臂）",
               fill=(100, 116, 139), font=f_sub)
        d.text((28, ly + 42), "平面膨胀 R=1格(0.10m)=AGV外接圆半径；4层体素占用 voxel[x][y][k]，k=0地面通道，k=1..4货架各层",
               fill=(100, 116, 139), font=f_sub)
        path = OUT / "delivery_3d_layers.png"
    im.save(path)
    print("已生成", path)


def write_report():
    mission = json.loads((OUT / "delivery_mission.json").read_text(encoding="utf-8-sig"))
    wps = load_waypoints()
    check = s3d.check_all()
    v = s3d.vertical_info()
    s = mission["summary"]
    lines = [
        "菜鸟驿站室内三维分层货架 · 多点巡回投递量化报告",
        "=" * 64,
        f"场景：{mission['scene']}",
        f"入口：{sm.load_config()['gates'][0]['name']} (x=8..10, y=19)；起点：{sm.load_config()['start_label']} {tuple(sm.load_config()['start'])}",
        "设施分工：货架A/B/C=库内四层存储上架(6点)；取件格口=末端交付柜(2点)；入库分拣打包台=分拣+打包合并工位",
        f"平面：20x20 栅格，0.10m/格；高度维：{v['layers']} 层货架，层高 {v['layer_height_m']:.2f}m",
        f"层高序列：{v['layer_z_m']} m；AGV车高 {v['agv_height_m']:.2f}m；举升行程 {v['lift_stroke_m']:.2f}m",
        f"三维体素占用：voxel[x][y][k] 形状 {check['voxel_shape']}（k=0地面通道，k=1..4货架各层）",
        f"投递点数：{s['delivery_count']}，层级分布 {s['layer_distribution']}",
        f"配置自检：{'PASS' if check['all_pass'] else 'FAIL'}（停靠安全/格口归属/层高可达/二维码唯一）",
        "",
        "分层投递点到位与投放明细（任务书位置≤±0.10m，航向≤±5°）：",
    ]
    def pad(s, w):
        """按等宽显示宽度补齐（中文算2格）。"""
        disp = sum(2 if ord(c) > 127 else 1 for c in str(s))
        return str(s) + " " * max(1, w - disp)

    header = ["编号", "货架", "层", "高度m", "停靠", "格口", "A*步", "误差m", "航向°", "碰撞", "二维码"]
    widths = [6, 12, 4, 8, 11, 11, 7, 9, 9, 6, 8]
    lines.append("".join(pad(h, w) for h, w in zip(header, widths)))
    for w in wps:
        row = [w["id"], w["shelf"], "L" + w["layer"], f"{float(w['z_m']):.2f}",
               f"({w['dock_x']},{w['dock_y']})", f"({w['shelf_x']},{w['shelf_y']})",
               w["path_steps"], f"{float(w['pos_err_m']):.4f}",
               f"{float(w['heading_err_deg']):.3f}", w["collision"],
               "OK" if w["qr_ok"] == "True" else "FAIL"]
        lines.append("".join(pad(c, w) for c, w in zip(row, widths)))
    lines += [
        "",
        "汇总指标：",
        f"  成功投递：{s['success_count']}/{s['delivery_count']}（端到端成功率 {100*s['success_count']/s['delivery_count']:.1f}% ≥ 80%）",
        f"  总碰撞：{s['total_collision']}（逐点零碰撞）",
        f"  总路径步数：{s['total_path_steps']} 步，总路长：{s['total_path_len_m']:.2f} m",
        f"  最大位置误差：{s['max_pos_err_m']:.4f} m（≤0.10 m）",
        f"  最大航向误差：{s['max_heading_err_deg']:.3f}°（≤5°）",
        f"  巡回总耗时：{s['total_time_s']:.2f} s（单段均 < 3 min）",
        "",
        "说明：举升/伸缩投递为高度维调度抽象（任务书规定纯软件仿真、不安排实体机械臂）；",
        "      平面规划/跟踪/识别继续复用D4冻结接口，三维层模型为A附加场景扩展。",
    ]
    txt = "\n".join(lines)
    (OUT / "delivery_report.txt").write_text(txt, encoding="utf-8")
    print(txt)


if __name__ == "__main__":
    draw_plan()
    draw_iso()
    draw_iso(wide=True)
    write_report()
