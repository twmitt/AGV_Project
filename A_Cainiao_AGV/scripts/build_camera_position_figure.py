# -*- coding: utf-8 -*-
"""导出 AGV-A03 双相机位置图（PNG）。

依据 SolidWorks 总装 AGV_Cainiao_Station.step、parameters.json 与实拍渲染图，
绘制车头固定相机局部侧视、整机侧视相机位置、腕部相机实拍特写与参数对照表。
输出：outputs/A03_camera_positions.png
"""
from __future__ import annotations

from pathlib import Path
from PIL import Image, ImageDraw

import build_report_figures as oldfig

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "outputs" / "A03_camera_positions.png"
PREV = ROOT / "outputs" / "solidworks" / "previews"

font = oldfig.font
INK, MUTED, BLUE, ORANGE, GREEN, PAGE = (
    oldfig.INK, oldfig.MUTED, oldfig.BLUE, oldfig.ORANGE, oldfig.GREEN, oldfig.PAGE)
LINE = "#D8E0EA"
GRID = "#E9EEF4"
SOFT_BLUE = "#E8F0F8"
SOFT_ORANGE = "#FDF0E4"
DARK = "#1E2630"

W, H = 2000, 1520
im = Image.new("RGB", (W, H), PAGE)
d = ImageDraw.Draw(im)


def card(box, radius=22, fill="#FFFFFF", outline=LINE):
    d.rounded_rectangle(box, radius=radius, fill=fill, outline=outline, width=2)


def wrap_text(text, fnt, max_w):
    """按像素宽度逐字换行（兼容中英文）。"""
    out = []
    for para in text.split("\n"):
        line = ""
        for ch in para:
            if line and fnt.getlength(line + ch) > max_w:
                out.append(line)
                line = ch
            else:
                line += ch
        if line:
            out.append(line)
    return out


def arrow(p0, p1, fill=ORANGE, width=4, head=14):
    d.line([p0, p1], fill=fill, width=width)
    import math
    a = math.atan2(p1[1] - p0[1], p1[0] - p0[0])
    for s in (-1, 1):
        ang = a + math.pi + s * 0.45
        d.line([p1, (p1[0] + head * math.cos(ang), p1[1] + head * math.sin(ang))],
               fill=fill, width=width)


def callout(anchor, box, text, color=ORANGE, lines=1):
    """带引线的小标签。"""
    ax, ay = anchor
    bx, by, bw, bh = box
    tx = (bx + bw / 2) if ax > bx + bw / 2 else (bx + bw / 2)
    ty = by + bh / 2
    d.line([(ax, ay), (tx, ty)], fill=color, width=3)
    d.ellipse((ax - 6, ay - 6, ax + 6, ay + 6), fill=color, outline="#FFFFFF", width=2)
    d.rounded_rectangle(box, radius=10, fill="#FFFFFF", outline=color, width=2)
    d.text((bx + 14, by + 10), text, font=font(19, True), fill=color)


# ---------------- 页眉 ----------------
d.rectangle((0, 0, W, 10), fill=BLUE)
d.text((60, 28), "项目B ｜ 成员A · 结构与机构 ｜ 相机位置实测图", font=font(24, True), fill=BLUE)
d.text((60, 66), "AGV-A03 双相机位置与安装结构", font=font(56, True), fill=INK)
d.text((62, 140),
       "依据 AGV_Cainiao_Station.step / parameters.json / SolidWorks 实拍  ·  单位 mm  ·  坐标系：+X 车头前进，+Y 竖直向上，Z 左右",
       font=font(22), fill=MUTED)

# ---------------- 面板 A：车头固定相机局部侧视 ----------------
card((60, 190, 990, 930))
d.text((92, 214), "① 车头固定相机 VisionCamera（局部侧视 · X–Y 平面）", font=font(30, True), fill=INK)
d.text((92, 256), "独立顶层零件，装在前挡板内侧支架上；镜头朝 +X，固定不随臂/升降运动", font=font(19), fill=MUTED)

# 坐标映射：X 150..430 -> px 160..832；Y 110..370 -> py 850..226
S = 2.4
OX, OY = 160.0, 850.0


def P(x, y):
    return (OX + (x - 150.0) * S, OY - (y - 110.0) * S)


# 网格
for xv in range(150, 431, 25):
    px, _ = P(xv, 110)
    d.line([(px, 280), (px, 850)], fill=GRID, width=1)
    if xv % 50 == 0:
        d.text((px - 20, 858), str(xv), font=font(14), fill=MUTED)
for yv in range(110, 371, 25):
    _, py = P(150, yv)
    d.line([(130, py), (900, py)], fill=GRID, width=1)
    if yv % 50 == 0:
        d.text((80, py - 10), str(yv), font=font(14), fill=MUTED)
d.text((132, 290), "Y/mm", font=font(15, True), fill=MUTED)
d.text((842, 858), "X/mm", font=font(15, True), fill=MUTED)
# 坐标轴原点箭头
arrow((130, 850), (915, 850), fill="#9AA8B8", width=2, head=9)
arrow((130, 850), (130, 275), fill="#9AA8B8", width=2, head=9)

# 底盘甲板（只画 x=150..270 的部分）与前防撞杠（底部按视窗 Y=110 裁切）
x0, y0 = P(150, 235)
x1, y1 = P(270, 110)
d.rectangle((x0, y0, x1, y1), fill="#2A3540", outline=DARK, width=2)
d.text((x0 + 12, y0 + 18), "MainDeck 甲板", font=font(16), fill="#D8E0EA")
x0, y0 = P(267, 125)
x1, y1 = P(318, 110)
d.rectangle((x0, y0, x1, y1), fill="#2A3540", outline=DARK, width=2)
d.text((x0 + 4, y0 - 22), "FrontBumper", font=font(14), fill="#D8E0EA")

# 前承托梁 FrontCarrierBeam (242..292, 218..240)
x0, y0 = P(242, 240)
x1, y1 = P(292, 218)
d.rectangle((x0, y0, x1, y1), fill="#33414E", outline=DARK, width=2)
# 相机底座 CameraBase (282..312, 230..246)
x0, y0 = P(282, 246)
x1, y1 = P(312, 230)
d.rectangle((x0, y0, x1, y1), fill="#2A3540", outline=DARK, width=2)
# 相机立柱 CameraMast (x≈285..315, y=236..323)
x0, y0 = P(285, 323)
x1, y1 = P(315, 236)
d.rectangle((x0, y0, x1, y1), fill="#33414E", outline=DARK, width=2)

# LiDAR (中心225，r36，y=260..305)
x0, y0 = P(189, 305)
x1, y1 = P(261, 260)
d.rounded_rectangle((x0, y0, x1, y1), radius=8, fill=DARK, outline="#4C5A67", width=2)
x0w, y0w = P(201, 305)
x1w, y1w = P(249, 301)
d.rectangle((x0w, y0w, x1w, y1w), fill="#24527A")
d.text((P(225, 272)[0] - 42, P(225, 272)[1]), "LiDAR", font=font(17, True), fill="#D8E0EA")

# VisionCamera 机身 (288..313.5, 317..345) + 顶条 + 前玻璃 + 镜头
x0, y0 = P(288, 345)
x1, y1 = P(313.5, 317)
d.rounded_rectangle((x0, y0, x1, y1), radius=7, fill=DARK, outline="#4C5A67", width=2)
x0, y0 = P(292, 347)
x1, y1 = P(309, 345)
d.rectangle((x0, y0, x1, y1), fill=ORANGE)
x0, y0 = P(313.5, 340)
x1, y1 = P(316.5, 322)
d.rectangle((x0, y0, x1, y1), fill="#24527A", outline="#7D94A8", width=1)
lx, ly = P(320, 331)
d.rectangle((P(316.2, 337)[0], P(316.2, 337)[1], P(320, 325)[0], P(320, 325)[1]),
            fill="#9AA6B3", outline=DARK, width=1)
# 光轴
d.line([(lx, ly), (900, ly)], fill=ORANGE, width=3)
for xx in range(int(lx) + 18, 900, 22):
    d.line([(xx, ly - 6), (xx + 10, ly + 6)], fill=ORANGE, width=2)
d.text((700, 290), "名义光轴 +X 水平", font=font(18, True), fill=ORANGE)

# 尺寸标注：相机镜头 y=331 与 LiDAR 顶 y=305
xa, ya = P(261, 305)
xb, yb = P(320, 331)
d.line([(xa, ya), (xb, ya)], fill=MUTED, width=2)
d.line([(xb, ya), (xb, yb)], fill=ORANGE, width=3)
d.line([(xa, ya - 8), (xa, ya + 8)], fill=MUTED, width=2)
d.text((xa - 105, ya - 28), "Δx=95 mm", font=font(16), fill=MUTED)
d.text((xb + 8, (ya + yb) / 2 - 10), "+26 mm", font=font(15, True), fill=ORANGE)

callout((lx, ly), (605, 380, 350, 62), "镜头中心 (320, 331, ±27.5)", color=ORANGE)
callout((P(300, 250)[0], P(300, 250)[1]), (605, 470, 350, 62), "底座+立柱接前承托梁", color=BLUE)
d.rounded_rectangle((92, 878, 958, 914), radius=8, fill=SOFT_BLUE)
d.text((108, 884),
       "说明：文档称“LiDAR 上方”，按实几何是 LiDAR 前方约 95 mm、镜头高 26 mm；双目 z=±27.5，中央 IR z=0。",
       font=font(17), fill=INK)

# ---------------- 面板 B：整机侧视 + 腕部相机实拍 ----------------
card((1020, 190, 1940, 930))
d.text((1052, 214), "② 整机侧视：两台相机位置对照（X–Y 平面）", font=font(30, True), fill=INK)
d.text((1052, 256), "车头相机固定；腕部相机随臂/升降，不随伸缩段平移", font=font(19), fill=MUTED)

S2 = 0.285
OX2, OY2 = 1110.0, 860.0


def Q(x, y):
    return (OX2 + (x + 350.0) * S2, OY2 - y * S2)


# 参考网格：高度线
for yv in range(0, 2051, 500):
    _, py = Q(0, yv)
    d.line([(1060, py), (1440, py)], fill=GRID, width=1)
    d.text((1028, py - 10), str(yv), font=font(14), fill=MUTED)
d.text((1026, 282), "Y/mm", font=font(15, True), fill=MUTED)

# 底盘
d.rectangle((Q(-318, 288)[0], Q(-318, 288)[1], Q(318, 0)[0], Q(318, 0)[1]),
            fill=DARK, outline="#4C5A67", width=2)
# 升降柱 + 三级
for (xa, xb, ya, yb, col) in [
    (-41, 111, 100, 442, "#2A3540"),
    (-17.5, 93, 96, 1342, "#33414E"),
    (-8.5, 84, 103, 1642, "#3D4B59"),
    (-21, 91, 110, 1942, "#485767"),
]:
    d.rectangle((Q(xa, yb)[0], Q(xa, yb)[1], Q(xb, ya)[0], Q(xb, ya)[1]),
                fill=col, outline=DARK, width=1)
d.line([Q(35, 442), Q(35, 1410)], fill=ORANGE, width=3)
# 简化的臂（初态与高位）
d.line([Q(35, 1410), Q(-20, 1845), Q(260, 1910)], fill=ORANGE, width=7)
for x, y in [(35, 1410), (-20, 1845), (260, 1910)]:
    px, py = Q(x, y)
    d.ellipse((px - 8, py - 8, px + 8, py + 8), fill=ORANGE, outline=DARK, width=2)

# LiDAR 与车头相机
px, py = Q(225, 282)
d.ellipse((px - 8, py - 8, px + 8, py + 8), fill="#24527A", outline="#9AA6B3", width=2)
px, py = Q(320, 331)
d.ellipse((px - 9, py - 9, px + 9, py + 9), fill=ORANGE, outline="#FFFFFF", width=2)
d.line([(px + 10, py), (px + 52, py)], fill=ORANGE, width=2)

# 腕部相机初态与高位
p0 = Q(226.943, 667.548)
p1 = Q(387.2, 1923.0)
arrow(p0, p1, fill=GREEN, width=3, head=11)
for (pt, lab, col) in [(p0, "初态 (226.9, 667.5)", GREEN), (p1, "高位 (387.2, 1923.0)", GREEN)]:
    d.ellipse((pt[0] - 9, pt[1] - 9, pt[0] + 9, pt[1] + 9), fill=col, outline="#FFFFFF", width=2)
d.text((p0[0] + 16, p0[1] - 8), "腕部相机初态 (226.9, 667.5)", font=font(15, True), fill=GREEN)
d.line([(p1[0], p1[1]), (p1[0] + 16, 292)], fill=GREEN, width=2)
d.text((p1[0] + 20, 282), "高位 (387.2, 1923.0)", font=font(15, True), fill=GREEN)
d.text((Q(320, 331)[0] - 100, Q(320, 331)[1] - 32), "车头相机 (320, 331)", font=font(15, True), fill=ORANGE)
d.text((Q(225, 282)[0] - 112, Q(225, 282)[1] + 12), "LiDAR", font=font(14), fill=MUTED)

# 右侧：SolidWorks 腕部相机实拍特写
d.text((1470, 340), "③ SolidWorks 实拍：腕部近距相机", font=font(23, True), fill=INK)
d.text((1470, 372), "集成于 WristBoomBase 外筒上方（非独立顶层件）", font=font(16), fill=MUTED)
crop = Image.open(PREV / "agv_grasp_closeup_closed.png").convert("RGB")
# 裁出腕部相机与安装座区域
crop = crop.crop((650, 120, 1350, 720))
crop.thumbnail((420, 420))
cx, cy = 1480, 410
d.rounded_rectangle((cx - 4, cy - 4, cx + crop.width + 4, cy + crop.height + 4),
                    radius=12, fill="#FFFFFF", outline=LINE, width=2)
im.paste(crop, (cx, cy))
d.rounded_rectangle((1470, 830, 1908, 906), radius=10, fill=SOFT_ORANGE, outline=ORANGE, width=2)
d.text((1486, 840), "2 镜头 + 中央 IR + 绿色状态灯；光轴 +X 水平", font=font(16, True), fill=INK)
d.text((1486, 872), "FOV / 俯仰 / 标定 / 识别算法未验证", font=font(16), fill=MUTED)

# ---------------- 底部参数表（白底，无隔行阴影） ----------------
card((60, 960, 1940, 1470))
d.text((92, 984), "④ 双相机位置与接口参数（已核对 STEP 实体与 parameters.json）", font=font(30, True), fill=INK)

cols = [92, 300, 540, 980, 1440, 1908]
headers = ["相机位", "STEP / 总装归属", "关键坐标 (mm)", "安装与运动", "用途与边界"]
hy = 1036
row_h = 170
table_bottom = hy + 48 + 2 * row_h
d.rectangle((cols[0], hy, cols[-1], hy + 48), fill=SOFT_BLUE)
for i, h in enumerate(headers):
    d.text((cols[i] + 12, hy + 10), h, font=font(19, True), fill=BLUE)
for x in cols:
    d.line([(x, hy), (x, table_bottom)], fill=LINE, width=1)
d.line([(cols[0], hy), (cols[-1], hy)], fill=LINE, width=2)
d.line([(cols[0], hy + 48), (cols[-1], hy + 48)], fill=LINE, width=2)
d.line([(cols[0], hy + 48 + row_h), (cols[-1], hy + 48 + row_h)], fill=LINE, width=2)
d.line([(cols[0], table_bottom), (cols[-1], table_bottom)], fill=LINE, width=2)

rows = [
    ["vision_camera\n车头固定前向", "独立顶层零件 VisionCamera-1，12 个实体",
     "包围盒 x=282..320, y=221..347, z=±48\n双目镜头中心 (320, 331, ±27.5)\n中央 IR (320, 331, 0)",
     "前挡板内侧支架接前承托梁；LiDAR 前方 95 mm、高 26 mm；固定，不随臂/升降",
     "保留低位停靠点/格口 QR 的 IDENTIFY 接口；看不到高处各层码"],
    ["wrist_camera\n腕部近距", "集成在 WristBoomBase 内 9 个实体（无独立顶层件）",
     "镜头中心 初态 (226.943, 667.548, 0)\n→ 高位 (387.2, 1923.0, 0)\n名义光轴工具 +X 水平",
     "外筒上方，随 J4/肩肘/三级升降；两节伸缩段在其前方滑动，相机不随之平移",
     "高位层口/货箱标签近距观察预留；FOV/俯仰/标定未验证，A 包不实现 decode_qr"],
]
cell_fnt = font(16)
for r, row in enumerate(rows):
    ry = hy + 48 + r * row_h
    for i, cell in enumerate(row):
        lines = wrap_text(cell, cell_fnt, cols[i + 1] - cols[i] - 24)
        for k, line in enumerate(lines):
            d.text((cols[i] + 12, ry + 12 + k * 28), line,
                   font=font(17, True) if i == 0 else cell_fnt,
                   fill=(ORANGE if i == 0 else INK))

d.text((92, table_bottom + 18),
       "边界：图纸仅表达相机安装结构与位置；LiDAR 属激光雷达不计相机；按相机位计 2 台，按镜头计 4 个可见光镜头 + 2 个 IR。",
       font=font(18), fill=MUTED)

im.save(OUT, "PNG")
print("saved:", OUT, im.size)
