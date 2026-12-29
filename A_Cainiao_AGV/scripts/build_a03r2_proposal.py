# -*- coding: utf-8 -*-
"""AGV-A03-R 改装方案对比图：参考蓝图 vs 现 A03-R 问题 vs 改装后 A03-R2 方案。

输出：outputs/A03R2_redesign_proposal.png
注意：右栏为改装方案示意（非 SolidWorks 实拍），待用户确认后再重建三维模型。
"""
from __future__ import annotations

import math
from pathlib import Path
from PIL import Image, ImageDraw

import build_report_figures as oldfig

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "outputs" / "A03R2_redesign_proposal.png"
BLUEPRINT = Path("D:/作业/111")
SHOT = Path("C:/Users/李梦鑫/.workbuddy/clipboard-images/clipboard-2026-12-29T02-49-22-172Z-46d84499.jpg")
CLOSEUP = ROOT / "outputs" / "solidworks_ref" / "previews" / "a03r_closeup_final.png"

font = oldfig.font
INK, MUTED, BLUE, ORANGE, GREEN, PAGE = (
    oldfig.INK, oldfig.MUTED, oldfig.BLUE, oldfig.ORANGE, oldfig.GREEN, oldfig.PAGE)
LINE = "#D8E0EA"
GRID = "#E9EEF4"
SOFT_BLUE = "#E8F0F8"
SOFT_ORANGE = "#FDF0E4"
SOFT_RED = "#FDECEA"
RED = "#D6453A"
DARK = "#1E2630"
BROWN = "#B9895F"
TAPE = "#E4C79F"

W, H = 2400, 1620
im = Image.new("RGB", (W, H), PAGE)
d = ImageDraw.Draw(im)


def card(box, radius=22, fill="#FFFFFF", outline=LINE):
    d.rounded_rectangle(box, radius=radius, fill=fill, outline=outline, width=2)


def badge(num, cx, cy, color=BLUE, r=18):
    d.ellipse((cx - r, cy - r, cx + r, cy + r), fill=color, outline="#FFFFFF", width=2)
    txt = str(num)
    f = font(18, True)
    w = f.getlength(txt)
    d.text((cx - w / 2, cy - 14), txt, font=f, fill="#FFFFFF")


def leader(p0, p1, color=BLUE, width=3):
    d.line([p0, p1], fill=color, width=width)
    d.ellipse((p0[0] - 5, p0[1] - 5, p0[0] + 5, p0[1] + 5), fill=color)


def paste_fit(path, box, bg="#FFFFFF"):
    x0, y0, x1, y1 = box
    src = Image.open(path).convert("RGB")
    src.thumbnail((x1 - x0 - 8, y1 - y0 - 8), Image.LANCZOS)
    px = x0 + (x1 - x0 - src.width) // 2
    py = y0 + (y1 - y0 - src.height) // 2
    d.rounded_rectangle((x0, y0, x1, y1), radius=10, fill=bg, outline=LINE, width=1)
    im.paste(src, (px, py))
    return (px, py, src.width, src.height)


# ---------------- 页眉 ----------------
d.rectangle((0, 0, W, 10), fill=BLUE)
d.text((56, 26), "项目B ｜ 成员A · 结构与机构 ｜ 改装方案对比（方案示意，尚未重建三维模型）",
       font=font(24, True), fill=BLUE)
d.text((56, 64), "AGV-A03-R 改装：货物放自己车上 + 修正下挂抓夹", font=font(56, True), fill=INK)
d.text((58, 138),
       "依据参考蓝图 D:\\作业\\111 与现 A03-R 实拍对照  ·  载货姿态：臂收拢待命、双爪张开  ·  图纸仅表达方案，不代表已完成的 SolidWorks 几何",
       font=font(21), fill=MUTED)

# ---------------- 三栏卡片 ----------------
P1 = (50, 190, 800, 1200)
P2 = (825, 190, 1575, 1200)
P3 = (1600, 190, 2350, 1200)
for p in (P1, P2, P3):
    card(p)

d.text((82, 214), "① 参考蓝图 D:\\作业\\111", font=font(30, True), fill=INK)
d.text((82, 254), "蓝图中货物本应落在车身上，爪从相机头下挂", font=font(18), fill=MUTED)

d.text((857, 214), "② 现 A03-R 觉得别扭的地方", font=font(30, True), fill=INK)
d.text((857, 254), "货悬在臂端、长指像刀片、甲板没有货位", font=font(18), fill=MUTED)

d.text((1632, 214), "③ 改装后 A03-R2 方案（示意）", font=font(30, True), fill=INK)
d.text((1632, 254), "甲板内凹货舱载货 + 臂收拢待命 + 双爪张开", font=font(18), fill=MUTED)

# ---------------- 栏 1：蓝图 + 标注 ----------------
bx, by, bw, bh = paste_fit(BLUEPRINT, (130, 300, 720, 900), bg="#1D333C")
# 蓝图特征点（相对裁图坐标估算）
leader((bx + bw * 0.46, by + bh * 0.68), (bx + bw * 0.14, by + bh * 0.92), color=ORANGE)
badge(1, bx + bw * 0.14, by + bh * 0.92, ORANGE)
leader((bx + bw * 0.33, by + bh * 0.38), (bx + bw * 0.08, by + bh * 0.36), color=ORANGE)
badge(2, bx + bw * 0.08, by + bh * 0.36, ORANGE)
leader((bx + bw * 0.18, by + bh * 0.76), (bx + bw * 0.06, by + bh * 0.62), color=BLUE)
badge(3, bx + bw * 0.06, by + bh * 0.62, BLUE)
leader((bx + bw * 0.63, by + bh * 0.20), (bx + bw * 0.85, by + bh * 0.08), color=BLUE)
badge(4, bx + bw * 0.85, by + bh * 0.08, BLUE)

notes1 = [
    (ORANGE, "① 甲板中央内凹载货区：货物放在车上"),
    (ORANGE, "② 方形相机头 + 下挂细长两指爪"),
    (BLUE, "③ 大直径深花纹宽胎四轮、宽低底盘"),
    (BLUE, "④ 粗壮圆筒关节两段臂"),
]
for k, (col, txt) in enumerate(notes1):
    yy = 930 + k * 56
    d.rounded_rectangle((82, yy, 768, yy + 44), radius=8, fill=SOFT_BLUE if col == BLUE else SOFT_ORANGE)
    d.text((98, yy + 9), txt, font=font(18, True if col == ORANGE else False), fill=INK)

# ---------------- 栏 2：用户截图 + 近景 + 问题标注 ----------------
paste_fit(SHOT, (850, 295, 1550, 700))
# 问题徽标覆盖在截图对应位置
badge(1, 1010, 430, RED)
badge(2, 1010, 520, RED)
badge(3, 1390, 430, RED)
d.text((860, 712), "实拍近景（展开高位）：", font=font(19, True), fill=RED)
paste_fit(CLOSEUP, (850, 745, 1550, 1040), bg="#FFFFFF")

issues = [
    (RED, "① 货悬空 1840 mm 挂在臂端，车上没有货位"),
    (RED, "② 长指 255 mm 比箱底还低 60 mm，等轴测只见近侧一根"),
    (RED, "③ 货箱紧贴相机头，视觉上像“粘”在头上"),
]
for k, (col, txt) in enumerate(issues):
    yy = 1054 + k * 44
    d.rounded_rectangle((850, yy, 1550, yy + 38), radius=8, fill=SOFT_RED)
    d.text((862, yy + 7), txt, font=font(17, True if k == 0 else False), fill=INK)

# ---------------- 栏 3：改装方案示意（侧视 + 爪部正视） ----------------
d.text((1632, 292), "A) 载货姿态侧视示意（臂收拢待命、双爪张开）", font=font(21, True), fill=BLUE)
d.text((1632, 322), "方案示意 · 非 SolidWorks 实拍", font=font(15), fill=MUTED)

# 侧视坐标映射（非等比，仅示意）
SX = 0.50
SY = 0.22
OX, OY = 1975.0, 810.0


def Qs(x, y):
    return (OX + x * SX, OY - y * SY)


# 地面
d.line([(1640, OY), (2310, OY)], fill="#9AA8B8", width=2)
# 大轮（侧视两个）
for wx in (-350, 350):
    px, py = Qs(wx, 230)
    d.ellipse((px - 100, py - 50, px + 100, py + 50), fill="#141A20", outline=DARK, width=3)
    d.ellipse((px - 54, py - 27, px + 54, py + 27), fill="#8D99A6", outline=DARK, width=2)
    d.ellipse((px - 20, py - 10, px + 20, py + 10), fill=ORANGE)
# 底盘
x0, y0 = Qs(-520, 472)
x1, y1 = Qs(520, 170)
d.rounded_rectangle((x0, y0, x1, y1), radius=18, fill="#26313C", outline=DARK, width=3)
d.rectangle((Qs(-480, 472)[0], Qs(-480, 472)[1], Qs(480, 472)[0], Qs(480, 472)[1]),
            fill="#34414D", outline=DARK, width=2)
# 内凹货舱：底板 y=490，围边到 y=520；位于 x=160..420
d.rectangle((Qs(160, 490)[0], Qs(160, 490)[1], Qs(420, 472)[0], Qs(420, 472)[1]),
            fill="#1A222B", outline=ORANGE, width=2)
d.rectangle((Qs(148, 520)[0], Qs(148, 520)[1], Qs(160, 490)[0], Qs(160, 490)[1]), fill=ORANGE)
d.rectangle((Qs(420, 520)[0], Qs(420, 520)[1], Qs(432, 490)[0], Qs(432, 490)[1]), fill=ORANGE)
# 货物坐在货舱底板上：x=170..410, y=490..650（160 高）
d.rectangle((Qs(170, 650)[0], Qs(170, 650)[1], Qs(410, 490)[0], Qs(410, 490)[1]),
            fill=BROWN, outline="#6B4A30", width=2)
d.rectangle((Qs(280, 650)[0], Qs(280, 650)[1], Qs(300, 490)[0], Qs(300, 490)[1]), fill=TAPE)
# 前相机/LiDAR 移到车头两侧（侧视简化为前端小模块）
d.rounded_rectangle((Qs(455, 560)[0], Qs(455, 560)[1], Qs(505, 472)[0], Qs(505, 472)[1]),
                    radius=5, fill=DARK, outline="#9AA6B3", width=2)
d.ellipse((Qs(505, 530)[0] - 6, Qs(505, 530)[1] - 6, Qs(505, 530)[0] + 6, Qs(505, 530)[1] + 6),
          fill="#24527A", outline="#9AA6B3")
# 回转台后移：S=(-180, 650)
S2 = (-180.0, 650.0)
d.rectangle((Qs(-320, 530)[0], Qs(-320, 530)[1], Qs(-40, 472)[0], Qs(-40, 472)[1]),
            fill=DARK, outline=ORANGE, width=2)
d.rectangle((Qs(-245, 650)[0], Qs(-245, 650)[1], Qs(-115, 530)[0], Qs(-115, 530)[1]),
            fill="#2A3540", outline=DARK, width=2)
px, py = Qs(S2[0], S2[1])
d.ellipse((px - 20, py - 20, px + 20, py + 20), fill=ORANGE, outline=DARK, width=2)
# 收拢的两段臂（向后上方折起，远离货舱）
E2 = (-430.0, 1280.0)
W2 = (-240.0, 1680.0)
d.line([Qs(*S2), Qs(*E2)], fill="#202A34", width=34)
d.line([Qs(*E2), Qs(*W2)], fill="#202A34", width=28)
for pt in (S2, E2, W2):
    p = Qs(*pt)
    d.ellipse((p[0] - 16, p[1] - 16, p[0] + 16, p[1] + 16), fill=ORANGE_DARK if False else "#C45E12",
              outline=DARK, width=2)
# 腕部方形相机头（在腕轴下方，朝下）
wx, wy = Qs(W2[0], W2[1])
d.rounded_rectangle((wx - 34, wy + 12, wx + 34, wy + 75), radius=6, fill=DARK, outline="#4C5A67", width=2)
d.ellipse((wx + 12, wy + 34, wx + 26, wy + 48), fill="#24527A", outline="#9AA6B3")
# 张开的双爪（侧视可见两指前后错开，用两条细线表示）
d.line([(wx - 18, wy + 75), (wx - 18, wy + 145)], fill="#1A222B", width=7)
d.line([(wx + 18, wy + 75), (wx + 18, wy + 145)], fill="#1A222B", width=7)
leader((wx + 18, wy + 120), (wx + 58, wy + 130), color=GREEN)
d.text((wx + 64, wy + 122), "双爪张开·臂收拢", font=font(15, True), fill=GREEN)

leader(Qs(290, 490), (2080, 834), color=ORANGE)
d.text((1980, 840), "货物平放在货舱底板", font=font(15, True), fill=ORANGE)
leader(Qs(480, 520), (2240, 834), color=BLUE)
d.text((2165, 840), "前相机移到车头角", font=font(14), fill=BLUE)

# 爪部正视示意（Z–Y）
d.text((1632, 892), "B) 下挂两指爪正视示意（修正“单刀片”观感）", font=font(21, True), fill=BLUE)
d.text((1632, 922), "两指对称可见、内胶垫对准箱体下半部、指端仅略低于箱底", font=font(15), fill=MUTED)
cx0, cy0 = 1975.0, 935.0
# 方形相机头
d.rounded_rectangle((cx0 - 95, cy0, cx0 + 95, cy0 + 68), radius=8, fill=DARK, outline="#4C5A67", width=2)
for zz in (-48, 48):
    d.ellipse((cx0 + zz - 14, cy0 + 20, cx0 + zz + 14, cy0 + 48), fill="#24527A", outline="#9AA6B3", width=2)
d.ellipse((cx0 - 9, cy0 + 27, cx0 + 9, cy0 + 45), fill="#24527A", outline="#596774", width=2)
d.rectangle((cx0 - 78, cy0 + 2, cx0 + 78, cy0 + 10), fill=ORANGE)
# 过渡块 + 导轨
d.rectangle((cx0 - 34, cy0 + 68, cx0 + 34, cy0 + 85), fill="#2A3540", outline=DARK, width=2)
d.line([(cx0 - 170, cy0 + 85), (cx0 + 170, cy0 + 85)], fill="#9AA6B3", width=4)
# 两根对称细长指（张开位：内胶垫 z=±150）
for sgn in (-1, 1):
    x_in = cx0 + sgn * 150
    x_out = cx0 + sgn * 178
    xl, xr = sorted((x_in, x_out))
    d.polygon([(xl, cy0 + 84), (xr, cy0 + 84), (xr, cy0 + 195),
               (xr - 6 * sgn, cy0 + 235), (xl + 8 * sgn, cy0 + 235), (xl, cy0 + 195)],
              fill="#1A222B", outline=DARK, width=2)
    px0, px1 = sorted((cx0 + sgn * 144, cx0 + sgn * 150))
    d.rectangle((px0, cy0 + 108, px1, cy0 + 225), fill=ORANGE)
# 虚线货物轮廓（220 宽 × 125 示意高，底 y=cy0+220）
d.rectangle((cx0 - 110, cy0 + 95, cx0 + 110, cy0 + 220), outline=BROWN, width=3)
for xx in range(int(cx0 - 110), int(cx0 + 110), 18):
    d.line([(xx, cy0 + 220), (min(xx + 9, cx0 + 110), cy0 + 220)], fill=BROWN, width=2)
d.text((cx0 - 28, cy0 + 148), "箱体轮廓", font=font(15, True), fill=BROWN)
# 尺寸线
d.line([(cx0 - 150, cy0 + 255), (cx0 + 150, cy0 + 255)], fill=BLUE, width=2)
d.text((cx0 - 44, cy0 + 260), "张开 300 mm", font=font(15, True), fill=BLUE)
d.text((cx0 + 186, cy0 + 205), "指端仅低箱底约 15 mm", font=font(14), fill=MUTED)

# ---------------- 底部改动清单 ----------------
card((50, 1230, 2350, 1580))
d.text((82, 1254), "④ 改动清单（确认后再重建 A03-R2 三维模型）", font=font(30, True), fill=INK)
cols = [82, 320, 960, 1660, 2318]
hy = 1310
headers = ["改动项", "现 A03-R", "改装后 A03-R2 方案", "理由"]
d.rectangle((cols[0], hy, cols[-1], hy + 44), fill=SOFT_BLUE)
for i, h in enumerate(headers):
    d.text((cols[i] + 12, hy + 9), h, font=font(19, True), fill=BLUE)
for x in cols:
    d.line([(x, hy), (x, 1538)], fill=LINE, width=1)
d.line([(cols[0], hy), (cols[-1], hy)], fill=LINE, width=2)
d.line([(cols[0], hy + 44), (cols[-1], hy + 44)], fill=LINE, width=2)
for yy in (hy + 44 + 46, hy + 44 + 92, hy + 44 + 138, 1538):
    d.line([(cols[0], yy), (cols[-1], yy)], fill=LINE, width=1 if yy != 1538 else 2)

rows = [
    ["货物位置", "悬挂在臂端，箱底 1840 mm", "平放在甲板内凹货舱底板上", "贴合蓝图；载货行驶重心低，不悬空举货"],
    ["甲板货舱", "无；回转台与前相机占满甲板", "前中部新增 260×220 mm 内凹货舱+橙色围边；回转台后移、前相机/LiDAR 移到车头两侧", "给货物明确落位，传感器不干涉货舱"],
    ["下挂两指爪", "255 mm 长指、指端低于箱底 60 mm；等轴测只见近侧一根", "缩短到约 185 mm、指端仅略低于箱底；双指对称可见，内胶垫对准箱体下半部", "消除“单刀片”观感，夹持位置合理"],
    ["载货姿态", "臂展开到 2250 mm 高位举货", "臂收拢待命、双爪张开，货物稳坐货舱", "符合你选的载货行驶姿态；抓取/放置另出示意"],
]
for r, row in enumerate(rows):
    ry = hy + 44 + r * 46
    for i, cell in enumerate(row):
        d.text((cols[i] + 12, ry + 11), cell,
               font=font(17, i == 0), fill=(ORANGE if i == 0 else INK))

d.text((82, 1548),
       "边界：本图为改装方案对比与示意，不是已完成的 SolidWorks 实体或 Motion 报告；蓝图模糊尺寸未作为工程尺寸。",
       font=font(17), fill=MUTED)

im.save(OUT, "PNG")
print("saved:", OUT, im.size)
