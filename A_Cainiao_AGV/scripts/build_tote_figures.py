# -*- coding: utf-8 -*-
"""成员A｜AGV-A04-L Rev.2 方案图（不依赖SolidWorks预览，可离线复现）。

生成：
  A04L_overview.png            结构/参数总览
  A04L_tolerance_envelope.png nominal / 后溜80 / 前冲80 的对接裁决图
  A04L_motion_sequence.png      14 s 顺序时序与层位表

这些是二维方案图，不是CAD总装截图，也不能用于替代结构/碰撞求解。
"""
from __future__ import annotations

import json
import math
from pathlib import Path

from PIL import Image, ImageDraw

import build_report_figures as f
import a04_layer_design as d

OUT = d_out = Path(__file__).resolve().parents[1] / "outputs" / "solidworks_tote_v2"
PREV = OUT / "previews"
LANE = "#EEF1F5"; INK = "#111A23"; MUTED = "#5D6C7D"; BLUE = "#155E9E"; ORANGE = "#F27A1A"
GREEN = "#0FA77A"; RED = "#B43E33"; SILVER = "#B7C4D2"; BLUE_D = "#153C76"; WHITE = "#FFFFFF"
PURPLE = "#7A4DB8"


def T(dr, xy, s, size=20, bold=False, fill=INK):
    dr.text(xy, s, font=f.font(size, bold), fill=fill)


def wrap_lines(dr, text, size, max_width, bold=False):
    font = f.font(size, bold)
    lines, cur = [], ""
    for ch in text:
        trial = cur + ch
        if dr.textlength(trial, font=font) > max_width and cur:
            lines.append(cur)
            cur = ch
        else:
            cur = trial
    if cur:
        lines.append(cur)
    return lines


def arrow(dr, p0, p1, fill=INK, width=3, head=12):
    dr.line((p0, p1), fill=fill, width=width)
    ang = math.atan2(p1[1] - p0[1], p1[0] - p0[0])
    for side in (-0.45, 0.45):
        dr.line((p1, (p1[0] - head * math.cos(ang + side), p1[1] - head * math.sin(ang + side))),
                fill=fill, width=width)


def dashed_line(dr, p0, p1, fill=MUTED, width=2, dash=12, gap=8):
    """Simple dashed line for axis/reference marks."""
    x0, y0 = p0; x1, y1 = p1
    length = math.hypot(x1 - x0, y1 - y0)
    if length <= 0:
        return
    ux, uy = (x1 - x0) / length, (y1 - y0) / length
    pos = 0.0
    while pos < length:
        end = min(length, pos + dash)
        dr.line((x0 + ux * pos, y0 + uy * pos, x0 + ux * end, y0 + uy * end), fill=fill, width=width)
        pos += dash + gap


def hdim(dr, x0, x1, y, label, fill=MUTED, up=True):
    arrow(dr, (x0, y), (x1, y), fill, 2, 9)
    arrow(dr, (x1, y), (x0, y), fill, 2, 9)
    T(dr, ((x0 + x1) / 2 - len(label) * 6, y - 28 if up else y + 8), label, 16, False, fill)


def sheet_header(dr, kicker, title, subtitle):
    dr.rectangle((0, 0, 2400, 170), fill="#0D2742")
    dr.rectangle((0, 164, 2400, 170), fill=ORANGE)
    T(dr, (70, 26), kicker, 20, True, "#64CEFF")
    T(dr, (70, 62), title, 44, True, "#F2F8FF")
    T(dr, (72, 124), subtitle, 20, False, "#B8CBDE")


def floor_side(dr, xmap, ymap, floor_px, world_x0, world_x1, y_px):
    dr.line((xmap(world_x0), floor_px, xmap(world_x1), floor_px), fill="#98A6B5", width=4)


def overview():
    W, H = 2400, 1372
    im = Image.new("RGBA", (W, H), LANE); dr = ImageDraw.Draw(im)
    sheet_header(dr, "A 组｜结构与机构｜2026-12-31｜Rev.2",
                 "AGV-A04-L 高料箱分层存取车方案",
                 "两级伸缩货叉 + 解耦料箱 + 六层贯通槽货架；±80 mm 停靠偏差双端校核")
    f.rounded_card(im, (55, 205, 1450, 1190), radius=26)
    f.rounded_card(im, (1485, 205, 2345, 1190), radius=26, fill="#0F2A44")
    dr = ImageDraw.Draw(im)
    T(dr, (90, 222), "侧视几何（按参数比例，落箱后已让位 / 空叉未收回）", 26, True, BLUE)
    # ---- 统一比例尺：X、Y 同比例（mm -> px），不再是拉伸示意 ----
    S = 0.385
    pm = lambda x: 112 + S * (x + 440)
    hm = lambda y: 1120 - S * y

    def rect(x0, y0, x1, y1, **kw):
        dr.rectangle((pm(x0), hm(y1), pm(x1), hm(y0)), **kw)

    def rrect(x0, y0, x1, y1, r=6, **kw):
        dr.rounded_rectangle((pm(x0), hm(y1), pm(x1), hm(y0)), radius=r, **kw)

    # 地面
    dr.line((pm(-430), hm(0), pm(1070), hm(0)), fill="#A9B5C3", width=3)
    # 货架（仓库固定设施）：立柱在层板两端外侧，层板 500..1000（深 500）
    for xx in (485, 1000):
        rect(xx, 0, xx + 15, 2000, fill="#7C8B9C")
    for layer, h in zip(d.LAYER_NAMES, d.LAYER_HEIGHTS_MM):
        rect(500, h - 20, 1000, h, fill="#C6D0DC", outline="#73879A")
        T(dr, (pm(1016), hm(h) - 13), "%s %d" % (layer, h), 14, True, MUTED)
    T(dr, (pm(520), 300), "仓库货架（固定）", 15, True, MUTED)
    # 车体：轮（轴距 370）、底盘 640×418、门架立柱（高 2136）与顶梁
    for wx in (-190, 180):
        cx, cy, rr = pm(wx), hm(61), S * 61
        dr.ellipse((cx - rr, cy - rr, cx + rr, cy + rr), fill="#11161B", outline=SILVER, width=3)
        dr.ellipse((cx - 4, cy - 4, cx + 4, cy + 4), fill="#3168B8")
    rrect(-320, 115, 320, 260, r=10, fill="#1E4F9C", outline=BLUE_D, width=3)
    rect(-200, 245, -100, 2136, fill=SILVER, outline="#647586")
    rrect(-245, 2090, -65, 2136, r=5, fill="#1E4F9C", outline=BLUE_D)
    T(dr, (150, 268), "车体·门架", 11, True, MUTED)
    # 地面下视相机（固定车头）：支架从车体前上沿伸出，托住相机
    rect(300, 260, 325, 330, fill="#8C9AAA", outline="#5B6B7C")
    rect(325, 300, 352, 334, fill="#222C36", outline=ORANGE)
    # 升降托台：落箱后已让位 lift=H-504=396 → 顶面 462+396=858；
    # 叉齿顶 886、叉唇顶 898（低于 L3 板顶 900 2 mm），料箱留在层板 900 上
    lift_low = d.clear_lift_mm(900.0)
    deck = d.CARRIAGE_DECK_TOP_Y_MM + lift_low          # 858
    tine_top = d.TOTE_BOTTOM_INITIAL_Y_MM + lift_low    # 886
    tine_bot = tine_top - d.TINE_HEIGHT_MM              # 874
    lip_top = d.FORK_LIP_Y_MAX_MM + lift_low            # 898
    rrect(-150, deck - 70, 300, deck, r=6, fill="#2D67B2", outline=BLUE_D)
    # 两级伸缩货叉（Fork_X=670=390+280）：一级梁自托台伸出，叉齿 360..890 在槽内，叉唇 878..890
    rect(150, deck + 2, 390, deck + 12, fill="#9EADBE", outline="#647586")
    rect(360, tine_bot, 890, tine_top, fill="#B7C4D2", outline="#647586")
    rect(878, tine_top, 890, lip_top, fill="#9EADBE", outline="#647586")
    rrect(360, tine_bot - 10, 390, tine_top + 12, r=3, fill="#647586")
    # 载货相机（随叉，紫色）与层口相机（随托台，绿色）；都不同于车头固定下视相机。
    rect(381, tine_top + 12, 396, tine_top + 35, fill="#647586")
    rect(390, tine_top + 35, 407, tine_top + 60, fill=PURPLE, outline="#3F2A66")
    rect(207, deck, 213, deck + 21, fill="#647586")
    dr.ellipse((pm(210) - 4, hm(deck + 24) - 4, pm(210) + 4, hm(deck + 24) + 4), fill=GREEN)
    # 层口码牌（L3，x=480 贴层板前缘）
    rect(472, 875, 488, 925, fill="#F2C58A", outline=ORANGE)
    # 解耦料箱（落箱后：底 900 在 L3 层板上，x=602..878）+ 内部包裹
    rrect(602, 900, 878, 1110, r=8, fill="#2D67B2", outline=BLUE_D, width=3)
    rect(620, 930, 860, 1080, fill="#B7865D")
    # 主图左侧 Y 向虚线标尺：0 / 900 / 1800 / 2136 mm
    ruler_x = 100
    dashed_line(dr, (ruler_x, hm(0)), (ruler_x, hm(2136)), MUTED, 2, 12, 8)
    for level in (0, 900, 1800, 2136):
        yy = hm(level)
        dr.line((ruler_x - 8, yy, ruler_x + 8, yy), fill=MUTED, width=2)
        T(dr, (60, yy - 9), str(level), 13, True, MUTED)
    arrow(dr, (pm(500), 1138), (pm(1000), 1138), BLUE, 2, 8)
    arrow(dr, (pm(1000), 1138), (pm(500), 1138), BLUE, 2, 8)
    T(dr, (pm(500), 1145), "层板深 500（贯通槽 500）", 14, True, BLUE)
    T(dr, (112, 1128), "车体 640×418（含后侧Accent与车头相机）", 12, False, MUTED)
    T(dr, (112, 1148), "总外廓 672×418 mm（R=2）", 12, True, MUTED)
    # 部件引线（主图只放短标签，直接标在部件旁）
    T(dr, (250, 846), "升降托台", 14, True, BLUE)
    arrow(dr, (292, 842), (pm(60), hm(802) + 2), BLUE, 2, 7)
    T(dr, (286, 726), "两级伸缩货叉", 14, True, MUTED)
    arrow(dr, (384, 748), (pm(360) - 2, hm(893)), "#647586", 2, 7)
    T(dr, (pm(618), 720), "料箱", 13, True, WHITE)
    T(dr, (pm(608), 738), "276(X)×210(Y)", 10, False, "#E3EDF7")
    T(dr, (pm(608), 752), "宽184(Z)", 10, False, "#E3EDF7")
    # 主视图载货相机引线标签（紫色实心块，区别于车头下视相机）
    dr.rounded_rectangle((250, 600, 458, 648), radius=7, fill="#FFFFFF", outline=PURPLE, width=2)
    T(dr, (262, 608), "载货相机（随二级叉）", 11, True, PURPLE)
    T(dr, (262, 626), "随叉平移，全伸 x=407", 10, False, PURPLE)
    arrow(dr, (370, 648), (433, 752), PURPLE, 2, 5)
    # 层口相机：朝前看层口码，不是下视；侧视圆点为 z=-147 外挂
    T(dr, (252, 744), "层口相机（朝前，非下视，随托台）", 11, True, GREEN)
    T(dr, (252, 760), "z=-147外挂；距叉齿46、料箱48，不干涉", 9, False, MUTED)
    arrow(dr, (246, 780), (357, 780), GREEN, 2, 5)
    T(dr, (262, 986), "下视相机（固定车头）", 11, True, ORANGE)
    arrow(dr, (396, 993), (417, 998), ORANGE, 2, 5)

    # ---- 右上：L3 对接区放大（同一几何，等比放大）----
    S2 = 0.98
    qx = lambda x: 742 + S2 * (x - 350)
    qy = lambda y: 320 + S2 * (1150 - y)

    def qrect(x0, y0, x1, y1, **kw):
        dr.rectangle((qx(x0), qy(y1), qx(x1), qy(y0)), **kw)

    def qrrect(x0, y0, x1, y1, r=6, **kw):
        dr.rounded_rectangle((qx(x0), qy(y1), qx(x1), qy(y0)), radius=r, **kw)

    T(dr, (742, 232), "L3 对接区放大（落箱后已让位：料箱底=层板顶 900，叉唇顶 898）", 18, True, BLUE)
    # 立柱与 L3 层板
    qrect(485, 800, 500, 1180, fill="#7C8B9C")
    qrect(1000, 800, 1015, 1180, fill="#7C8B9C")
    qrect(500, 880, 1000, 900, fill="#C6D0DC", outline="#73879A")
    T(dr, (qx(1000) - 36, qy(900) - 18), "L3", 13, True, MUTED)
    # 一级梁从 x=330 画到 390；叉齿（在贯通槽内）与横梁
    qrect(330, deck + 2, 390, deck + 12, fill="#9EADBE", outline="#647586")
    qrect(360, tine_bot, 890, tine_top, fill="#B7C4D2", outline="#647586")
    qrect(878, tine_top, 890, lip_top, fill="#9EADBE", outline="#647586")
    qrrect(360, tine_bot - 10, 390, tine_top + 12, r=3, fill="#647586")
    # 落箱前高度 920 虚线（δ=20）
    for xd in range(602, 878, 16):
        dr.line((qx(xd), qy(920), qx(min(878, xd + 8)), qy(920)), fill=RED, width=2)
    # 载货相机（随叉，支架在横梁顶）、层口码牌
    qrect(381, tine_top + 12, 396, tine_top + 35, fill="#647586")
    qrect(390, tine_top + 35, 407, tine_top + 60, fill=PURPLE, outline="#3F2A66")
    qrect(472, 875, 488, 925, fill="#F2C58A", outline=ORANGE)
    # 解耦料箱与包裹
    qrrect(602, 900, 878, 1110, r=10, fill="#2D67B2", outline=BLUE_D, width=3)
    qrect(620, 930, 860, 1080, fill="#B7865D")
    T(dr, (qx(630), qy(1070)), "解耦料箱 276(X)×210(Y)", 15, True, WHITE)
    T(dr, (qx(630), qy(1042)), "宽184(Z)（内为包裹）", 13, False, "#E3EDF7")

    def qdim(x0, x1, py, label, fill=INK, size=14):
        arrow(dr, (qx(x0), py), (qx(x1), py), fill, 2, 7)
        arrow(dr, (qx(x1), py), (qx(x0), py), fill, 2, 7)
        w = dr.textlength(label, font=f.font(size, False))
        T(dr, ((qx(x0) + qx(x1)) / 2 - w / 2, py - size - 6), label, size, False, fill)

    qdim(500, 602, qy(1145), "入层 102", INK)
    qdim(602, 878, qy(1165), "料箱 276", INK)
    qdim(890, 1000, qy(1145), "叉尖余 110", RED)
    qdim(500, 1000, qy(820) + 30, "层板深 500 / 贯通槽 500", BLUE)
    # 引线标注（直接标在图上）
    T(dr, (742, 470), "载货相机（随二级叉，随叉平移）", 13, True, PURPLE)
    arrow(dr, (800, 486), (qx(395) - 1, qy(952)), ORANGE, 2, 5)
    # 镜头→箱后壁 195 mm
    arrow(dr, (qx(407), 455), (qx(602), 455), MUTED, 2, 6)
    arrow(dr, (qx(602), 455), (qx(407), 455), MUTED, 2, 6)
    T(dr, (840, 433), "195", 12, True, MUTED)
    T(dr, (894, 433), "镜头→箱后壁", 11, False, MUTED)
    T(dr, (742, 600), "横梁 x=390（层前）", 13, True, MUTED)
    arrow(dr, (788, 598), (qx(375), qy(912) + 2), "#647586", 2, 5)
    T(dr, (898, 548), "层口码牌 x=480", 11, True, ORANGE)
    arrow(dr, (898, 556), (qx(488) + 1, qy(905)), ORANGE, 2, 5)
    T(dr, (1000, 584), "叉齿（厚 12，槽内）→ 叉尖 890", 13, True, MUTED)
    arrow(dr, (1050, 582), (qx(860), qy(900) + 2), "#647586", 2, 5)
    T(dr, (990, 612), "红虚线 = 落箱前料箱底 920（δ=20）", 12, True, RED)
    T(dr, (990, 636), "叉唇顶 898 = 层板顶下 2 mm（让位位 396）", 12, True, "#647586")
    arrow(dr, (985, 646), (qx(886), qy(892)), "#647586", 2, 5)

    # ---- 右下：车头下视相机工作示意（等比，镜头朝下读地面 LMK-*）----
    S3 = 1.15
    xi = lambda x: 758 + S3 * (x - 150)
    yi = lambda y: 1130 - S3 * y
    T(dr, (742, 686), "车头下视相机（固定安装，镜头朝下）", 17, True, BLUE)
    # 车体前段、支架、相机
    dr.rounded_rectangle((xi(150), yi(260), xi(318), yi(125)), radius=10, fill="#1E4F9C", outline=BLUE_D, width=2)
    T(dr, (xi(170), yi(175)), "车体（前段）", 13, True, WHITE)
    dr.rectangle((xi(300), yi(330), xi(325), yi(260)), fill="#8C9AAA", outline="#5B6B7C")
    dr.rectangle((xi(325), yi(334), xi(352), yi(300)), fill="#222C36", outline=ORANGE, width=2)
    dr.ellipse((xi(338) - 3, yi(300) - 3, xi(338) + 3, yi(300) + 3), fill=ORANGE)
    # 视场锥线与地面覆盖：全视场 x 180.5..495.5；车体挡住 x<304（灰），有效可见 x 304..495.5（橙）
    dr.line((xi(338), yi(300), xi(180.5), yi(0)), fill="#B9C4CF", width=2)
    dr.line((xi(338), yi(300), xi(304), yi(0)), fill=ORANGE, width=2)
    dr.line((xi(338), yi(300), xi(495.5), yi(0)), fill=ORANGE, width=2)
    # 被车体遮挡的地面段（灰底+斜线）；遮挡边界 x=304 为视线过前保险杠下沿 y=125 的极限
    dr.rectangle((xi(180.5), yi(0) - 6, xi(304), yi(0) + 6), fill="#D9E0E8")
    for _sx in range(int(xi(180.5)) + 4, int(xi(304)) - 3, 9):
        dr.line((_sx, yi(0) + 6, _sx + 6, yi(0) - 6), fill="#8C9AAA", width=1)
    dr.line((xi(304), yi(0) + 12, xi(304), yi(0) - 20), fill="#8C9AAA", width=2)
    T(dr, (xi(304) - 24, yi(0) - 40), "304", 9, True, "#8C9AAA")
    dr.line((xi(304), yi(0), xi(495.5), yi(0)), fill="#E58B2A", width=5)
    # 地面地标码：必须落在有效可见区 x 304..495.5，码心建议 x≈407（138 码全在可见区）
    cx0, cy0 = (xi(407), yi(0))
    dr.rectangle((cx0 - 13, cy0 - 26, cx0 + 13, cy0), fill="#11161B", outline=ORANGE, width=2)
    T(dr, (cx0 - 9, cy0 - 22), "LMK", 8, True, WHITE)
    T(dr, (cx0 - 16, cy0 - 40), "x≈407", 9, True, ORANGE)
    # 引线标注
    T(dr, (1002, 718), "相机中心 (338,317)  镜头 (338,300)", 12, True, ORANGE)
    arrow(dr, (1010, 736), (xi(352) - 2, yi(322)), ORANGE, 2, 5)
    T(dr, (760, 792), "支架固定车体前上沿", 12, True, MUTED)
    arrow(dr, (890, 798), (xi(306), yi(305)), "#647586", 2, 5)
    # 工作距离 0.30 m
    arrow(dr, (1200, yi(300) + 6), (1200, yi(0) - 4), ORANGE, 2, 7)
    arrow(dr, (1200, yi(0) - 4), (1200, yi(300) + 6), ORANGE, 2, 7)
    T(dr, (1208, 942), "h=0.30 m", 13, True, ORANGE)
    T(dr, (1205, 986), "读地面地标码 LMK-*", 12, False, INK)
    T(dr, (1205, 1012), "覆盖 0.420×0.315 m（Z×X）", 12, False, MUTED)
    T(dr, (1205, 1038), "车体挡 x<304（灰）", 12, False, "#8C9AAA")
    T(dr, (1205, 1064), "可用 x>304（橙），≈190×420", 12, True, "#C05A00")
    T(dr, (1205, 1090), "LMK 码 138 放可见区，码心 x≈407", 12, False, INK)
    T(dr, (1205, 1116), "固定，不随托台/叉动", 12, False, INK)
    T(dr, (760, 1126), "地面 y=0｜全视场 x 180.5…495.5；被车体挡 x 180.5…304，有效可见 x 304…495.5；LMK 码须放有效区", 12, False, MUTED)
    T(dr, (760, 1152), "遮挡边界 x≈304：按前保险杠下沿 (318,125) 的视线极限；地面覆盖 0.420(Z)×0.315(X) m，h=0.30 m。", 12, True, "#C05A00")

    # right key cards
    items = [
        ("672×418 mm", "含车头相机；R=2（0.40 m）", "底盘640×418；半对角线395.70 mm <400"),
        ("-210…+1340 mm", "Lift_Y双向；L1落箱-190/让位-204", "让位位=落箱位再降14；下限-210留6 mm"),
        ("670 mm = 390+280", "两级伸缩 Fork_X", "料箱 x=602..878；叉尖 x=890；横梁/相机随叉留在层前"),
        ("H=300…1800 mm", "六层；落箱δ=20 + 让位14", "raise=H+20-490；release=H-490；clear=H-504"),
        ("层板 500 mm", "槽中心 z=±80；槽宽34；贯通", "叉齿28 mm，两侧各3 mm；中间实体条126 mm"),
        ("±80 mm", "后溜后壁仍进22；前冲叉尖余30", "前冲时横梁余30、载货相机余13；横梁不再随料箱撞前缘"),
        ("0–14 s / 141帧", "升→保持→伸→降→退→复位", "两级同时伸出/收回各3.0 s；总峰值335 mm/s"),
    ]
    yy = 235
    for i, (big, mid, small) in enumerate(items):
        T(dr, (1515, yy), big, 29, True, "#F2F8FF")
        T(dr, (1515, yy + 40), mid, 17, True, "#64CEFF")
        T(dr, (1515, yy + 65), small, 14, False, "#B6C8DA")
        yy += 128
    # bottom：只列本方案采用的机构结构参数
    f.rounded_card(im, (55, 1220, 2345, 1332), radius=22, fill="#E1EAF5", outline="#CFDCEC")
    dr = ImageDraw.Draw(im)
    T(dr, (88, 1236), "采用参数", 25, True, BLUE)
    T(dr, (250, 1236), "Fork_X=670（两级 390+280）、层板深 500、贯通槽 500（槽中心 ±80、槽宽 34）、料箱 276(X)×210(Y)，宽184(Z)、落箱 δ=20、叉唇让位 14。", 20, True, INK)
    T(dr, (88, 1284), "本图按 a04_layer_design.py（Rev.2）参数等比例绘制，不是 CAD 截图；质量/质心、叉挠度、门架屈曲仅预算级初算，FEA/样机试验未完成。", 16, False, MUTED)
    T(dr, (88, 1308), "相机图例：绿点=层口相机（朝前/非下视/随托台）；紫块=载货相机（随二级叉/随叉平移，全伸x=407）；橙框=车头下视相机（固定）。", 13, True, MUTED)
    out = OUT / "A04L_overview.png"; OUT.mkdir(parents=True, exist_ok=True); im.convert("RGB").save(out, optimize=True); return out


def tolerance_figure():
    W, H = 2400, 1460
    im = Image.new("RGBA", (W, H), LANE); dr = ImageDraw.Draw(im)
    sheet_header(dr, "A 组｜±80 mm 停靠误差裁决",
                 "为什么不能按 Fork_X=600 / 层板深400 建",
                 "旧 Fork_X=600 / 层板400 方案（已否决）对照；车体系坐标：货架前缘随停靠误差平移，料箱前移至叉唇后保持双端完整承托")
    T(dr, (1660, 128), "红线=叉尖890　蓝线=横梁前390　橙线=载货相机407", 17, True, "#DDEBFA")
    rows = [
        ("名义停靠", 0, "层板前500 / 后1000", "料箱后壁进层 102；叉尖距后板 110", "#155E9E"),
        ("后溜 80 mm", +80, "层板前580 / 后1080", "料箱后壁仍进层 22；料箱前端距后板 202", "#B06A00"),
        ("前冲 80 mm", -80, "层板前420 / 后920", "叉尖距后板30；横梁余30；相机余13；料箱前端余42", "#B43E33"),
    ]
    xleft, xscale = 160, 2.62
    xmap = lambda x: xleft + (x - 350) * xscale
    for i, (name, err, shelf_label, verdict, col) in enumerate(rows):
        top = 215 + i * 305
        f.rounded_card(im, (55, top, 2345, top + 270), radius=22, fill=WHITE, outline="#D8E0EA")
        dr = ImageDraw.Draw(im)
        T(dr, (82, top + 18), name, 30, True, col)
        T(dr, (82, top + 60), shelf_label, 18, True, MUTED)
        T(dr, (82, top + 90), "e = %+d mm" % err, 16, False, MUTED)
        T(dr, (82, top + 208), verdict, 18, True, col)
        y = top + 135
        front, back = 500 + err, 500 + err + 500
        # shelf span
        dr.rounded_rectangle((xmap(front), y, xmap(back), y + 46), radius=8, fill="#D5E3F3", outline=BLUE, width=3)
        # slots narrative stripes
        for frac in (0.2, 0.4, 0.6):
            pass
        T(dr, (xmap(front) + 14, y + 10), "层板 / 贯通叉槽", 16, True, "#315A83")
        # tote
        dr.rounded_rectangle((xmap(602), y - 80, xmap(878), y - 10), radius=8, fill="#2D67B2", outline=BLUE_D, width=3)
        T(dr, (xmap(620), y - 62), "Tote 602..878", 18, True, WHITE)
        # fork tip & crossbar/camera markers
        dr.line((xmap(890), y - 90, xmap(890), y + 58), fill=RED, width=4)
        T(dr, (xmap(890) - 38, y + 62), "叉尖890", 15, True, RED)
        dr.line((xmap(390), y - 20, xmap(390), y + 58), fill=BLUE, width=3)
        dr.line((xmap(407), y - 5, xmap(407), y + 44), fill=ORANGE, width=2)
        # edge labels
        T(dr, (xmap(front) - 20, y - 34), "前 %d" % front, 15, True, col)
        T(dr, (xmap(back) - 40, y - 34), "后 %d" % back, 15, True, col)
        # arrows margins
        if err >= 0:
            hdim(dr, xmap(front), xmap(602), y - 112, "后壁进层 %d" % (602 - front), col)
        else:
            hdim(dr, xmap(front), xmap(602), y - 112, "前侧余量 %d" % (602 - front), col)
            hdim(dr, xmap(878), xmap(back), y - 112, "前端余 %d" % (back - 878), col)
            hdim(dr, xmap(890), xmap(back), y + 98, "叉尖余 %d" % (back - 890), col, up=False)
    # bottom notes
    f.rounded_card(im, (55, 1138, 2345, 1442), radius=22, fill="#E1EAF5", outline="#CFDCEC")
    dr = ImageDraw.Draw(im)
    T(dr, (88, 1154), "裁决口径", 25, True, BLUE)
    notes = [
        "1) Fork_X=600 / 层板400：后溜80时料箱后壁有80 mm在层外；若把料箱前移补足，前冲时叉尖/横梁会撞后板或层板前缘，因此必须同时改行程与层板深度。",
        "2) 本方案 Fork_X=670、层板深500、贯通槽500；按±80最终校核：后溜后壁进22、前冲叉尖余30、横梁余30、载货相机余13。几何硬极限后溜102、前冲110（−102/+110）。料箱全伸x=602..878，叉尖x=890。",
        "3) 槽中心z=±80、槽宽34、贯通500；叉齿z=±66..94（宽28，侧隙3）。料箱底实际由中条z=-63..+63支承126 mm；清单中116 mm是误把两槽全宽都从184中减去，不能据此低估支承。",
        "4) 竖向另有叉唇让位14 mm：落箱后再降到 H−504（L1/L2/L3= −204/+96/+396 mm），本图仅校核水平±80结论，不受竖向让位影响。",
    ]
    yy = 1200
    for j, s in enumerate(notes):
        for line in wrap_lines(dr, s, 16, 2200, j == 1):
            T(dr, (95, yy), line, 16, j == 1, INK if j != 1 else RED)
            yy += 28
        yy += 4
    out = OUT / "A04L_tolerance_envelope.png"; im.convert("RGB").save(out, optimize=True); return out


def line_chart(dr, box, xs, ys, title, ymin, ymax, color, phase_bounds, yticks):
    x0, y0, x1, y1 = box
    dr.rounded_rectangle((x0, y0, x1, y1), radius=16, fill="#FFFFFF", outline="#D8E0EA")
    T(dr, (x0 + 22, y0 + 14), title, 20, True, INK)
    gx0, gtop, gx1, gbottom = x0 + 65, y0 + 58, x1 - 24, y1 - 48
    for val in yticks:
        yy = gbottom - (val - ymin) / (ymax - ymin) * (gbottom - gtop)
        dr.line((gx0, yy, gx1, yy), fill="#E1E8F0", width=1)
        T(dr, (gx0 - 52, yy - 11), "%d" % round(val), 13, False, MUTED)
    tmax = max(xs)
    def px(t): return gx0 + t / tmax * (gx1 - gx0)
    def py(v): return gbottom - (v - ymin) / (ymax - ymin) * (gbottom - gtop)
    for a, b, label in phase_bounds:
        for tv in (a, b):
            dr.line((px(tv), gtop, px(tv), gbottom), fill="#DCE5EF", width=1)
    pts = [(px(x), py(y)) for x, y in zip(xs, ys)]
    dr.line(pts, fill=color, width=5)
    for tv, label in ((0, "0"), (14, "14 s")):
        T(dr, (px(tv) - 10, gbottom + 8), label, 13, False, MUTED)
    return


def motion_sequence():
    W, H = 2400, 1510
    im = Image.new("RGBA", (W, H), LANE); dr = ImageDraw.Draw(im)
    sheet_header(dr, "A 组｜顺序运动学时间轴（默认 L3 示意）",
                 "升 → 校验窗口 → 两级伸叉 → 降20落箱 + 降14让位 → 空叉退 → 托台复位",
                 "两级叉同时伸出/收回各3.0 s（非串行）；总峰值335 mm/s；14.0 s / 141帧 / 5马达。QR识别不在A Motion内；C/D运行态在IDENTIFY后另有ALIGN横移精对准（≤±3 mm）。")
    # timeline
    f.rounded_card(im, (55, 200, 2345, 373), radius=22)
    dr = ImageDraw.Draw(im)
    x0, x1 = 90, 2300
    colors = {"RAISE": "#2D67B2", "IDENTIFY": "#0FA77A", "FORK": "#F27A1A",
              "LOWER": "#7A4DB8", "RETRACT": "#C04A3A", "RESET": "#4D7C8A"}
    for name, a, b, _ in d.PHASES:
        pa = x0 + a / d.DURATION_S * (x1 - x0); pb = x0 + b / d.DURATION_S * (x1 - x0)
        dr.rounded_rectangle((pa + 2, 226, pb - 2, 300), radius=10, fill=colors[name])
        T(dr, (pa + 10, 241), name, 19, True, WHITE)
        T(dr, (pa + 10, 270), "%.1f–%.1f s" % (a, b), 14, False, WHITE)
        if name == "LOWER":
            T(dr, (pa + 10, 286), "降34(20+14)", 11, False, WHITE)
    for tv in range(15):
        px = x0 + tv / 14 * (x1 - x0)
        T(dr, (px - 8, 326), "%d" % tv, 14, False, MUTED)
    T(dr, (90, 342), "7.0–7.6 s托台降34 mm：先20 mm落箱（Tote底到层板、Tote_Y=410），再14 mm到让位位396；空叉收回/托台复位时Tote x/y保持不动。", 15, True, MUTED)
    # charts
    rows = d.sample_schedule("L3", 0.05)
    ts = [r["t_s"] for r in rows]
    pb = [(a, b, n) for n, a, b, _ in d.PHASES]
    line_chart(dr, (55, 400, 1130, 790), ts, [r["lift_y"] for r in rows],
               "Lift_Y / mm（L3：0→430→396→0）", 0, 500, "#2D67B2", pb,
               [0, 200, 400, 500])
    line_chart(dr, (1165, 400, 2345, 790), ts, [r["fork_total_mm"] for r in rows],
               "Fork_X 两级合计 / mm（0→670→0）", 0, 720, "#F27A1A", pb,
               [0, 200, 400, 600])
    line_chart(dr, (55, 820, 1130, 1210), ts, [r["tote_x"] for r in rows],
               "Tote_X / mm（0→670，空叉收回时不动）", 0, 720, "#0FA77A", pb,
               [0, 200, 400, 600])
    line_chart(dr, (1165, 820, 2345, 1210), ts, [r["tote_y"] for r in rows],
               "Tote_Y / mm（随升/降到层位后保持）", 0, 500, "#7A4DB8", pb,
               [0, 200, 400, 500])
    # layer table
    f.rounded_card(im, (55, 1243, 2345, 1470), radius=20, fill="#E1EAF5", outline="#CFDCEC")
    dr = ImageDraw.Draw(im)
    T(dr, (88, 1258), "L1–L6 层位行程（mm）", 23, True, BLUE)
    colx = [600, 810, 970, 1130, 1290, 1450, 1610, 1770, 1930, 2090]
    heads = ["层", "层高H", "RAISE lift", "落箱/让位", "托举位料箱底(H+20)", "落箱后", "镜头高(H+16)", "Fork_X", "槽/板深", "状态"]
    for xx, hh in zip(colx, heads):
        if hh == "托举位料箱底(H+20)":
            T(dr, (xx, 1282), "托举位料箱底", 13, True, INK)
            T(dr, (xx, 1298), "(H+20)", 13, True, INK)
        else:
            T(dr, (xx, 1290), hh, 16, True, INK)
    for j, row in enumerate(d.layer_table()):
        vals = [row["layer"], row["shelf_surface_y_mm"], row["raise_lift_mm"],
                "%d/%d" % (row["lower_lift_mm"], row["clear_lift_mm"]),
                row["tote_bottom_raised_y_mm"], row["tote_bottom_landed_y_mm"],
                row["lower_camera_y_at_scan_mm"], "670", "500贯通",
                "通过" if d.LIFT_MIN_MM <= row["clear_lift_mm"] <= d.LIFT_MAX_MM and row["raise_lift_mm"] <= 1340 else "超限"]
        yy = 1322 + j * 19
        for xx, vv in zip(colx, vals):
            T(dr, (xx, yy), str(vv), 15, j == 0, BLUE if j == 0 else INK)
    T(dr, (88, 1438), "Lift下限统一为-210：L1落箱-190、叉唇让位-204（落箱位再降14，叉唇顶低于层板顶2 mm），余量6 mm；最高L6 RAISE+1330、落箱+1310、让位+1296。", 16, True, RED)
    out = OUT / "A04L_motion_sequence.png"; im.convert("RGB").save(out, optimize=True); return out


def sw_evidence():
    """把SolidWorks实际重生成的预览和Motion结果汇总成证据图。"""
    W, H = 2400, 1460
    im = Image.new("RGBA", (W, H), LANE); dr = ImageDraw.Draw(im)
    sheet_header(dr, "A 组｜SolidWorks 2022 SP05｜实机重生成",
                 "AGV-A04-L Rev.2：SLDASM / STEP 与顺序 Motion 已运行",
                 "L3实例：14.0 s、10 fps、141帧；5个AEMLinearMotor；保存重开后读到5个马达")
    for i, (name, title, sub) in enumerate((
        ("A04L_extended_L3.png", "7.0 s｜伸叉到位（升 H+20）", "一级 +390、二级相对 +280，总 Fork_X=+670"),
        ("A04L_tote_left_on_shelf_L3.png", "14.0 s｜空叉收回、托台复位", "Tote 留在L3，x/y保持 +670 / +410 mm；Parcel随Tote"),
    )):
        x0 = 55 + i * 1170
        f.rounded_card(im, (x0, 205, x0 + 1120, 1110), radius=24)
        dr = ImageDraw.Draw(im)
        T(dr, (x0 + 28, 225), title, 30, True, BLUE)
        T(dr, (x0 + 28, 266), sub, 18, False, MUTED)
        src = f.auto_crop(Image.open(PREV / name).convert("RGB"), pad=30)
        f.fit_paste(im, src, (x0 + 45, 320, x0 + 1075, 1050))
    f.rounded_card(im, (55, 1150, 2345, 1375), radius=22, fill="#E1EAF5", outline="#CFDCEC")
    dr = ImageDraw.Draw(im)
    T(dr, (88, 1166), "Motion实测读数（{0}）".format("L3"), 25, True, BLUE)
    vals = [
        ("430 → 396 → 0", "托台 Lift_Y/mm", "降34：20落箱+14让位；Tote留层 +410"),
        ("+390 / +670", "一级 / 二级绝对/mm", "二级相对一级+280，合计+670"),
        ("+670 / +410", "空叉退出后Tote/mm", "托台复位时Tote仍保持，脱叉成立"),
        ("5 / 141 / 14", "重开马达 / 帧 / 秒", "5个AEMLinearMotor，保存重开读取成功"),
    ]
    for j, (big, mid, small) in enumerate(vals):
        xx = 90 + j * 555
        T(dr, (xx, 1207), big, 31, True, BLUE)
        T(dr, (xx, 1250), mid, 19, True, INK)
        T(dr, (xx, 1280), small, 15, False, MUTED)
    T(dr, (92, 1332), "上图为Rev.2让位修正后的SolidWorks L3实机求解：托台430→396→0，Tote留层+410；空叉收回时叉唇顶低于层板顶2 mm。Motion为运动学重放，无接触/重力/力控求解。", 16, True, RED)
    out = OUT / "A04L_SW_evidence.png"; im.convert("RGB").save(out, optimize=True); return out


if __name__ == "__main__":
    print(overview())
    print(tolerance_figure())
    print(motion_sequence())
    print(sw_evidence())
