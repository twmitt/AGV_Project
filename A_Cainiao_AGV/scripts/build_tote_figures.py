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
    W, H = 2400, 1460
    im = Image.new("RGBA", (W, H), LANE); dr = ImageDraw.Draw(im)
    sheet_header(dr, "A 组｜结构与机构｜2026-12-31｜Rev.2",
                 "AGV-A04-L 高料箱分层存取车方案",
                 "两级伸缩货叉 + 解耦料箱 + 六层贯通槽货架；±80 mm 停靠偏差双端校核")
    f.rounded_card(im, (55, 205, 1450, 1190), radius=26)
    f.rounded_card(im, (1485, 205, 2345, 1190), radius=26, fill="#0F2A44")
    dr = ImageDraw.Draw(im)
    T(dr, (90, 222), "侧视几何（按参数比例，落箱后 / 空叉未收回）", 26, True, BLUE)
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
    # 地面下视相机（车前固定）
    rect(325, 300, 352, 334, fill="#222C36", outline=ORANGE)
    # 升降托台：落箱后 lift=H-490=410 → 顶面 462+410=872（低于 L3 板顶 900）
    lift_low = d.lower_lift_mm(900.0)
    deck = d.CARRIAGE_DECK_TOP_Y_MM + lift_low          # 872
    rrect(-150, deck - 70, 300, deck, r=6, fill="#2D67B2", outline=BLUE_D)
    # 两级伸缩货叉（Fork_X=670=390+280）：一级梁自托台伸出，叉齿 360..890 入槽
    rect(150, deck + 2, 390, deck + 12, fill="#9EADBE", outline="#647586")
    rect(360, 888, 890, 900, fill="#B7C4D2", outline="#647586")
    rrect(360, 878, 390, 912, r=3, fill="#647586")
    # 载货相机（随叉）与下层相机（随托台）
    rect(390, 935, 407, 960, fill="#222C36", outline=ORANGE)
    dr.ellipse((pm(210) - 4, hm(896) - 4, pm(210) + 4, hm(896) + 4), fill=GREEN)
    # 层口码牌（L3，x=480 贴层板前缘）
    rect(472, 875, 488, 925, fill="#F2C58A", outline=ORANGE)
    # 解耦料箱（落箱后：底 900 在 L3 层板上，x=602..878）+ 内部包裹
    rrect(602, 900, 878, 1110, r=8, fill="#2D67B2", outline=BLUE_D, width=3)
    rect(620, 930, 860, 1080, fill="#B7865D")
    # 主图尺寸与引线
    arrow(dr, (pm(-360), hm(0)), (pm(-360), hm(2136)), MUTED, 2, 8)
    arrow(dr, (pm(-360), hm(2136)), (pm(-360), hm(0)), MUTED, 2, 8)
    T(dr, (94, 700), "2136", 15, True, MUTED)
    arrow(dr, (pm(500), 1138), (pm(1000), 1138), BLUE, 2, 8)
    arrow(dr, (pm(1000), 1138), (pm(500), 1138), BLUE, 2, 8)
    T(dr, (pm(500), 1145), "层板深 500（贯通槽 500）", 14, True, BLUE)
    T(dr, (112, 1150), "车体 640×418（含下视相机 670×418）", 13, False, MUTED)
    # 部件引线（主图只放短标签，避免互相压字）
    T(dr, (250, 846), "升降托台", 14, True, BLUE)
    arrow(dr, (292, 842), (pm(60), hm(802) + 2), BLUE, 2, 7)
    T(dr, (286, 726), "两级伸缩货叉", 14, True, MUTED)
    arrow(dr, (384, 748), (pm(360) - 2, hm(893)), "#647586", 2, 7)
    T(dr, (pm(618), 720), "料箱", 13, True, WHITE)
    T(dr, (pm(608), 740), "276×210", 11, False, "#E3EDF7")
    T(dr, (392, 1090), "下视相机", 11, True, ORANGE)

    # ---- 右侧：L3 对接区放大（同一几何，等比放大）----
    S2 = 0.9
    qx = lambda x: 742 + S2 * (x - 280)
    qy = lambda y: 300 + S2 * (1180 - y)

    def qrect(x0, y0, x1, y1, **kw):
        dr.rectangle((qx(x0), qy(y1), qx(x1), qy(y0)), **kw)

    def qrrect(x0, y0, x1, y1, r=6, **kw):
        dr.rounded_rectangle((qx(x0), qy(y1), qx(x1), qy(y0)), radius=r, **kw)

    T(dr, (742, 270), "L3 对接区放大（落箱完成，料箱底=层板顶 900）", 18, True, BLUE)
    # 立柱与 L3 层板
    qrect(485, 800, 500, 1180, fill="#7C8B9C")
    qrect(1000, 800, 1015, 1180, fill="#7C8B9C")
    qrect(500, 880, 1000, 900, fill="#C6D0DC", outline="#73879A")
    T(dr, (qx(1004) - 6, qy(900) - 16), "L3", 13, True, MUTED)
    # 托台前段（在放大窗左界外，仅示滑台上沿） → 省略；一级梁从 x=330 画到 390
    qrect(330, deck + 2, 390, deck + 12, fill="#9EADBE", outline="#647586")
    # 叉齿（在贯通槽内）与横梁
    qrect(360, 888, 890, 900, fill="#B7C4D2", outline="#647586")
    qrrect(360, 878, 390, 912, r=3, fill="#647586")
    # 落箱前高度 920 虚线（δ=20）
    for xd in range(602, 878, 16):
        dr.line((qx(xd), qy(920), qx(min(878, xd + 8)), qy(920)), fill=RED, width=2)
    # 载货相机、层口码牌
    qrect(390, 935, 407, 960, fill="#222C36", outline=ORANGE)
    qrect(472, 875, 488, 925, fill="#F2C58A", outline=ORANGE)
    # 解耦料箱与包裹
    qrrect(602, 900, 878, 1110, r=10, fill="#2D67B2", outline=BLUE_D, width=3)
    qrect(620, 930, 860, 1080, fill="#B7865D")
    T(dr, (qx(630), qy(1070)), "解耦料箱 276×184×210", 15, True, WHITE)
    T(dr, (qx(652), qy(1020)), "（内为包裹）", 14, False, "#E3EDF7")

    def qdim(x0, x1, py, label, fill=INK, size=14):
        arrow(dr, (qx(x0), py), (qx(x1), py), fill, 2, 7)
        arrow(dr, (qx(x1), py), (qx(x0), py), fill, 2, 7)
        w = dr.textlength(label, font=f.font(size, False))
        T(dr, ((qx(x0) + qx(x1)) / 2 - w / 2, py - size - 6), label, size, False, fill)

    qdim(500, 602, qy(1145), "入层 102", INK)
    qdim(602, 878, qy(1165), "料箱 276", INK)
    qdim(890, 1000, qy(1145), "叉尖余 110", RED)
    qdim(500, 1000, qy(820) + 30, "层板深 500 / 贯通槽 500", BLUE)
    # 引线标注
    T(dr, (750, 470), "载货相机 x=407", 13, True, ORANGE)
    arrow(dr, (836, 488), (qx(407) + 2, qy(948)), ORANGE, 2, 6)
    T(dr, (748, 596), "横梁 x=390（层前）", 13, True, MUTED)
    arrow(dr, (qx(375), 604), (qx(375), qy(912) + 2), "#647586", 2, 6)
    T(dr, (980, 585), "层口码牌 x=480", 13, True, ORANGE)
    arrow(dr, (1000, 590), (qx(480), qy(925) + 2), ORANGE, 2, 6)
    T(dr, (1150, 600), "叉齿（厚 12，槽内）→ 叉尖 890", 13, True, MUTED)
    arrow(dr, (1200, 600), (qx(860), qy(900) + 2), "#647586", 2, 6)
    T(dr, (748, 634), "红虚线 = 落箱前料箱底 920（δ=20）", 12, True, RED)

    # ---- 右侧下方：读图说明 ----
    T(dr, (742, 676), "读图：谁是谁", 18, True, BLUE)
    legend = [
        ("#1E4F9C", "深蓝：车体·门架（高 2136）——车上的“架子”"),
        ("#2D67B2", "中蓝：升降滑台/托台（Lift_Y −200…+1340；落箱后顶 872）"),
        ("#B7C4D2", "银灰：两级伸缩货叉 Fork_X=670=390+280（叉齿 360…890 入槽）"),
        ("#B7865D", "蓝框棕心：解耦料箱（内为包裹；落箱后留在层板，与叉脱开）"),
        ("#7C8B9C", "灰色：仓库货架（六层贯通槽，固定不随车；前立面 x=500）"),
    ]
    yy = 710
    for col, txt in legend:
        dr.rounded_rectangle((742, yy + 3, 760, yy + 21), radius=4, fill=col)
        T(dr, (768, yy), txt, 15, False, INK)
        yy += 36
    T(dr, (742, yy + 8), "图中状态：升到 L3 → 伸叉 670 → 托台降 20 落箱（料箱底 900 落在层板上）", 15, True, INK)
    T(dr, (742, yy + 38), "→ 空叉两级收回 670，料箱留在货架层板 → 托台复位到行驶位。", 15, True, INK)
    T(dr, (742, yy + 74), "关键余量：入层 102（后溜 80 仍余 22）｜叉尖 x=890 距后板 110｜横梁 x=390 距层前缘 110", 14, False, MUTED)
    T(dr, (742, yy + 102), "槽：层板深 = 贯通槽 500，槽中心 z=±80、槽宽 34（叉齿宽 28、厚 12）；中条支承料箱 126 mm", 14, False, MUTED)
    T(dr, (742, yy + 130), "本图不是 CAD 截图：尺寸取自 a04_layer_design.py（Rev.2）参数，仅作结构说明。", 13, False, MUTED)

    # right key cards
    items = [
        ("640×418 mm", "底盘；静态R=2（0.40 m）", "带固定下视相机外廓670×418，半对角394.9 mm"),
        ("-200…+1340 mm", "Lift_Y双向；L1落箱需-190", "清单A3/B5已统一-200，留10 mm余量"),
        ("670 mm = 390+280", "两级伸缩 Fork_X", "料箱 x=602..878；叉尖 x=890；横梁/相机随叉留在层前"),
        ("H=300…1800 mm", "六层；落箱 δ=20 mm", "raise=H+20-490；lower=H-490"),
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
    # bottom
    f.rounded_card(im, (55, 1220, 2345, 1415), radius=22, fill="#E1EAF5", outline="#CFDCEC")
    dr = ImageDraw.Draw(im)
    T(dr, (88, 1238), "本轮裁决", 25, True, BLUE)
    T(dr, (250, 1238), "不用 600/400；改为 Fork_X=670、层板深500、贯通槽500（槽中心±80、槽宽34）。", 24, True, INK)
    T(dr, (88, 1284), "D侧方向：两排前立面朝中央主通道——A1–A3朝南、B1–B3朝北；层板向背侧加厚：A北扩(y9..11)、B南扩(y19..21)。", 18, True, RED)
    T(dr, (88, 1315), "官方A参数与主线raw图均已同步3格/600（原136+新增68=204格，R仍为2）；D只取前立面60，W/E端面不计。Rev.2 SLDASM/STEP已实机重生成，L3 Motion已求解14 s/141帧/5马达；本图不是CAD截图。", 17, False, MUTED)
    T(dr, (88, 1352), "质量/质心、叉挠度、门架屈曲仅做了预算级初算；FEA、模态、制动/互锁和样机试验未完成。", 17, True, MUTED)
    out = OUT / "A04L_overview.png"; OUT.mkdir(parents=True, exist_ok=True); im.convert("RGB").save(out, optimize=True); return out


def tolerance_figure():
    W, H = 2400, 1420
    im = Image.new("RGBA", (W, H), LANE); dr = ImageDraw.Draw(im)
    sheet_header(dr, "A 组｜±80 mm 停靠误差裁决",
                 "为什么不能按 Fork_X=600 / 层板深400 建",
                 "车体系坐标：货架前缘随停靠误差平移；料箱前移至叉唇处后仍保持双端完整承托")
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
    f.rounded_card(im, (55, 1138, 2345, 1394), radius=22, fill="#E1EAF5", outline="#CFDCEC")
    dr = ImageDraw.Draw(im)
    T(dr, (88, 1154), "裁决口径", 25, True, BLUE)
    notes = [
        "1) Fork_X=600 / 层板400：后溜80时料箱后壁有80 mm在层外；若把料箱前移补足，前冲时叉尖/横梁会撞后板或层板前缘，因此必须同时改行程与层板深度。",
        "2) 本方案 Fork_X=670、层板深500、贯通槽500；按±80最终校核：后溜后壁进22、前冲叉尖余30、横梁余30、载货相机余13。几何硬极限后溜102、前冲110（−102/+110）。料箱全伸x=602..878，叉尖x=890。",
        "3) 槽中心z=±80、槽宽34、贯通500；叉齿z=±66..94（宽28，侧隙3）。料箱底实际由中条z=-63..+63支承126 mm；清单中116 mm是误把两槽全宽都从184中减去，不能据此低估支承。",
    ]
    yy = 1200
    for j, s in enumerate(notes):
        for line in wrap_lines(dr, s, 16, 2200, j == 1):
            T(dr, (95, yy), line, 16, j == 1, INK if j != 1 else RED)
            yy += 28
        yy += 4
    out = OUT / "A04L_tolerance_envelope.png"; im.convert("RGB").save(out, optimize=True); return out


def line_chart(dr, box, xs, ys, title, ymin, ymax, color, phase_bounds):
    x0, y0, x1, y1 = box
    dr.rounded_rectangle((x0, y0, x1, y1), radius=16, fill="#FFFFFF", outline="#D8E0EA")
    T(dr, (x0 + 22, y0 + 14), title, 20, True, INK)
    gx0, gtop, gx1, gbottom = x0 + 65, y0 + 58, x1 - 24, y1 - 48
    for val in (ymin, (ymin + ymax) / 2, ymax):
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
                 "升 → 校验窗口 → 两级伸叉 → 降20落箱 → 空叉退 → 托台复位",
                 "两级叉同时伸出/收回各3.0 s（非串行）；总峰值335 mm/s；14.0 s / 141帧 / 5马达。QR识别本身不在Motion内。")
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
    for tv in range(15):
        px = x0 + tv / 14 * (x1 - x0)
        T(dr, (px - 8, 326), "%d" % tv, 14, False, MUTED)
    T(dr, (90, 342), "料箱在4.0–7.0 s随伸叉前移；7.6 s后空叉收回、托台复位时，Tote x/y均保持不动。", 15, True, MUTED)
    # charts
    rows = d.sample_schedule("L3", 0.05)
    ts = [r["t_s"] for r in rows]
    pb = [(a, b, n) for n, a, b, _ in d.PHASES]
    line_chart(dr, (55, 400, 1130, 790), ts, [r["lift_y"] for r in rows],
               "Lift_Y / mm（L3：0→430→410→0）", -50, 500, "#2D67B2", pb)
    line_chart(dr, (1165, 400, 2345, 790), ts, [r["fork_total_mm"] for r in rows],
               "Fork_X 两级合计 / mm（0→670→0）", -50, 720, "#F27A1A", pb)
    line_chart(dr, (55, 820, 1130, 1210), ts, [r["tote_x"] for r in rows],
               "Tote_X / mm（0→670，空叉收回时不动）", -50, 720, "#0FA77A", pb)
    line_chart(dr, (1165, 820, 2345, 1210), ts, [r["tote_y"] for r in rows],
               "Tote_Y / mm（随升/降到层位后保持）", -50, 500, "#7A4DB8", pb)
    # layer table
    f.rounded_card(im, (55, 1243, 2345, 1470), radius=20, fill="#E1EAF5", outline="#CFDCEC")
    dr = ImageDraw.Draw(im)
    T(dr, (88, 1258), "L1–L6 层位行程（mm）", 23, True, BLUE)
    colx = [600, 810, 970, 1130, 1290, 1450, 1610, 1770, 1930, 2090]
    heads = ["层", "层高H", "RAISE lift", "LOWER lift", "料箱底升起", "落箱后", "相机扫码高", "Fork_X", "槽/板深", "状态"]
    for xx, hh in zip(colx, heads):
        T(dr, (xx, 1290), hh, 16, True, INK)
    for j, row in enumerate(d.layer_table()):
        vals = [row["layer"], row["shelf_surface_y_mm"], row["raise_lift_mm"], row["lower_lift_mm"],
                row["tote_bottom_raised_y_mm"], row["tote_bottom_landed_y_mm"],
                row["lower_camera_y_at_scan_mm"], "670", "500贯通", "通过" if -200 <= row["lower_lift_mm"] <= 1340 and row["raise_lift_mm"] <= 1340 else "超限"]
        yy = 1322 + j * 19
        for xx, vv in zip(colx, vals):
            T(dr, (xx, yy), str(vv), 15, j == 0, BLUE if j == 0 else INK)
    T(dr, (88, 1438), "清单A3/B5的Lift下限已统一为-200（L1落箱需-190，留10 mm余量）。最高L6 RAISE+1330、LOWER+1310，均在-200..+1340内。", 16, True, RED)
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
        ("430 → 410 → 0", "托台 Lift_Y/mm", "升到H+20，降20落箱，再复位"),
        ("+390 / +670", "一级 / 二级绝对/mm", "二级相对一级+280，合计+670"),
        ("+670 / +410", "空叉退出后Tote/mm", "托台复位时Tote仍保持，脱叉成立"),
        ("5 / 141 / 14", "重开马达 / 帧 / 秒", "5个AEMLinearMotor，保存重开读取成功"),
    ]
    for j, (big, mid, small) in enumerate(vals):
        xx = 90 + j * 555
        T(dr, (xx, 1207), big, 31, True, BLUE)
        T(dr, (xx, 1250), mid, 19, True, INK)
        T(dr, (xx, 1280), small, 15, False, MUTED)
    T(dr, (92, 1332), "同一L3实例只求解一次；关键姿态/位移读取自SolidWorks求解结果。边界：Tote的X/Y为运动学重放，不是接触/重力/力控求解；未做QR算法、防坠制动或结构FEA。", 16, True, RED)
    out = OUT / "A04L_SW_evidence.png"; im.convert("RGB").save(out, optimize=True); return out


if __name__ == "__main__":
    print(overview())
    print(tolerance_figure())
    print(motion_sequence())
    print(sw_evidence())
