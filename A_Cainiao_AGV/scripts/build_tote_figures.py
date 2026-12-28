# -*- coding: utf-8 -*-
"""成员A｜AGV-A04 高料箱车报告图：结构总览 + 随托台相机的二维码投递流程。"""
from __future__ import annotations

import json
from pathlib import Path

from PIL import Image, ImageDraw

import build_report_figures as f
import build_tote_agv as t

OUT = t.OUT
PREV = OUT / "previews"
BLUE, BLUE_D, SILVER = t.BLUE, t.BLUE_DARK, t.SILVER
LANE = "#EEF1F5"; INK = "#111A23"; MUTED = "#5D6C7D"; ORANGE = "#F27A1A"; GREEN = "#0FA77A"


def overview():
    W, H = 2400, 1390
    im = Image.new("RGBA", (W, H), LANE); d = ImageDraw.Draw(im)
    d.text((80, 32), "项目B ｜ 成员A · 结构与机构 ｜ 原型参照改型", font=f.font(24, True), fill=f.BLUE)
    d.text((80, 70), "AGV-A04 高料箱升降与前伸定位移动机器人（缩比教学版）", font=f.font(48, True), fill=INK)
    d.text((82, 144), "按文章蓝色多层料箱AGV缩比；不使用关节臂。当前仅验证“高位可达+前伸定位”，不含放箱/取箱交接。", font=f.font(23), fill=MUTED)
    f.rounded_card(im, (60, 195, 1160, 1120), radius=28)
    f.rounded_card(im, (1240, 195, 2340, 1120), radius=28)
    st = f.auto_crop(Image.open(PREV / "agv_tote_stowed_hi.png").convert("RGB"), pad=35)
    lf = f.auto_crop(Image.open(PREV / "agv_tote_lifted_hi.png").convert("RGB"), pad=28)
    f.fit_paste(im, st, (100, 225, 1120, 1010)); f.fit_paste(im, lf, (1280, 225, 2300, 1010))
    d = ImageDraw.Draw(im)
    d.rounded_rectangle((98, 1034, 170, 1088), radius=14, fill=BLUE); d.text((116, 1039), "01", font=f.font(31, True), fill="white")
    d.text((192, 1028), "收拢/搬运：托台低位，货叉缩回", font=f.font(32, True), fill=INK)
    d.text((192, 1074), "固定门架高2136 mm；收拢包络640×418×2136 mm；A包0.20 m/格、R=2时0.40 m行驶半径", font=f.font(19), fill=MUTED)
    d.rounded_rectangle((1278, 1034, 1350, 1088), radius=14, fill=BLUE); d.text((1296, 1039), "02", font=f.font(31, True), fill="white")
    d.text((1372, 1028), "高位前伸定位：托台+1322 mm，货叉+300 mm", font=f.font(30, True), fill=INK)
    d.text((1372, 1074), "叉齿下表面1.800 m、组件最低1.780 m；下层/顶部相机升至1.808/2.098 m；仅到层口定位", font=f.font(18), fill=MUTED)
    d.rounded_rectangle((60, 1150, 2340, 1230), radius=22, fill="#E1EAF5", outline="#CFDCEC", width=2)
    specs = [("2.136 m", "固定门架高度"), ("1.322 m", "升降行程"), ("300 mm", "货叉前伸"), ("2", "AEMLinearMotor"), ("4", "麦克纳姆轮")]
    for i, (val, txt) in enumerate(specs):
        xx = 100 + i * 445
        d.text((xx, 1162), val, font=f.font(35, True), fill=BLUE); d.text((xx, 1203), txt, font=f.font(19), fill=MUTED)
    d.text((82, 1268), "结构：9类参数化零件 / 12个顶层组件 / 4个配合；新建5类、复用A03四类。托台Y、货叉X各只有一个移动自由度。", font=f.font(20), fill=INK)
    d.text((82, 1308), "边界：仅两直线轴运动学；料箱/包裹固定在TransferFork上，收叉会一起带回；无货架承托、脱叉/抓取，不证明完整放箱/取箱。承载/稳定/防坠/强度未校核。", font=f.font(18), fill=MUTED)
    d.text((82, 1338), "相机：下层对上1.8 m层口仅作几何对轴；顶部外露双目相机为更高靶点辅助预留，当前无俯仰/FOV，不能宣称能读1.8 m目标。", font=f.font(18), fill=MUTED)
    out = OUT / "A04_high_tote_overview.png"; im.convert("RGB").save(out, optimize=True); return out


def qr_workflow():
    W, H = 2400, 1300
    im = Image.new("RGBA", (W, H), LANE); d = ImageDraw.Draw(im)
    d.text((80, 32), "项目B ｜ 成员A · 结构与机构 ｜ AGV-A04 视觉接口", font=f.font(24, True), fill=f.BLUE)
    d.text((80, 70), "高料箱车：下层相机随托台扫码，校验通过后仅伸叉定位", font=f.font(46, True), fill=INK)
    d.text((82, 140), "文章只写“惯性导航+二维码导航”；本项目新增目标层/格口身份码识别。A04用A包六层最高1.8 m示例，不是团队四层基线的L4码。", font=f.font(21), fill=MUTED)
    f.rounded_card(im, (60, 195, 1120, 945), radius=28)
    d.text((92, 218), "相机位置：两台都在升降托台上；下层负责1.8 m层口", font=f.font(28, True), fill=INK)
    d.text((92, 258), "高货架二维码要用升降把下层相机带到约1.8 m扫码高度", font=f.font(18), fill=MUTED)
    # 简化侧视：蓝色底座、银柱、蓝色高位托台、伸缩货叉和二维码
    d.rounded_rectangle((180, 760, 760, 890), radius=24, fill=BLUE, outline=BLUE_D, width=3)
    for x in (300, 640):
        d.ellipse((x - 48, 830, x + 48, 926), fill="#11161B", outline=SILVER, width=4)
        d.ellipse((x - 18, 860, x + 18, 896), fill=BLUE)
    d.rectangle((325, 300, 365, 790), fill="#B8C4D0", outline="#647586", width=2)
    d.rectangle((445, 300, 470, 790), fill="#D9E1EA", outline="#647586", width=2)
    d.rounded_rectangle((305, 275, 520, 310), radius=8, fill=BLUE, outline=BLUE_D, width=2)
    d.rounded_rectangle((500, 345, 730, 390), radius=14, fill=BLUE, outline=BLUE_D, width=2)
    d.rectangle((650, 360, 890, 376), fill=SILVER)
    d.rectangle((850, 360, 875, 390), fill=SILVER)
    # 相机在托台前端，光纤/镜头朝右
    d.rounded_rectangle((690, 318, 752, 353), radius=10, fill="#222C36", outline=ORANGE, width=2)
    d.ellipse((735, 325, 760, 350), fill="#0D1B28", outline=SILVER, width=3)
    d.line((766, 335, 955, 318), fill=GREEN, width=3)
    for k in range(8):
        xx = 766 + (955 - 766) * k / 7; yy = 335 + (318 - 335) * k / 7
        d.ellipse((xx - 2, yy - 2, xx + 2, yy + 2), fill=GREEN)
    d.polygon([(955, 318), (938, 311), (943, 329)], fill=GREEN)
    f.rounded_card(im, (920, 228, 1085, 435), radius=14, fill="#FFFFFF", outline="#C7D2DE")
    d.text((943, 242), "目标层二维码", font=f.font(18, True), fill=INK)
    # 简单QR图案
    qx, qy, qs, n = 954, 275, 100, 9; cell = qs / n
    d.rectangle((qx - 6, qy - 6, qx + qs + 6, qy + qs + 6), fill="white")
    for i in range(n):
        for j in range(n):
            if (i < 3 and j < 3) or (i < 3 and j >= n - 3) or (i >= n - 3 and j < 3):
                on = not (i == 1 and j == 1)
            else:
                on = ((i * 7 + j * 5 + i * j) % 4 == 0)
            if on:
                d.rectangle((qx + j * cell, qy + i * cell, qx + (j + 1) * cell, qy + (i + 1) * cell), fill="#111A23")
    d.text((925, 420), "如某个 L6 层口身份码", font=f.font(15), fill=MUTED)
    d.text((180, 688), "下层相机中心从 y=486 mm 升到 y=1808 mm；", font=f.font(19), fill="#33465C")
    d.text((180, 716), "示例目标 (480,1800,-147) mm：镜头前距离270 mm，轴线偏约1.7°；只是几何对轴。", font=f.font(17), fill="#5D6C7D")
    d.text((180, 596), "顶部外露双目相机升到 y=2098 mm，无俯仰/FOV；对1.8 m目标需下压47.8°，", font=f.font(17), fill="#5D6C7D")
    d.text((180, 622), "只作更高靶点的辅助预留，不计入当前1.8 m层口识别。", font=f.font(17), fill="#5D6C7D")
    d.text((180, 936), "左图仅流程示意、非CAD侧视，省略连接件，不能用于判断接触；QR安装高度/俯仰/FOV需C/D联调标定", font=f.font(16, True), fill="#B43E33")

    f.rounded_card(im, (1150, 195, 2340, 945), radius=28, fill="#FFFFFF", outline="#D8E0EA")
    d.text((1182, 218), "建议作业时序（A04 高料箱版，仅前伸定位）", font=f.font(28, True), fill=INK)
    d.text((1182, 258), "团队主状态机无RAISE/FORK枚举；3D脚本已有“识码后举升”。A04要把举升前移到识码前，DROP暂只做到伸叉定位。", font=f.font(16), fill=MUTED)
    steps = [
        ("① DRIVE｜到站停稳", "车体停在目标货架前；托台低位，货叉缩回。", BLUE),
        ("② RAISE｜升到目标层扫码位", "升降托台把相机带到二维码高度，例如L6顶层；相机约1.808 m。", BLUE),
        ("③ IDENTIFY｜校验目标层QR内容", "必须 success 且 content == 目标格口qr；仅qr_success不算通过，错码按失败计数。", "#0FA77A"),
        ("④ FORK｜前伸300 mm到层口（仅定位）", "只把料箱带到层口；没有托台下落、脱叉或收叉留下，放箱/取箱是未建模的未来动作。", ORANGE),
    ]
    yy = 304
    for title, desc, col in steps:
        f.rounded_card(im, (1190, yy, 2296, yy + 112), radius=16, fill="#F0F6FC", outline="#C9DBEE")
        d.text((1210, yy + 13), title, font=f.font(24, True), fill=col)
        d.text((1210, yy + 52), desc, font=f.font(18), fill=INK)
        yy += 128
    f.rounded_card(im, (1190, 838, 2296, 918), radius=16, fill="#FFF3F1", outline="#E5A59D")
    d.text((1210, 849), "识别失败、错码或不在扫码位：累计重试，超过 qr_max_retries=3 → SAFE_STOP；不得伸叉。", font=f.font(17, True), fill="#B43E33")

    f.rounded_card(im, (60, 975, 2340, 1240), radius=24, fill="#E1EAF5", outline="#CFDCEC")
    d.text((92, 992), "审查后的口径与边界（只改A包，团队B/C/D代码不动）", font=f.font(25, True), fill=BLUE)
    notes = [
        "1. A04下层相机随托台上行；顶部外露双目相机高出料箱，但无俯仰/FOV，对1.8 m目标需下压约47.8°，只作更高靶点的辅助预留。",
        "2. 行程：托台Y +1322 mm、货叉X +300 mm；仅两轴定位。蓝色料箱固定在TransferFork上，收叉会一起带回，没有放箱/取箱、货架承托或脱叉动作。",
        "3. 基线：A04沿用A包六层（最高1.8 m）、0.20 m/格、R=2；团队主工程是四层（最高1.0 m）、0.10 m/格、R=1，暂不直接并入。",
        "4. 状态机：主状态机无RAISE/FORK枚举；3D脚本已有识码后举升。A04须把举升前移，并在伸叉前校验 content==目标格口qr；仅qr_success不够。",
        "5. 边界：A04未实现二维码识别算法、FOV/成功率、状态机或团队代码修改；相机是结构和位置示意。qr_max_retries=3来自团队。",
    ]
    yy = 1028
    for note in notes:
        d.text((96, yy), note, font=f.font(18), fill=INK); yy += 36
    d.text((96, 1210), "边界：只证明高位可达和前伸定位，不证明放箱/取箱完成；没有识别试验，也不是成功率证据。", font=f.font(16), fill=MUTED)
    out = OUT / "A04_qr_workflow.png"; im.convert("RGB").save(out, optimize=True); return out


if __name__ == "__main__":
    print(overview())
    print(qr_workflow())
