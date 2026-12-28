# -*- coding: utf-8 -*-
"""成员A｜AGV-A04 高料箱升降与前伸定位移动机器人（缩比教学版）SolidWorks 2022 COM 建模。

原型参照（只作形态/系统思路参考，不复制商用代码或性能指标）：
浙江公路技师学院校园快递驿站智慧物流货到人系统中的蓝色多层料箱AGV。
本变体将5.2 m高的仓储料箱AGV缩比为2.136 m高的教学样机：
- 蓝色低底盘 + 四轮麦克纳姆轮（沿用A03底盘尺度；A包0.20 m/格、R=2时约0.40 m行驶半径）；
- 银色后置双立柱门架，升降托台沿两根导向柱上下；
- 蓝色托台集成两台前视二维码相机：下层小相机+顶部明显外露的双目扫码相机，均随托台升降；
- 伸缩货叉携带蓝色料箱/棕色包裹，向前伸300 mm到层口（仅高位前伸定位，不含放箱/取箱交接）；
- 不设关节臂，与原A03主方案并存为独立变体。

坐标X向前、Y向上、Z向右，内部用m，输出mm。仅重建本变体输出目录，不覆盖A03文件。
"""
from __future__ import annotations

import argparse
import json
import math
import shutil
import time
from pathlib import Path

import pythoncom
from win32com.client import VARIANT

import build_solidworks_model as b

ROOT = Path(__file__).resolve().parents[1]
A03_OUT = ROOT / "outputs" / "solidworks"
OUT = ROOT / "outputs" / "solidworks_tote"
PARTS = OUT / "parts"
ASM_FILE = OUT / "AGV_Cainiao_Tote.SLDASM"
mm = 0.001

# 本变体专用尺寸（mm）
MAST_TOP_Y = 2136.0
MAST_GUIDE_TOP_Y = 2120.0
CARRIAGE_DECK_TOP_Y = 462.0
LIFT_STROKE_MM = 1322.0          # 货叉下表面由478升到1800 mm，覆盖1.8 m顶层
FORK_STROKE_MM = 300.0           # 货叉相对托台前伸300 mm
DURATION_S = 4.0

# 外观色
BLUE = "#1E4F9C"; BLUE_DARK = "#153C76"; BLUE_LIGHT = "#3168B8"
SILVER = "#B8C4D0"; STEEL = "#647586"; DARK = "#1B2631"; GREEN = "#2FD69E"
ORANGE = "#F27A1A"; BROWN = "#B7865D"; TAPE = "#E8D4A8"; WHITE = "#F1F4F7"
GLASS = "#080D13"

b.PART_COLORS.update({
    "ToteFrame": "#1E4F9C",
    "ToteWheel": "#11161B",
    "MastFrame": "#9EADBE",
    "LiftCarriage": "#1E4F9C",
    "TransferFork": "#B8C4D0",
})
b.PARTS = PARTS


def build_tote_frame(sw, infos):
    """蓝色低底盘：沿用A03的640×418四轮麦轮底盘结构，改为蓝色外壳。"""
    print("Building ToteFrame (blue low chassis)...", flush=True)
    d = b.new_part(sw); pl = b.find_planes(d)
    b.rounded_prism_y(d, pl, -300, 270, -200, 200, 45, 45, 235, "MainDeck")
    # 顶置设备安装台：把A03的计算机/LiDAR/急停从y=260的底标高接到甲板(y=235)。
    # 顶部y=260与这些零件底面同面接触，底部与MainDeck顶面相接。
    b.rounded_prism_y(d, pl, -265, 265, -160, 160, 22, 235, 260, "EquipmentMountingDeck")
    for sign, tag in ((1, "R"), (-1, "L")):
        z0, z1 = sorted((sign * 165, sign * 205))  # 外扩3mm，让Accent侧条(z=±202.2..204.2)嵌入侧梁
        b.box(d, pl, -240, 240, 190, 235, z0, z1, "SideRail_" + tag)
    b.rounded_prism_y(d, pl, 267, 318, -180, 180, 24, 125, 238, "FrontBumper")
    b.rounded_prism_y(d, pl, -318, -267, -180, 180, 24, 125, 238, "RearBumper")
    b.box(d, pl, 242, 292, 218, 240, -160, 160, "FrontCarrierBeam")
    b.box(d, pl, -292, -242, 218, 240, -160, 160, "RearCarrierBeam")
    for sign, tag in ((1, "R"), (-1, "L")):
        z0, z1 = sorted((sign * 115, sign * 137))
        b.poly_prism_z(d, pl, b.link_bar_xy((245, 236), (297, 213), 24), z0, z1, "FrontBumperStay_" + tag)
        b.poly_prism_z(d, pl, b.link_bar_xy((-245, 236), (-297, 213), 24), z0, z1, "RearBumperStay_" + tag)
    bolt_pos = [(-280, 180), (-280, -180), (250, 180), (250, -180), (-130, 185),
                (90, 185), (-130, -185), (90, -185), (-20, 185), (-20, -185)]
    for k, (bx, bz) in enumerate(bolt_pos, 1):
        b.cyl_y(d, pl, bx, bz, 4.2, 260, 263, "DeckBolt_%02d" % k)
    for idx, (wx, wz) in enumerate(b.WHEEL_POS_XZ, 1):
        zsign = 1 if wz > 0 else -1
        z0, z1 = sorted((zsign * 119, zsign * 141))
        b.poly_prism_z(d, pl, b.link_bar_xy((wx, 235), (wx, b.WHEEL_AXIS_Y), 36), z0, z1,
                       "WheelUpright_%s%d" % ("R" if zsign > 0 else "L", idx))
        pz0, pz1 = sorted((zsign * 92, zsign * 142))
        b.cyl_z(d, pl, wx, b.WHEEL_AXIS_Y, 30, pz0, pz1, "HubMotorPod_%s%d" % ("R" if zsign > 0 else "L", idx))
        fz0, fz1 = sorted((zsign * 113, zsign * 147))
        b.cyl_z(d, pl, wx, 220, 20, fz0, fz1, "WheelArmPivot_%s%d" % ("R" if zsign > 0 else "L", idx))
    return b.save_and_close(sw, d, "ToteFrame", infos, body_colors={
        "MainDeck": BLUE, "EquipmentMountingDeck": BLUE_DARK, "SideRail": BLUE_DARK, "FrontBumper": BLUE, "RearBumper": BLUE,
        "FrontCarrierBeam": BLUE_DARK, "RearCarrierBeam": BLUE_DARK,
        "FrontBumperStay": SILVER, "RearBumperStay": SILVER, "DeckBolt": SILVER,
        "WheelUpright": BLUE_DARK, "HubMotorPod": STEEL, "WheelArmPivot": DARK})


def build_tote_wheel(sw, infos):
    """与A03同尺寸的麦克纳姆轮，蓝色轮毂盖配蓝色低底盘。"""
    print("Building ToteWheel...", flush=True)
    d = b.new_part(sw); pl = b.find_planes(d)
    b.cyl_z(d, pl, 0, 0, 55, -25, 25, "TireBody")
    b.cyl_z(d, pl, 0, 0, 30, -31, 31, "HubBody")
    for k in range(10):
        phi = k * 36.0; rr = math.radians(phi)
        cx, cy = 41.5 * math.cos(rr), 41.5 * math.sin(rr)
        poly = b.rounded_rect_xy(cx, cy, 46, 16, phi + 45.0, 7)
        b.poly_prism_z(d, pl, poly, -28, 28, "Roller_%02d" % (k + 1))
    b.cyl_z(d, pl, 0, 0, 15, -34, 34, "HubCap")
    return b.save_and_close(sw, d, "ToteWheel", infos, body_colors={
        "TireBody": "#11161B", "Roller": "#2F3842", "HubBody": "#98A4B1", "HubCap": BLUE_LIGHT})


def build_mast_frame(sw, infos):
    """后置银色双导柱门架：两根导向柱半径不同以防配合选错，顶部蓝色横梁。"""
    print("Building MastFrame (silver twin guide mast, 2136 mm tall)...", flush=True)
    d = b.new_part(sw); pl = b.find_planes(d)
    # 中央立柱、后置底座法兰与顶部蓝色横梁
    b.rounded_prism_y(d, pl, -215, -150, -60, 60, 10, 236, MAST_GUIDE_TOP_Y, "MastSpine")
    b.rounded_prism_y(d, pl, -245, -65, -165, 165, 22, 235, 249, "MastBaseFlange")
    b.rounded_prism_y(d, pl, -245, -65, -170, 170, 22, 2118, MAST_TOP_Y, "MastTopHead")
    # 两根导向柱：左r12、右r14；升降托台对应左r20、右r24
    b.cyl_y(d, pl, -140, -155, 12, 236, MAST_GUIDE_TOP_Y, "MastGuideRod_L")
    b.cyl_y(d, pl, -140, 155, 14, 236, MAST_GUIDE_TOP_Y, "MastGuideRod_R")
    # 黄色安全标识带（正面立柱）
    b.box(d, pl, -151, -148.5, 270, 360, -46, 46, "MastSafetyLabel")
    b.box(d, pl, -151, -148.5, 372, 410, -46, 46, "MastIdLabel")
    return b.save_and_close(sw, d, "MastFrame", infos, body_colors={
        "MastSpine": SILVER, "MastBaseFlange": BLUE_DARK, "MastTopHead": BLUE,
        "MastGuideRod_L": "#D9E1EA", "MastGuideRod_R": "#D9E1EA",
        "MastSafetyLabel": "#F2C84B", "MastIdLabel": WHITE})


def build_lift_carriage(sw, infos):
    """蓝色升降托台：滑套/托板/相机、伸缩货叉的固定导轨。"""
    print("Building LiftCarriage (blue lift table with moving QR camera)...", flush=True)
    d = b.new_part(sw); pl = b.find_planes(d)
    # 后挡板、双导向滑套、蓝色托板与联接臂
    b.rounded_prism_y(d, pl, -150, -120, -130, 130, 14, 462, 760, "CarriageBack")
    b.cyl_y(d, pl, -140, -155, 20, 436, 680, "CarriageSleeve_L")
    b.cyl_y(d, pl, -140, 155, 24, 436, 680, "CarriageSleeve_R")
    b.rounded_prism_y(d, pl, -150, 220, -130, 130, 24, 440, CARRIAGE_DECK_TOP_Y, "CarriageDeck")
    for sign, tag in ((1, "R"), (-1, "L")):
        z0, z1 = sorted((sign * 130, sign * 186))
        b.box(d, pl, -170, -112, 440, CARRIAGE_DECK_TOP_Y, z0, z1, "CarriageArm_" + tag)
    # 两条货叉导轨：左r7、右r9，货叉右滑套r15、左r12
    b.cyl_x(d, pl, 473, -85, 7, -150, 220, "ForkRail_L")
    b.cyl_x(d, pl, 473, 85, 9, -150, 220, "ForkRail_R")
    # 相机支架与相机（集成于托台，随托台升降）
    # 相机装在蓝色托台前部靠左（z=-147）：既避开蓝色料箱(z±92)，也从常用等轴测视角可见。
    # 立柱在z=-157..-133、托台只到z=-130；加横向安装臂把两者实体接通，消除3mm悬空。
    b.box(d, pl, 180, 207, 455, 466, -165, -125, "CameraMountArm")
    b.box(d, pl, 185, 202, 462, 473, -157, -133, "VisionCameraBracket")
    housing_yz = [(486.0 + v, -147.0 + u) for u, v in b.rounded_rect_local(70, 28, 9)]
    b.poly_prism_x(d, pl, housing_yz, 176, 206, "VisionCameraHousing")
    glass_yz = [(486.0 + v, -147.0 + u) for u, v in b.rounded_rect_local(60, 19, 7)]
    b.poly_prism_x(d, pl, glass_yz, 206, 208.5, "VisionCameraGlass")
    b.box(d, pl, 180, 196, 500.2, 501.8, -181, -113, "VisionCameraTopTrim")
    for sign, tag in ((1, "R"), (-1, "L")):
        b.cyl_x(d, pl, 486, -147 + sign * 19, 8.0, 207.5, 211.0, "VisionCameraLensRing_" + tag)
        b.cyl_x(d, pl, 486, -147 + sign * 19, 5.8, 209.5, 211.0, "VisionCameraLensGlass_" + tag)
    b.cyl_x(d, pl, 486, -147, 4.5, 207.5, 211.0, "VisionCameraIRRing")
    b.cyl_x(d, pl, 486, -147, 3.0, 209.5, 211.0, "VisionCameraIRLens")
    b.cyl_x(d, pl, 495, -175, 1.8, 208.0, 209.5, "VisionCameraStatusLED")
    # 托台前部左侧再加一台明显的外露双目扫码相机：装在高于蓝色料箱(顶面700)的立柱上，
    # 货叉伸出/收拢两种姿态都可见；与下层相机上下双相机，覆盖层口码与货箱码。
    b.box(d, pl, 185, 202, 462, 762, -157, -133, "TopVisionCameraPost")
    top_yz = [(776.0 + v, -147.0 + u) for u, v in b.rounded_rect_local(110, 28, 9)]
    b.poly_prism_x(d, pl, top_yz, 176, 206, "TopVisionCameraHousing")
    top_glass_yz = [(776.0 + v, -147.0 + u) for u, v in b.rounded_rect_local(98, 19, 7)]
    b.poly_prism_x(d, pl, top_glass_yz, 206, 208.5, "TopVisionCameraGlass")
    b.box(d, pl, 180, 196, 790.2, 792.0, -202, -92, "TopVisionCameraTopTrim")
    for sign, tag in ((1, "R"), (-1, "L")):
        b.cyl_x(d, pl, 776, -147 + sign * 25, 8.0, 207.5, 211.0, "TopVisionCameraLensRing_" + tag)
        b.cyl_x(d, pl, 776, -147 + sign * 25, 5.8, 209.5, 211.0, "TopVisionCameraLensGlass_" + tag)
    b.cyl_x(d, pl, 776, -147, 4.5, 207.5, 211.0, "TopVisionCameraIRRing")
    b.cyl_x(d, pl, 776, -147, 3.0, 209.5, 211.0, "TopVisionCameraIRLens")
    b.cyl_x(d, pl, 785, -175, 1.8, 208.0, 209.5, "TopVisionCameraStatusLED")
    return b.save_and_close(sw, d, "LiftCarriage", infos, body_colors={
        "CarriageBack": BLUE, "CarriageSleeve_L": STEEL, "CarriageSleeve_R": STEEL,
        "CarriageDeck": BLUE, "CarriageArm": BLUE_DARK,
        "ForkRail_L": SILVER, "ForkRail_R": SILVER,
        "VisionCameraBracket": DARK, "VisionCameraHousing": "#222C36",
        "VisionCameraGlass": GLASS, "VisionCameraTopTrim": ORANGE,
        "VisionCameraLensRing": "#9AA6B3", "VisionCameraLensGlass": "#12324D",
        "VisionCameraIRRing": "#596774", "VisionCameraIRLens": "#24527A",
        "VisionCameraStatusLED": GREEN, "CameraMountArm": "#33414E", "TopVisionCameraPost": DARK,
        "TopVisionCameraHousing": "#222C36", "TopVisionCameraGlass": GLASS,
        "TopVisionCameraTopTrim": ORANGE, "TopVisionCameraLensRing": "#9AA6B3",
        "TopVisionCameraLensGlass": "#12324D", "TopVisionCameraIRRing": "#596774",
        "TopVisionCameraIRLens": "#24527A", "TopVisionCameraStatusLED": GREEN})


def build_transfer_fork(sw, infos):
    """伸缩货叉与蓝色料箱：单级前伸300 mm，货叉下表面最终到达1.800 m。"""
    print("Building TransferFork (telescopic fork + blue tote + parcel)...", flush=True)
    d = b.new_part(sw); pl = b.find_planes(d)
    b.cyl_x(d, pl, 473, -85, 12, -145, -115, "ForkSleeve_L")
    b.cyl_x(d, pl, 473, 85, 15, -145, -115, "ForkSleeve_R")
    b.box(d, pl, -145, -120, 466, 494, -100, 100, "ForkCrossbar")
    for sign, tag in ((1, "R"), (-1, "L")):
        z0, z1 = sorted((sign * 66, sign * 94))
        b.box(d, pl, -145, 220, 478, 490, z0, z1, "ForkTine_" + tag)
        b.box(d, pl, 208, 220, 490, 502, z0, z1, "ForkLip_" + tag)
    # 蓝色开口料箱（底板+四壁）与棕色包裹
    b.rounded_prism_y(d, pl, -100, 176, -92, 92, 14, 490, 500, "ToteBottom")
    b.box(d, pl, 163, 176, 500, 700, -92, 92, "ToteFrontWall")
    b.box(d, pl, -100, -87, 500, 700, -92, 92, "ToteRearWall")
    for sign, tag in ((1, "R"), (-1, "L")):
        z0, z1 = sorted((sign * 77, sign * 92))
        b.box(d, pl, -100, 176, 500, 700, z0, z1, "ToteSideWall_" + tag)
    b.box(d, pl, -72, 148, 500, 642, -65, 65, "ParcelBody")
    b.box(d, pl, -72, 148, 642, 644, -10, 10, "ParcelTape")
    return b.save_and_close(sw, d, "TransferFork", infos, body_colors={
        "ForkSleeve_L": STEEL, "ForkSleeve_R": STEEL, "ForkCrossbar": STEEL,
        "ForkTine": SILVER, "ForkLip": SILVER,
        "ToteBottom": BLUE, "ToteFrontWall": BLUE, "ToteRearWall": BLUE, "ToteSideWall": BLUE,
        "ParcelBody": BROWN, "ParcelTape": TAPE})


NEW_BUILDERS = {
    "ToteFrame": build_tote_frame, "ToteWheel": build_tote_wheel, "MastFrame": build_mast_frame,
    "LiftCarriage": build_lift_carriage, "TransferFork": build_transfer_fork,
}
REUSED = ["PowerPack", "ComputeBoard", "LiDAR", "Accent"]


def centers_from(infos):
    out = {}
    for e in infos:
        bb = e["bbox_mm_xyz"]
        out[e["name"]] = [round((bb[0] + bb[3]) / 2.0, 2), round((bb[1] + bb[4]) / 2.0, 2),
                          round((bb[2] + bb[5]) / 2.0, 2)]
    return out


def build_parts(sw):
    PARTS.mkdir(parents=True, exist_ok=True)
    infos = []
    for name in ("ToteFrame", "ToteWheel", "MastFrame", "LiftCarriage", "TransferFork"):
        NEW_BUILDERS[name](sw, infos)
    # 复用A03已建的电池舱、计算板、LiDAR与灯/急停点缀，复制到本变体目录保证自包含。
    old_inv = {e["name"]: e for e in json.loads((A03_OUT / "parts_inventory.json").read_text(encoding="utf-8"))}
    for name in REUSED:
        src = A03_OUT / "parts" / (name + ".SLDPRT")
        dst = PARTS / (name + ".SLDPRT")
        shutil.copy2(src, dst)
        e = dict(old_inv[name]); e["path"] = str(dst); e["bytes"] = dst.stat().st_size
        infos.append(e)
    (OUT / "parts_inventory.json").write_text(json.dumps(infos, ensure_ascii=False, indent=2), encoding="utf-8")
    (OUT / "part_centers.json").write_text(json.dumps(centers_from(infos), ensure_ascii=False, indent=2), encoding="utf-8")
    return infos


def build_assembly(sw):
    if not (OUT / "parts_inventory.json").exists():
        raise RuntimeError("先运行 --parts-only 或完整建模")
    infos = json.loads((OUT / "parts_inventory.json").read_text(encoding="utf-8"))
    centers = centers_from(infos)
    inv_by = {e["name"]: e for e in infos}
    try:
        b.call(sw, "CloseDoc", ASM_FILE.name)
    except Exception:
        pass
    asm = b.call(sw, "NewDocument", b.TPL_ASM, 0, 0, 0)
    if asm is None:
        raise RuntimeError("新建变体装配失败")
    asm.ClearSelection2(True)
    comps = {}

    def add(name, key, fixed=False, keep_doc=True):
        cx, cy, cz = centers[name]
        c = b._add_component(sw, asm, PARTS / (name + ".SLDPRT"), cx * mm, cy * mm, cz * mm)
        if c is None:
            raise RuntimeError("装配添加失败: " + name)
        comps[key] = c
        if fixed:
            b._fix(asm, c)
        print("  +", key, "->", b.call(c, "Name2"), "fixed=", fixed, flush=True)
        if not keep_doc:
            try:
                b.call(sw, "CloseDoc", name + ".SLDPRT")
            except Exception as exc:
                print("  close doc warning:", name, exc, flush=True)
        return c

    add("ToteFrame", "ToteFrame", True, False)
    add("PowerPack", "PowerPack", True, False)
    add("ComputeBoard", "ComputeBoard", True, False)
    add("LiDAR", "LiDAR", True, False)
    add("Accent", "Accent", True, False)
    add("MastFrame", "MastFrame", True, True)

    wbb = inv_by["ToteWheel"]["bbox_mm_xyz"]
    wc = [(wbb[0] + wbb[3]) / 2.0, (wbb[1] + wbb[4]) / 2.0, (wbb[2] + wbb[5]) / 2.0]
    wy_axis = -wbb[1]
    for i, (x, z) in enumerate(b.WHEEL_POS_XZ, 1):
        px, py, pz = x + wc[0], wy_axis + wc[1], z + wc[2]
        c = b._add_component(sw, asm, PARTS / "ToteWheel.SLDPRT", px * mm, py * mm, pz * mm)
        if c is None:
            raise RuntimeError("ToteWheel 添加失败")
        comps["ToteWheel_%d" % i] = c; b._fix(asm, c)
        print("  + wheel", i, "->", b.call(c, "Name2"), flush=True)
    try:
        b.call(sw, "CloseDoc", "ToteWheel.SLDPRT")
    except Exception:
        pass
    add("LiftCarriage", "LiftCarriage", False, True)
    add("TransferFork", "TransferFork", False, True)

    mates = []
    # 升降托台：右侧导柱r14/滑套r24同心；立柱面(-150)与托台后挡板面(-120)平行抗转，
    # 只留沿Y的1个移动自由度。左侧不同半径的副导柱只作视觉冗余，不重复加配合。
    fa = b.pick_cyl_face(sw, comps["MastFrame"], "MastFrame.SLDPRT", 0.014, 1)
    fb = b.pick_cyl_face(sw, comps["LiftCarriage"], "LiftCarriage.SLDPRT", 0.024, 1)
    mates.append(("Carriage_Lift_Concentric", b.add_mate(asm, "concentric", fa, fb, "Carriage_Lift_Concentric")))
    fa = b.pick_plane_face(sw, comps["MastFrame"], "MastFrame.SLDPRT", 0, +1, -150.0)
    fb = b.pick_plane_face(sw, comps["LiftCarriage"], "LiftCarriage.SLDPRT", 0, +1, -120.0)
    mates.append(("Carriage_Lift_AntiRotation", b.add_mate(asm, "parallel", fa, fb, "Carriage_Lift_AntiRotation")))
    # 伸缩货叉：右导轨r9/右滑套r15同心；托板顶面(y462)与货叉横梁顶面(y494)平行抗转，
    # 只留沿X的1个移动自由度。
    fa = b.pick_cyl_face(sw, comps["LiftCarriage"], "LiftCarriage.SLDPRT", 0.009, 0)
    fb = b.pick_cyl_face(sw, comps["TransferFork"], "TransferFork.SLDPRT", 0.015, 0)
    mates.append(("Fork_Extend_Concentric", b.add_mate(asm, "concentric", fa, fb, "Fork_Extend_Concentric")))
    fa = b.pick_plane_face(sw, comps["LiftCarriage"], "LiftCarriage.SLDPRT", 1, +1, CARRIAGE_DECK_TOP_Y)
    fb = b.pick_plane_face(sw, comps["TransferFork"], "TransferFork.SLDPRT", 1, +1, 494.0)
    mates.append(("Fork_Extend_AntiRotation", b.add_mate(asm, "parallel", fa, fb, "Fork_Extend_AntiRotation")))
    print("  + mates:", [m[0] for m in mates], flush=True)
    asm.ClearSelection2(True)
    try:
        b._rebuild(asm)
    except Exception as exc:
        print("  rebuild warning:", exc, flush=True)
    inv = []
    for key, c in comps.items():
        row = {"key": key}
        try: row["component_name"] = b.call(c, "Name2")
        except Exception: pass
        try: row["isFixed"] = bool(b.call(c, "IsFixed"))
        except Exception: pass
        row["box_mm"] = b.read_comp_box(c)
        inv.append(row)
    rc = b.call(asm, "SaveAs3", str(ASM_FILE), b.SW_SAVEAS_CURRENT, b.SW_SAVEAS_SILENT)
    print("Assembly saved:", ASM_FILE.exists(), ASM_FILE, "rc", rc, flush=True)
    # 中性STEP也作为标准构建产物导出，保证仅按复现命令即可得到清单中的STEP。
    try:
        step_path = OUT / "AGV_Cainiao_Tote.step"
        step_rc = b.call(asm, "SaveAs3", str(step_path), 0, 1)
        print("STEP saved:", step_path.exists(), step_path, "rc", step_rc, flush=True)
    except Exception as exc:
        print("STEP export warning:", exc, flush=True)
    (OUT / "assembly_inventory.json").write_text(json.dumps(inv, ensure_ascii=False, indent=2), encoding="utf-8")
    (OUT / "mate_summary.json").write_text(json.dumps([{"name": n, "type": str(m)} for n, m in mates], ensure_ascii=False, indent=2), encoding="utf-8")
    return asm


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--parts-only", action="store_true")
    ap.add_argument("--assembly-only", action="store_true")
    args = ap.parse_args()
    t0 = time.time(); OUT.mkdir(parents=True, exist_ok=True)
    sw = b.connect(True)
    print("SolidWorks", b.call(sw, "RevisionNumber"), flush=True)
    if args.assembly_only:
        build_assembly(sw)
    else:
        build_parts(sw)
        if not args.parts_only:
            build_assembly(sw)
    print("tote model done in %.1fs" % (time.time() - t0), flush=True)


if __name__ == "__main__":
    main()
