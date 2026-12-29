# -*- coding: utf-8 -*-
"""AGV-A03-R 重载关节臂抓取式移动机器人（按用户蓝图重做，替代不合格的旧A03-H）。

特征：大直径花纹宽胎四轮 + 宽低底盘；粗壮大圆筒关节两段臂；腕部方形相机头；
下挂细长两指长爪，抓260×220×160 mm大货箱；关节臂从收拢位展开到腕轴(600,2250) mm，
机器人最高约2345 mm；保留车头相机+LiDAR与腕部双目/IR相机。
输出：outputs/solidworks_ref/
"""
from __future__ import annotations
import json, math, sys, time
from pathlib import Path
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))
import build_solidworks_model as a

OUT = ROOT / "outputs" / "solidworks_ref"
PARTS = OUT / "parts"
ASM_FILE = OUT / "AGV_Cainiao_A03R.SLDASM"
mm = a.mm

S = (100.0, 650.0)
L1, L2 = 950.0, 850.0
STOW = (140.0, 45.0, -90.0)
E = (S[0] + L1 * math.cos(math.radians(STOW[0])), S[1] + L1 * math.sin(math.radians(STOW[0])))
W = (E[0] + L2 * math.cos(math.radians(STOW[1])), E[1] + L2 * math.sin(math.radians(STOW[1])))
WX, WY = W
JAW_OPEN_INNER = 190.0
JAW_STROKE = 80.0
CARGO_X0 = WX - 85.0     # center W.x+45, length260
CARGO_X1 = WX + 175.0
CARGO_Y0 = WY - 410.0    # height160
CARGO_Y1 = WY - 250.0
CARGO_Z = 110.0          # width220
WHEEL_POS = [(-350.0, -405.0), (-350.0, 405.0), (350.0, -405.0), (350.0, 405.0)]  # x,z
WHEEL_CENTER_Y = 230.0
WHEEL_RADIUS = 230.0


def build_heavy_chassis(sw, infos):
    print("Building HeavyChassis ...", flush=True)
    d = a.new_part(sw); pl = a.find_planes(d)
    a.rounded_prism_y(d, pl, -520, 520, -355, 355, 78, 170, 440, "Hull")
    a.rounded_prism_y(d, pl, -455, 455, -300, 300, 55, 138, 186, "Belly")
    a.rounded_prism_y(d, pl, -480, 480, -322, 322, 70, 440, 472, "TopDeck")
    # 侧面装甲/脚踏板与橙色腰线
    for sign, tag in ((1, "R"), (-1, "L")):
        z0, z1 = sorted((sign * 338, sign * 374))
        a.box(d, pl, -405, 405, 305, 430, z0, z1, "SidePod_" + tag)
        z0, z1 = sorted((sign * 372, sign * 378))
        a.box(d, pl, -280, 280, 352, 368, z0, z1, "SideStripe_" + tag)
        # 前照灯：银色灯圈 + 暖白灯芯
        a.cyl_x(d, pl, 372, sign * 250, 34, 539, 548, "HeadLampRing_" + tag)
        a.cyl_x(d, pl, 372, sign * 250, 25, 545, 552, "HeadLamp_" + tag)
    # 前后防撞梁
    a.rounded_prism_y(d, pl, 470, 548, -330, 330, 34, 250, 420, "FrontBumper")
    a.rounded_prism_y(d, pl, -548, -470, -330, 330, 34, 250, 420, "RearBumper")
    a.box(d, pl, 546, 553, 316, 340, -190, 190, "FrontStripe")
    a.box(d, pl, -553, -546, 316, 340, -190, 190, "RearStripe")
    # 甲板盖板
    a.rounded_prism_y(d, pl, -382, -78, -222, 122, 26, 472, 490, "RearDeckPlate")
    a.box(d, pl, 260, 430, 472, 485, -242, 242, "FrontDeckPlate")
    # 甲板螺栓
    for k, (x, z) in enumerate(((-450, -290), (-450, 290), (450, -290), (450, 290), (-120, -290), (260, -290), (-120, 290), (260, 290)), 1):
        a.cyl_y(d, pl, x, z, 9, 470, 478, "DeckBolt_%02d" % k)
    return a.save_and_close(sw, d, "HeavyChassis", infos, body_colors={
        "Hull": "#222C36", "Belly": "#12181E", "TopDeck": "#2B3743", "SidePod": "#1E2630",
        "SideStripe": a.ORANGE, "FrontBumper": "#202A34", "RearBumper": "#202A34",
        "FrontStripe": a.ORANGE, "RearStripe": a.ORANGE, "HeadLampRing": a.SILVER,
        "HeadLamp": "#FFF2C8", "RearDeckPlate": "#34414D", "FrontDeckPlate": "#2B3743",
        "DeckBolt": a.SILVER})


def build_rugged_wheel(sw, infos):
    print("Building RuggedWheel ...", flush=True)
    d = a.new_part(sw); pl = a.find_planes(d)
    # 轮胎本体与深花纹块；中心在原点，绕Z轴
    a.cyl_z(d, pl, 0, 0, 195, -80, 80, "TireCore")
    for k in range(20):
        ang = k * 18.0
        rr = math.radians(ang)
        cx, cy = 207.0 * math.cos(rr), 207.0 * math.sin(rr)
        poly = a.rounded_rect_xy(cx, cy, 46, 58, ang, 8)
        a.poly_prism_z(d, pl, poly, -66, 66, "TreadBlock_%02d" % (k + 1))
    # 轮辋/辐条/轮毂
    a.cyl_z(d, pl, 0, 0, 132, -84, 84, "RimOuter")
    a.cyl_z(d, pl, 0, 0, 115, -86, 86, "RimRecess")
    for k in range(10):
        ang = math.radians(k * 36.0)
        p0 = (22 * math.cos(ang), 22 * math.sin(34 if False else ang))
        p1 = (122 * math.cos(ang), 122 * math.sin(ang))
        a.poly_prism_z(d, pl, a.link_bar_xy(p0, p1, 18), -88, 88, "Spoke_%02d" % (k + 1))
    a.cyl_z(d, pl, 0, 0, 52, -93, 93, "HubBody")
    a.cyl_z(d, pl, 0, 0, 30, -96, 96, "HubCap")
    return a.save_and_close(sw, d, "RuggedWheel", infos, body_colors={
        "TireCore": "#11161B", "TreadBlock": "#1B232B", "RimOuter": "#8D99A6",
        "RimRecess": "#2A343E", "Spoke": "#BEC8D2", "HubBody": "#596673", "HubCap": a.ORANGE})


def build_sensor_pack(sw, infos):
    print("Building SensorPack ...", flush=True)
    d = a.new_part(sw); pl = a.find_planes(d)
    # 开放式计算板（后甲板）
    a.rounded_prism_y(d, pl, -360, -140, -260, -60, 12, 478, 484, "PCB")
    a.box(d, pl, -338, -312, 484, 488, -230, -170, "MCU")
    a.rounded_prism_y(d, pl, -303, -254, -178, -118, 8, 484, 488, "HeatsinkBase")
    for k, zz in enumerate([-168 + 13 * i for i in range(8)], 1):
        a.box(d, pl, -300, -258, 488, 503, zz - 4.5, zz + 4.5, "Fin_%02d" % k)
    for k, (x0, x1, z0, z1, nm) in enumerate(((-356, -344, -244, -212, "PortA"), (-356, -344, -200, -168, "PortB"), (-356, -344, -150, -118, "PortC")), 1):
        a.box(d, pl, x0, x1, 484, 494, z0, z1, "Connector_" + nm)
    # 前向双目/RGB-D相机（前甲板）
    ped = [(y, z) for y, z in []]  # unused
    a.box(d, pl, 380, 452, 470, 488, 58, 202, "CameraBase")
    a.box(d, pl, 392, 455, 488, 540, 48, 212, "CameraPod")
    for zz, tag in ((93, "L"), (167, "R")):
        a.cyl_x(d, pl, 513, zz, 22, 455, 462, "FrontLensRing_" + tag)
        a.cyl_x(d, pl, 513, zz, 14.5, 459, 465, "FrontLensGlass_" + tag)
    a.cyl_x(d, pl, 513, 130, 11, 455, 461, "FrontIRRing")
    a.cyl_x(d, pl, 513, 130, 7, 459, 464, "FrontIRLens")
    a.cyl_x(d, pl, 495, 198, 3.2, 455, 458, "FrontLED")
    a.box(d, pl, 455, 462, 532, 538, 70, 190, "CameraVisor")
    # LiDAR（前甲板左侧）
    a.cyl_y(d, pl, 380, -230, 52, 470, 505, "LidarBase")
    a.cyl_y(d, pl, 380, -230, 42, 505, 548, "LidarBody")
    a.cyl_y(d, pl, 380, -230, 33, 548, 556, "LidarWindow")
    return a.save_and_close(sw, d, "SensorPack", infos, body_colors={
        "PCB": "#123C33", "MCU": "#11161B", "HeatsinkBase": "#4B5966", "Fin": "#A6B2BE",
        "Connector": "#C4CED8", "CameraBase": "#2A3540", "CameraPod": "#222C36",
        "FrontLensRing": "#9AA6B3", "FrontLensGlass": "#12324D", "FrontIRRing": "#596774",
        "FrontIRLens": "#24527A", "FrontLED": a.GREEN, "CameraVisor": a.ORANGE,
        "LidarBase": "#2B3743", "LidarBody": "#222C36", "LidarWindow": a.GLASS})


def build_turret_base(sw, infos):
    print("Building TurretBase ...", flush=True)
    d = a.new_part(sw); pl = a.find_planes(d)
    # 大回转台底座与粗立柱
    a.cyl_y(d, pl, S[0], 0, 190, 440, 530, "Turntable")
    a.cyl_y(d, pl, S[0], 0, 166, 530, 548, "TurntableTop")
    a.cyl_y(d, pl, S[0], 0, 128, 548, 652, "Pedestal")
    # 肩轴与两侧大法兰
    a.cyl_z(d, pl, S[0], S[1], 70, -155, 155, "ShoulderAxle")
    for sign, tag in ((1, "R"), (-1, "L")):
        z0, z1 = sorted((sign * 125, sign * 145))
        a.cyl_z(d, pl, S[0], S[1], 160, z0, z1, "ShoulderFlange_" + tag)
        for k in range(6):
            ang = math.radians(k * 60 + 30)
            a.cyl_z(d, pl, S[0] + 138 * math.cos(ang), S[1] + 138 * math.sin(ang), 9, z0 if sign > 0 else z0 - 4, z1 + (4 if sign > 0 else 0), "FlangeBolt_%s_%d" % (tag, k + 1))
    # 底座螺栓
    for k in range(10):
        ang = math.radians(k * 36 + 18)
        a.cyl_y(d, pl, S[0] + 175 * math.cos(ang), 175 * math.sin(ang), 8, 440, 448, "TurretBolt_%02d" % (k + 1))
    return a.save_and_close(sw, d, "TurretBase", infos, body_colors={
        "Turntable": "#1E2630", "TurntableTop": a.ORANGE, "Pedestal": "#222C36",
        "ShoulderAxle": a.SILVER, "ShoulderFlange": a.ORANGE_DARK, "FlangeBolt": a.SILVER,
        "TurretBolt": a.SILVER})


def _arm_band(cx, cy, angle_deg, length=70.0, width=165.0, radius=26.0):
    return a.rounded_rect_xy(cx, cy, length, width, angle_deg, radius)


def build_upper_arm(sw, infos):
    print("Building UpperArm (950 mm thick arm) ...", flush=True)
    d = a.new_part(sw); pl = a.find_planes(d)
    ang = math.degrees(math.atan2(E[1] - S[1], E[0] - S[0]))
    a.cyl_z(d, pl, S[0], S[1], 150, -125, 125, "ShoulderHub")
    for sign, tag in ((1, "R"), (-1, "L")):
        z0, z1 = sorted((sign * 105, sign * 125))
        a.cyl_z(d, pl, S[0], S[1], 156, z0, z1, "ShoulderRing_" + tag)
    a.poly_prism_z(d, pl, a.link_bar_xy(S, E, 150), -72, 72, "ArmBeam")
    for k, t in enumerate((0.18, 0.82), 1):
        cx, cy = S[0] + (E[0] - S[0]) * t, S[1] + (E[1] - S[1]) * t
        a.poly_prism_z(d, pl, _arm_band(cx, cy, ang), -81, 81, "ArmBand_%02d" % k)
    # 橙色纵向装饰细条（两侧）
    for sign, tag in ((1, "R"), (-1, "L")):
        z0, z1 = sorted((sign * 72, sign * 77))
        poly = a.link_bar_xy((S[0] + (E[0]-S[0])*0.25, S[1] + (E[1]-S[1])*0.25),
                             (S[0] + (E[0]-S[0])*0.75, S[1] + (E[1]-S[1])*0.75), 20)
        a.poly_prism_z(d, pl, poly, z0, z1, "ArmStripe_" + tag)
    a.cyl_z(d, pl, E[0], E[1], 55, -125, 125, "ElbowAxle")
    for sign, tag in ((1, "R"), (-1, "L")):
        z0, z1 = sorted((sign * 110, sign * 128))
        a.cyl_z(d, pl, E[0], E[1], 140, z0, z1, "ElbowFlange_" + tag)
    return a.save_and_close(sw, d, "UpperArm", infos, body_colors={
        "ShoulderHub": "#161D24", "ShoulderRing": a.ORANGE, "ArmBeam": "#202A34",
        "ArmBand": a.SILVER, "ArmStripe": a.ORANGE, "ElbowAxle": a.SILVER,
        "ElbowFlange": a.ORANGE_DARK})


def build_forearm(sw, infos):
    print("Building Forearm (850 mm thick arm) ...", flush=True)
    d = a.new_part(sw); pl = a.find_planes(d)
    ang = math.degrees(math.atan2(W[1] - E[1], W[0] - E[0]))
    a.cyl_z(d, pl, E[0], E[1], 130, -110, 110, "ElbowHub")
    for sign, tag in ((1, "R"), (-1, "L")):
        z0, z1 = sorted((sign * 94, sign * 110))
        a.cyl_z(d, pl, E[0], E[1], 135, z0, z1, "ElbowRing_" + tag)
    a.poly_prism_z(d, pl, a.link_bar_xy(E, W, 125), -58, 58, "ForeBeam")
    for k, t in enumerate((0.20, 0.80), 1):
        cx, cy = E[0] + (W[0] - E[0]) * t, E[1] + (W[1] - E[1]) * t
        a.poly_prism_z(d, pl, _arm_band(cx, cy, ang, 64, 138, 24), -68, 68, "ForeBand_%02d" % k)
    for sign, tag in ((1, "R"), (-1, "L")):
        z0, z1 = sorted((sign * 58, sign * 63))
        poly = a.link_bar_xy((E[0] + (W[0]-E[0])*0.25, E[1] + (W[1]-E[1])*0.25),
                             (E[0] + (W[0]-E[0])*0.75, E[1] + (W[1]-E[1])*0.75), 18)
        a.poly_prism_z(d, pl, poly, z0, z1, "ForeStripe_" + tag)
    a.cyl_z(d, pl, W[0], W[1], 50, -105, 105, "WristAxle")
    for sign, tag in ((1, "R"), (-1, "L")):
        z0, z1 = sorted((sign * 90, sign * 108))
        a.cyl_z(d, pl, W[0], W[1], 105, z0, z1, "WristFlange_" + tag)
    return a.save_and_close(sw, d, "Forearm", infos, body_colors={
        "ElbowHub": "#161D24", "ElbowRing": a.ORANGE, "ForeBeam": "#202A34",
        "ForeBand": a.SILVER, "ForeStripe": a.ORANGE, "WristAxle": a.SILVER,
        "WristFlange": a.ORANGE_DARK})


def build_wrist_camera_head(sw, infos):
    print("Building WristCameraHead (camera head + jaw rail) ...", flush=True)
    d = a.new_part(sw); pl = a.find_planes(d)
    cy = WY - 145.0
    a.cyl_z(d, pl, WX, WY, 95, -90, 90, "WristHub")
    for sign, tag in ((1, "R"), (-1, "L")):
        z0, z1 = sorted((sign * 78, sign * 90))
        a.cyl_z(d, pl, WX, WY, 99, z0, z1, "WristRing_" + tag)
    # 方形相机头，圆角截面在YZ，沿X
    head = [(cy + vy, vz) for vz, vy in a.rounded_rect_local(180, 120, 18)]
    a.poly_prism_x(d, pl, head, WX - 60, WX + 150, "CameraHead")
    # 头顶橙色识别条
    a.box(d, pl, WX + 144, WX + 152, WY - 100, WY - 88, -72, 72, "HeadAccent")
    # 前向双目 + 中间IR + 状态灯，光轴+X
    for zz, tag in ((-48, "L"), (48, "R")):
        a.cyl_x(d, pl, cy, zz, 26, WX + 150, WX + 158, "HeadLensRing_" + tag)
        a.cyl_x(d, pl, cy, zz, 18, WX + 154, WX + 160, "HeadLensGlass_" + tag)
    a.cyl_x(d, pl, cy, 0, 12, WX + 150, WX + 156.5, "HeadIRRing")
    a.cyl_x(d, pl, cy, 0, 8, WX + 154, WX + 159.5, "HeadIRLens")
    a.cyl_x(d, pl, WY - 180, 70, 3.0, WX + 150, WX + 153, "HeadLED")
    # 下挂过渡块与Z向长导轨
    a.box(d, pl, WX + 15, WX + 75, WY - 232, WY - 200, -45, 45, "Hanger")
    a.cyl_z(d, pl, WX + 45, WY - 228, 6.0, -235, 235, "JawGuideRail")
    for sign, tag in ((1, "R"), (-1, "L")):
        z0, z1 = sorted((sign * 235, sign * 247))
        a.cyl_z(d, pl, WX + 45, WY - 228, 11, z0, z1, "JawRailStop_" + tag)
    return a.save_and_close(sw, d, "WristCameraHead", infos, body_colors={
        "WristHub": "#1B242D", "WristRing": a.ORANGE, "CameraHead": "#222C36",
        "HeadAccent": a.ORANGE, "HeadLensRing": "#9AA6B3", "HeadLensGlass": "#12324D",
        "HeadIRRing": "#596774", "HeadIRLens": "#24527A", "HeadLED": a.GREEN,
        "Hanger": "#2A3540", "JawGuideRail": a.SILVER, "JawRailStop": a.ORANGE})


def _build_long_finger(sw, infos, tag, sign):
    name = "LongFinger_" + tag
    print("Building %s (255 mm slim tapered finger)..." % name, flush=True)
    d = a.new_part(sw); pl = a.find_planes(d)
    cx = WX + 45.0; top = WY - 215.0
    outline = [(cx - 32, top), (cx + 32, top), (cx + 38, top - 80), (cx + 26, top - 215),
               (cx + 10, top - 255), (cx - 10, top - 255), (cx - 26, top - 215), (cx - 38, top - 80)]
    z0, z1 = sorted((sign * 195, sign * 219))
    a.poly_prism_z(d, pl, outline, z0, z1, "FingerBody")
    z0, z1 = sorted((sign * 190, sign * 195))
    py0, py1 = sorted((top - 45, top - 230))
    a.box(d, pl, cx - 25, cx + 25, py0, py1, z0, z1, "FingerPad")
    z0, z1 = sorted((sign * 195, sign * 219))
    a.cyl_z(d, pl, cx, WY - 228, 14.0, z0, z1, "FingerSlider")
    return a.save_and_close(sw, d, name, infos, body_colors={
        "FingerBody": "#1A222B", "FingerPad": a.ORANGE, "FingerSlider": "#596774"})


def build_finger_r(sw, infos):
    return _build_long_finger(sw, infos, "R", 1)


def build_finger_l(sw, infos):
    return _build_long_finger(sw, infos, "L", -1)


def build_big_parcel(sw, infos):
    print("Building BigParcel (260x220x160 mm)...", flush=True)
    d = a.new_part(sw); pl = a.find_planes(d)
    a.box(d, pl, CARGO_X0, CARGO_X1, CARGO_Y0, CARGO_Y1, -CARGO_Z, CARGO_Z, "CartonBody")
    cx = WX + 45.0
    a.box(d, pl, cx - 20, cx + 20, CARGO_Y1, CARGO_Y1 + 1.0, -CARGO_Z, CARGO_Z, "CartonTape")
    a.box(d, pl, cx + 55, cx + 110, CARGO_Y1, CARGO_Y1 + 0.8, -55, 55, "CartonLabel")
    return a.save_and_close(sw, d, "BigParcel", infos, body_colors={
        "CartonBody": "#B9895F", "CartonTape": "#E4C79F", "CartonLabel": "#F2EEE4"})


def build_all_parts(sw):
    OUT.mkdir(parents=True, exist_ok=True); PARTS.mkdir(parents=True, exist_ok=True)
    a.OUT = OUT; a.PARTS = PARTS; a.ASM_FILE = ASM_FILE
    a.PART_COLORS.update({"HeavyChassis": "#222C36", "RuggedWheel": "#11161B", "SensorPack": "#222C36",
                          "TurretBase": "#1E2630", "WristCameraHead": "#1B242D", "LongFinger_R": "#1A222B",
                          "LongFinger_L": "#1A222B", "BigParcel": "#B9895F"})
    infos = []
    build_heavy_chassis(sw, infos)
    build_rugged_wheel(sw, infos)
    build_sensor_pack(sw, infos)
    build_turret_base(sw, infos)
    build_upper_arm(sw, infos)
    build_forearm(sw, infos)
    build_wrist_camera_head(sw, infos)
    build_finger_r(sw, infos); build_finger_l(sw, infos)
    build_big_parcel(sw, infos)
    (OUT / "parts_inventory.json").write_text(json.dumps(infos, ensure_ascii=False, indent=2), encoding="utf-8")
    centers = {}
    for e in infos:
        bb = e["bbox_mm_xyz"]; centers[e["name"]] = [round((bb[0]+bb[3])/2, 3), round((bb[1]+bb[4])/2, 3), round((bb[2]+bb[5])/2, 3)]
    (OUT / "part_centers.json").write_text(json.dumps(centers, ensure_ascii=False, indent=2), encoding="utf-8")
    return infos, centers


def build_assembly(sw, infos, centers):
    try: a.call(sw, "CloseDoc", ASM_FILE.name)
    except Exception: pass
    asm = a.call(sw, "NewDocument", a.TPL_ASM, 0, 0, 0)
    if asm is None: raise RuntimeError("新建A03-R总装失败")
    asm.ClearSelection2(True); comps = {}
    def add(name, key=None, fixed=True, keep=False, pos=None):
        key = key or name; cx, cy, cz = pos if pos else centers[name]
        c = a._add_component(sw, asm, PARTS / (name + ".SLDPRT"), cx * mm, cy * mm, cz * mm)
        if c is None: raise RuntimeError("装配添加失败: " + name)
        comps[key] = c
        if fixed: a._fix(asm, c)
        print("  +", key, "fixed", fixed, "->", c.Name2, flush=True)
        if not keep:
            try: a.call(sw, "CloseDoc", name + ".SLDPRT")
            except Exception: pass
        return c
    add("HeavyChassis", fixed=True); add("SensorPack", fixed=True)
    for i, (x, z) in enumerate(WHEEL_POS, 1):
        c = a._add_component(sw, asm, PARTS / "RuggedWheel.SLDPRT", x * mm, WHEEL_CENTER_Y * mm, z * mm)
        if c is None: raise RuntimeError("轮组添加失败")
        comps["RuggedWheel_%d" % i] = c; a._fix(asm, c); print("  + wheel", i, flush=True)
    try: a.call(sw, "CloseDoc", "RuggedWheel.SLDPRT")
    except Exception: pass
    add("TurretBase", fixed=True, keep=True)
    add("UpperArm", fixed=False, keep=True)
    add("Forearm", fixed=False, keep=True)
    add("WristCameraHead", fixed=False, keep=True)
    add("LongFinger_R", fixed=False, keep=True)
    add("LongFinger_L", fixed=False, keep=True)
    add("BigParcel", fixed=False, keep=False)
    a._activate(sw, asm)
    for needed in ("TurretBase.SLDPRT", "UpperArm.SLDPRT", "Forearm.SLDPRT", "WristCameraHead.SLDPRT", "LongFinger_R.SLDPRT", "LongFinger_L.SLDPRT"):
        a._ensure_part_doc(sw, asm, needed)
    mates = []
    # 肩关节
    fa = a.pick_cyl_face(sw, comps["TurretBase"], "TurretBase.SLDPRT", 0.070, 2)
    fb = a.pick_cyl_face(sw, comps["UpperArm"], "UpperArm.SLDPRT", 0.150, 2)
    mates.append(("J2_Shoulder_Cylindrical", a.add_mate(asm, "concentric", fa, fb, "J2_Shoulder_Cylindrical")))
    fa = a.pick_plane_face(sw, comps["TurretBase"], "TurretBase.SLDPRT", 2, -1, 125.0)
    fb = a.pick_plane_face(sw, comps["UpperArm"], "UpperArm.SLDPRT", 2, +1, 125.0)
    mates.append(("J2_Shoulder_Axial", a.add_mate(asm, "coincident", fa, fb, "J2_Shoulder_Axial")))
    # 肘关节
    fa = a.pick_cyl_face(sw, comps["UpperArm"], "UpperArm.SLDPRT", 0.055, 2)
    fb = a.pick_cyl_face(sw, comps["Forearm"], "Forearm.SLDPRT", 0.130, 2)
    mates.append(("J3_Elbow_Cylindrical", a.add_mate(asm, "concentric", fa, fb, "J3_Elbow_Cylindrical")))
    fa = a.pick_plane_face(sw, comps["UpperArm"], "UpperArm.SLDPRT", 2, -1, 110.0)
    fb = a.pick_plane_face(sw, comps["Forearm"], "Forearm.SLDPRT", 2, +1, 110.0)
    mates.append(("J3_Elbow_Axial", a.add_mate(asm, "coincident", fa, fb, "J3_Elbow_Axial")))
    # 腕关节
    fa = a.pick_cyl_face(sw, comps["Forearm"], "Forearm.SLDPRT", 0.050, 2)
    fb = a.pick_cyl_face(sw, comps["WristCameraHead"], "WristCameraHead.SLDPRT", 0.095, 2)
    mates.append(("J4_Wrist_Cylindrical", a.add_mate(asm, "concentric", fa, fb, "J4_Wrist_Cylindrical")))
    fa = a.pick_plane_face(sw, comps["Forearm"], "Forearm.SLDPRT", 2, -1, 90.0)
    fb = a.pick_plane_face(sw, comps["WristCameraHead"], "WristCameraHead.SLDPRT", 2, +1, 90.0)
    mates.append(("J4_Wrist_Axial", a.add_mate(asm, "coincident", fa, fb, "J4_Wrist_Axial")))
    # 长指在相机头下方导轨上滑动
    cx = WX + 45.0
    for jaw in ("LongFinger_R", "LongFinger_L"):
        fa = a.pick_cyl_face(sw, comps["WristCameraHead"], "WristCameraHead.SLDPRT", 0.006, 2)
        fb = a.pick_cyl_face(sw, comps[jaw], jaw + ".SLDPRT", 0.014, 2)
        mates.append((jaw + "_Rail", a.add_mate(asm, "concentric", fa, fb, jaw + "_Rail")))
        fa = a.pick_plane_face(sw, comps["WristCameraHead"], "WristCameraHead.SLDPRT", 0, +1, WX + 150.0)
        fb = a.pick_plane_face(sw, comps[jaw], jaw + ".SLDPRT", 0, +1, cx + 25.0)
        mates.append((jaw + "_AntiRotation", a.add_mate(asm, "parallel", fa, fb, jaw + "_AntiRotation")))
    mates.append(("BigParcel_Held_Kinematic", a.add_lock_mate(asm, comps["WristCameraHead"], comps["BigParcel"], "BigParcel_Held_Kinematic")))
    print("  + mates:", [m[0] for m in mates], flush=True)
    asm.ClearSelection2(True); a._rebuild(asm)
    inventory = []
    for key, c in comps.items():
        e = {"key": key}
        try: e["component_name"] = c.Name2
        except Exception: pass
        try: e["isFixed"] = bool(c.IsFixed)
        except Exception: pass
        e["box_mm"] = a.read_comp_box(c); inventory.append(e)
    rc = a.call(asm, "SaveAs3", str(ASM_FILE), 0, 1)
    print("Assembly saved:", ASM_FILE.exists(), "rc", rc, flush=True)
    (OUT / "assembly_inventory.json").write_text(json.dumps(inventory, ensure_ascii=False, indent=2), encoding="utf-8")
    (OUT / "mate_summary.json").write_text(json.dumps([{"name": n, "type": str(m)} for n, m in mates], ensure_ascii=False, indent=2), encoding="utf-8")
    return asm, comps, inventory, mates


def main():
    t0 = time.time(); sw = a.connect(True); print("SolidWorks", a.call(sw, "RevisionNumber"), flush=True)
    if "--assembly-only" in sys.argv:
        infos = json.loads((OUT / "parts_inventory.json").read_text(encoding="utf-8"))
        centers = json.loads((OUT / "part_centers.json").read_text(encoding="utf-8"))
        a.OUT = OUT; a.PARTS = PARTS; a.ASM_FILE = ASM_FILE
    else:
        infos, centers = build_all_parts(sw)
    print("parts", len(infos), "elapsed", round(time.time()-t0, 1), flush=True)
    asm, comps, inventory, mates = build_assembly(sw, infos, centers)
    print("A03-R done in %.1fs comps=%d mates=%d" % (time.time()-t0, len(inventory), len(mates)), flush=True)
    try:
        step = OUT / "AGV_Cainiao_A03R.step"; src = asm.SaveAs3(str(step), 0, 1)
        print("STEP", step.exists(), step.stat().st_size if step.exists() else None, "rc", src, flush=True)
    except Exception as exc:
        print("STEP export warning", exc, flush=True)


if __name__ == "__main__":
    main()
