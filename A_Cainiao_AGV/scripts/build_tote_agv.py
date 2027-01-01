# -*- coding: utf-8 -*-
"""成员A｜AGV-A04-L 货架分层存取改造（Rev.2，2026-12-31）SolidWorks COM 建模。

改动要点：
- 料箱 Tote、包裹 Parcel 从 TransferFork 拆成独立组件；料箱只座在两条叉齿上，
  前壁由叉唇内侧面 x=208 mm 挡住，无锁止。
- 两级伸缩货叉：一级 ForkStage1 +390 mm，二级 TransferFork +280 mm，总 Fork_X=670 mm。
- 货架 ShelfModule：六层、层板深500 mm、叉槽贯通500 mm；槽中心 z=±80 mm、槽宽34 mm。
- 托台升降范围 -210..+1340 mm；L1落箱需要 -190 mm、叉唇让位位 -204 mm（旧清单的 -180、首版 -200 均不够）。
- 新增朝内载货识别相机（随二级叉）和固定地面下视相机安装位。
- 固定地面下视相机向前伸出；含后侧Accent与相机，静止外廓 -320..+352 = 672 mm，
  宽418 mm，半对角线395.7 mm，仍小于R=2的400 mm。

坐标X向前、Y向上、Z向右，内部m，输出mm。只改A侧文件，输出目录与旧300 mm方案
（outputs/solidworks_tote）分开，避免旧CAD/SLDASM被误认为新方案。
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
import a04_layer_design as d

ROOT = Path(__file__).resolve().parents[1]
A03_OUT = ROOT / "outputs" / "solidworks"
ASSET_SEED = ROOT / "assets" / "a04_reused_modules"
OUT = ROOT / "outputs" / "solidworks_tote_v2"
PARTS = OUT / "parts"
ASM_FILE = OUT / "AGV_Cainiao_Tote_A04L.SLDASM"
STEP_FILE = OUT / "AGV_Cainiao_Tote_A04L.step"
mm = 0.001

MAST_TOP_Y = d.MAST_HEIGHT_MM
MAST_GUIDE_TOP_Y = d.MAST_GUIDE_TOP_Y_MM
CARRIAGE_DECK_TOP_Y = d.CARRIAGE_DECK_TOP_Y_MM
LIFT_MIN_MM = d.LIFT_MIN_MM
LIFT_MAX_MM = d.LIFT_MAX_MM
FORK_STROKE_MM = d.FORK_TOTAL_STROKE_MM
# 兼容旧脚本/绘图中的名称；新值不是旧300 mm方案。
DURATION_S = d.DURATION_S

BLUE = "#1E4F9C"; BLUE_DARK = "#153C76"; BLUE_LIGHT = "#3168B8"
SILVER = "#B8C4D0"; STEEL = "#647586"; DARK = "#1B2631"; GREEN = "#2FD69E"
ORANGE = "#F27A1A"; BROWN = "#B7865D"; TAPE = "#E8D4A8"; WHITE = "#F1F4F7"
GLASS = "#080D13"

b.PART_COLORS.update({
    "ToteFrame": "#1E4F9C", "ToteWheel": "#11161B", "MastFrame": "#9EADBE",
    "LiftCarriage": "#1E4F9C", "ForkStage1": "#8EA4B8", "TransferFork": "#B8C4D0",
    "Tote": "#2D67B2", "Parcel": "#B7865D", "ShelfModule": "#B7C4D2",
})
b.PARTS = PARTS


def build_tote_frame(sw, infos):
    """蓝色低底盘；新增车头固定地面下视相机。"""
    print("Building ToteFrame (blue low chassis + ground down camera)...", flush=True)
    dpart = b.new_part(sw); pl = b.find_planes(dpart)
    b.rounded_prism_y(dpart, pl, -300, 270, -200, 200, 45, 45, 235, "MainDeck")
    b.rounded_prism_y(dpart, pl, -265, 265, -160, 160, 22, 235, 260, "EquipmentMountingDeck")
    for sign, tag in ((1, "R"), (-1, "L")):
        z0, z1 = sorted((sign * 165, sign * 205))
        b.box(dpart, pl, -240, 240, 190, 235, z0, z1, "SideRail_" + tag)
    b.rounded_prism_y(dpart, pl, 267, 318, -180, 180, 24, 125, 238, "FrontBumper")
    b.rounded_prism_y(dpart, pl, -318, -267, -180, 180, 24, 125, 238, "RearBumper")
    b.box(dpart, pl, 242, 292, 218, 240, -160, 160, "FrontCarrierBeam")
    b.box(dpart, pl, -292, -242, 218, 240, -160, 160, "RearCarrierBeam")
    for sign, tag in ((1, "R"), (-1, "L")):
        z0, z1 = sorted((sign * 115, sign * 137))
        b.poly_prism_z(dpart, pl, b.link_bar_xy((245, 236), (297, 213), 24), z0, z1, "FrontBumperStay_" + tag)
        b.poly_prism_z(dpart, pl, b.link_bar_xy((-245, 236), (-297, 213), 24), z0, z1, "RearBumperStay_" + tag)
    bolt_pos = [(-280, 180), (-280, -180), (250, 180), (250, -180), (-130, 185),
                (90, 185), (-130, -185), (90, -185), (-20, 185), (-20, -185)]
    for k, (bx, bz) in enumerate(bolt_pos, 1):
        b.cyl_y(dpart, pl, bx, bz, 4.2, 260, 263, "DeckBolt_%02d" % k)
    for idx, (wx, wz) in enumerate(b.WHEEL_POS_XZ, 1):
        zsign = 1 if wz > 0 else -1
        z0, z1 = sorted((zsign * 119, zsign * 141))
        b.poly_prism_z(dpart, pl, b.link_bar_xy((wx, 235), (wx, b.WHEEL_AXIS_Y), 36), z0, z1,
                       "WheelUpright_%s%d" % ("R" if zsign > 0 else "L", idx))
        pz0, pz1 = sorted((zsign * 92, zsign * 142))
        b.cyl_z(dpart, pl, wx, b.WHEEL_AXIS_Y, 30, pz0, pz1, "HubMotorPod_%s%d" % ("R" if zsign > 0 else "L", idx))
        fz0, fz1 = sorted((zsign * 113, zsign * 147))
        b.cyl_z(dpart, pl, wx, 220, 20, fz0, fz1, "WheelArmPivot_%s%d" % ("R" if zsign > 0 else "L", idx))
    # 固定式地面下视相机：车头前方伸出，中心(338,317,0)，镜头朝-Y。
    b.box(dpart, pl, 296, 318, 225, 315, -18, 18, "DownCameraPost")
    b.box(dpart, pl, 300, 330, 305, 325, -18, 18, "DownCameraArm")
    b.rounded_prism_y(dpart, pl, 326, 352, -22, 22, 6, 300, 334, "DownCameraHousing")
    b.box(dpart, pl, 328, 350, 334, 336, -14, 14, "DownCameraTopTrim")
    b.cyl_y(dpart, pl, 338, 0, 12, 292, 300, "DownCameraLensRing")
    b.cyl_y(dpart, pl, 338, 0, 8, 290, 300, "DownCameraLensGlass")
    return b.save_and_close(sw, dpart, "ToteFrame", infos, body_colors={
        "MainDeck": BLUE, "EquipmentMountingDeck": BLUE_DARK, "SideRail": BLUE_DARK,
        "FrontBumper": BLUE, "RearBumper": BLUE, "FrontCarrierBeam": BLUE_DARK,
        "RearCarrierBeam": BLUE_DARK, "FrontBumperStay": SILVER, "RearBumperStay": SILVER,
        "DeckBolt": SILVER, "WheelUpright": BLUE_DARK, "HubMotorPod": STEEL,
        "WheelArmPivot": DARK, "DownCameraPost": DARK, "DownCameraArm": DARK,
        "DownCameraHousing": "#222C36", "DownCameraTopTrim": ORANGE,
        "DownCameraLensRing": "#9AA6B3", "DownCameraLensGlass": "#12324D"})


def build_tote_wheel(sw, infos):
    """与A03同尺寸的麦克纳姆轮，蓝色轮毂盖。"""
    print("Building ToteWheel...", flush=True)
    dpart = b.new_part(sw); pl = b.find_planes(dpart)
    b.cyl_z(dpart, pl, 0, 0, 55, -25, 25, "TireBody")
    b.cyl_z(dpart, pl, 0, 0, 30, -31, 31, "HubBody")
    for k in range(10):
        phi = k * 36.0; rr = math.radians(phi)
        cx, cy = 41.5 * math.cos(rr), 41.5 * math.sin(rr)
        poly = b.rounded_rect_xy(cx, cy, 46, 16, phi + 45.0, 7)
        b.poly_prism_z(dpart, pl, poly, -28, 28, "Roller_%02d" % (k + 1))
    b.cyl_z(dpart, pl, 0, 0, 15, -34, 34, "HubCap")
    return b.save_and_close(sw, dpart, "ToteWheel", infos, body_colors={
        "TireBody": "#11161B", "Roller": "#2F3842", "HubBody": "#98A4B1", "HubCap": BLUE_LIGHT})


def build_mast_frame(sw, infos):
    """后置银色双导柱门架，总高2136 mm。"""
    print("Building MastFrame (silver twin guide mast, 2136 mm tall)...", flush=True)
    dpart = b.new_part(sw); pl = b.find_planes(dpart)
    b.rounded_prism_y(dpart, pl, -215, -150, -60, 60, 10, 236, MAST_GUIDE_TOP_Y, "MastSpine")
    b.rounded_prism_y(dpart, pl, -245, -65, -165, 165, 22, 235, 249, "MastBaseFlange")
    b.rounded_prism_y(dpart, pl, -245, -65, -170, 170, 22, 2118, MAST_TOP_Y, "MastTopHead")
    b.cyl_y(dpart, pl, -140, -155, 12, 236, MAST_GUIDE_TOP_Y, "MastGuideRod_L")
    b.cyl_y(dpart, pl, -140, 155, 14, 236, MAST_GUIDE_TOP_Y, "MastGuideRod_R")
    b.box(dpart, pl, -151, -148.5, 270, 360, -46, 46, "MastSafetyLabel")
    b.box(dpart, pl, -151, -148.5, 372, 410, -46, 46, "MastIdLabel")
    return b.save_and_close(sw, dpart, "MastFrame", infos, body_colors={
        "MastSpine": SILVER, "MastBaseFlange": BLUE_DARK, "MastTopHead": BLUE,
        "MastGuideRod_L": "#D9E1EA", "MastGuideRod_R": "#D9E1EA",
        "MastSafetyLabel": "#F2C84B", "MastIdLabel": WHITE})


def build_lift_carriage(sw, infos):
    """蓝色升降托台：固定一级叉导轨、下层/顶部相机及相机支架。"""
    print("Building LiftCarriage (blue lift table with moving QR cameras)...", flush=True)
    dpart = b.new_part(sw); pl = b.find_planes(dpart)
    b.rounded_prism_y(dpart, pl, -150, -120, -130, 130, 14, 462, 760, "CarriageBack")
    b.cyl_y(dpart, pl, -140, -155, 20, 436, 680, "CarriageSleeve_L")
    b.cyl_y(dpart, pl, -140, 155, 24, 436, 680, "CarriageSleeve_R")
    b.rounded_prism_y(dpart, pl, -150, 300, -130, 130, 24, 440, CARRIAGE_DECK_TOP_Y, "CarriageDeck")
    for sign, tag in ((1, "R"), (-1, "L")):
        z0, z1 = sorted((sign * 130, sign * 186))
        b.box(dpart, pl, -170, -112, 440, CARRIAGE_DECK_TOP_Y, z0, z1, "CarriageArm_" + tag)
    # 固定一级叉导轨：y=473,z=±112，x=-150..280。一级叉滑套只在这段导轨上移动390 mm。
    b.cyl_x(dpart, pl, d.FORK_RAIL_Y_MM, -d.FORK_PRIMARY_RAIL_Z_MM, 7, -150, 280, "ForkRail_L")
    b.cyl_x(dpart, pl, d.FORK_RAIL_Y_MM, d.FORK_PRIMARY_RAIL_Z_MM, 9, -150, 280, "ForkRail_R")
    # 相机支架/相机保持旧位置修正。
    b.box(dpart, pl, 180, 207, 455, 466, -165, -125, "CameraMountArm")
    b.box(dpart, pl, 185, 202, 462, 473, -157, -133, "VisionCameraBracket")
    housing_yz = [(486.0 + v, -147.0 + u) for u, v in b.rounded_rect_local(70, 28, 9)]
    b.poly_prism_x(dpart, pl, housing_yz, 176, 206, "VisionCameraHousing")
    glass_yz = [(486.0 + v, -147.0 + u) for u, v in b.rounded_rect_local(60, 19, 7)]
    b.poly_prism_x(dpart, pl, glass_yz, 206, 208.5, "VisionCameraGlass")
    b.box(dpart, pl, 180, 196, 500.2, 501.8, -181, -113, "VisionCameraTopTrim")
    for sign, tag in ((1, "R"), (-1, "L")):
        b.cyl_x(dpart, pl, 486, -147 + sign * 19, 8.0, 207.5, 211.0, "VisionCameraLensRing_" + tag)
        b.cyl_x(dpart, pl, 486, -147 + sign * 19, 5.8, 209.5, 211.0, "VisionCameraLensGlass_" + tag)
    b.cyl_x(dpart, pl, 486, -147, 4.5, 207.5, 211.0, "VisionCameraIRRing")
    b.cyl_x(dpart, pl, 486, -147, 3.0, 209.5, 211.0, "VisionCameraIRLens")
    b.cyl_x(dpart, pl, 495, -175, 1.8, 208.0, 209.5, "VisionCameraStatusLED")
    b.box(dpart, pl, 185, 202, 462, 762, -157, -133, "TopVisionCameraPost")
    top_yz = [(776.0 + v, -147.0 + u) for u, v in b.rounded_rect_local(110, 28, 9)]
    b.poly_prism_x(dpart, pl, top_yz, 176, 206, "TopVisionCameraHousing")
    top_glass_yz = [(776.0 + v, -147.0 + u) for u, v in b.rounded_rect_local(98, 19, 7)]
    b.poly_prism_x(dpart, pl, top_glass_yz, 206, 208.5, "TopVisionCameraGlass")
    b.box(dpart, pl, 180, 196, 790.2, 792.0, -202, -92, "TopVisionCameraTopTrim")
    for sign, tag in ((1, "R"), (-1, "L")):
        b.cyl_x(dpart, pl, 776, -147 + sign * 25, 8.0, 207.5, 211.0, "TopVisionCameraLensRing_" + tag)
        b.cyl_x(dpart, pl, 776, -147 + sign * 25, 5.8, 209.5, 211.0, "TopVisionCameraLensGlass_" + tag)
    b.cyl_x(dpart, pl, 776, -147, 4.5, 207.5, 211.0, "TopVisionCameraIRRing")
    b.cyl_x(dpart, pl, 776, -147, 3.0, 209.5, 211.0, "TopVisionCameraIRLens")
    b.cyl_x(dpart, pl, 785, -175, 1.8, 208.0, 209.5, "TopVisionCameraStatusLED")
    return b.save_and_close(sw, dpart, "LiftCarriage", infos, body_colors={
        "CarriageBack": BLUE, "CarriageSleeve_L": STEEL, "CarriageSleeve_R": STEEL,
        "CarriageDeck": BLUE, "CarriageArm": BLUE_DARK, "ForkRail_L": SILVER,
        "ForkRail_R": SILVER, "VisionCameraBracket": DARK, "VisionCameraHousing": "#222C36",
        "VisionCameraGlass": GLASS, "VisionCameraTopTrim": ORANGE, "VisionCameraLensRing": "#9AA6B3",
        "VisionCameraLensGlass": "#12324D", "VisionCameraIRRing": "#596774",
        "VisionCameraIRLens": "#24527A", "VisionCameraStatusLED": GREEN,
        "CameraMountArm": "#33414E", "TopVisionCameraPost": DARK,
        "TopVisionCameraHousing": "#222C36", "TopVisionCameraGlass": GLASS,
        "TopVisionCameraTopTrim": ORANGE, "TopVisionCameraLensRing": "#9AA6B3",
        "TopVisionCameraLensGlass": "#12324D", "TopVisionCameraIRRing": "#596774",
        "TopVisionCameraIRLens": "#24527A", "TopVisionCameraStatusLED": GREEN})


def build_fork_stage1(sw, infos):
    """一级伸缩叉：外壳包住固定导轨；纵向二导轨支承二级叉。"""
    print("Building ForkStage1 (first telescopic stage, +390 mm)...", flush=True)
    dpart = b.new_part(sw); pl = b.find_planes(dpart)
    # 一级主滑套：与托台固定导轨配合，z=±112。右r15、左r12。
    b.cyl_x(dpart, pl, d.FORK_RAIL_Y_MM, -d.FORK_PRIMARY_RAIL_Z_MM, 12, -145, -115, "Stage1Sleeve_L")
    b.cyl_x(dpart, pl, d.FORK_RAIL_Y_MM, d.FORK_PRIMARY_RAIL_Z_MM, 15, -145, -115, "Stage1Sleeve_R")
    # 横梁在二级叉齿下方：顶面477，齿底面478，留1 mm运动间隙。
    b.box(dpart, pl, -145, -120, 466, 477, -125, 125, "Stage1Crossbar")
    for sign, tag in ((1, "R"), (-1, "L")):
        z0, z1 = sorted((sign * 105, sign * 122))
        b.box(dpart, pl, -120, -40, 460, 472, z0, z1, "Stage1SideBeam_" + tag)
        lz0, lz1 = sorted((sign * 80, sign * 108))
        b.box(dpart, pl, -50, -40, 460, 472, lz0, lz1, "Stage1Lug_" + tag)
    # 二级叉固定导轨 y=463,z=±80；在目标层降低后会穿过贯通槽。
    b.cyl_x(dpart, pl, d.FORK_SECONDARY_RAIL_Y_MM, -d.FORK_SECONDARY_RAIL_Z_MM, 7, -50, 318, "Stage1Rail_L")
    b.cyl_x(dpart, pl, d.FORK_SECONDARY_RAIL_Y_MM, d.FORK_SECONDARY_RAIL_Z_MM, 9, -50, 318, "Stage1Rail_R")
    return b.save_and_close(sw, dpart, "ForkStage1", infos, body_colors={
        "Stage1Sleeve_L": STEEL, "Stage1Sleeve_R": STEEL, "Stage1Crossbar": STEEL,
        "Stage1SideBeam_R": STEEL, "Stage1SideBeam_L": STEEL, "Stage1Lug_R": STEEL,
        "Stage1Lug_L": STEEL, "Stage1Rail_L": SILVER, "Stage1Rail_R": SILVER})


def build_transfer_fork(sw, infos):
    """二级伸缩叉（空叉）。不带料箱/包裹；带朝内载货识别相机。"""
    print("Building TransferFork (second telescopic stage, empty fork, +280 mm)...", flush=True)
    dpart = b.new_part(sw); pl = b.find_planes(dpart)
    # 二级滑套：与一级叉导轨 y=463,z=±80 配合。
    b.cyl_x(dpart, pl, d.FORK_SECONDARY_RAIL_Y_MM, -d.FORK_SECONDARY_RAIL_Z_MM, 12, 0, 30, "Stage2Guide_L")
    b.cyl_x(dpart, pl, d.FORK_SECONDARY_RAIL_Y_MM, d.FORK_SECONDARY_RAIL_Z_MM, 15, 0, 30, "Stage2Guide_R")
    for sign, tag in ((1, "R"), (-1, "L")):
        z0, z1 = sorted((sign * 70, sign * 94))
        b.box(dpart, pl, 0, 30, 463, 486, z0, z1, "Stage2GuideClamp_" + tag)
    # 后横梁、两齿和叉唇。料箱前壁与叉唇内侧面 x=208 接触。
    b.box(dpart, pl, d.FORK_CROSSBAR_BACK_X_MM, d.FORK_CROSSBAR_FRONT_X_MM, 466, 494, -100, 100, "ForkCrossbar")
    for sign, tag in ((1, "R"), (-1, "L")):
        z0, z1 = sorted((sign * d.TINE_Z_CENTER_MM, sign * (d.TINE_Z_CENTER_MM + d.TINE_WIDTH_MM / 2.0)))
        b.box(dpart, pl, d.TINE_LOCAL_X_MIN_MM, d.TINE_LOCAL_X_MAX_MM, 478, 490, z0, z1, "ForkTine_" + tag)
        b.box(dpart, pl, d.FORK_LIP_LOCAL_X_MIN_MM, d.FORK_LIP_LOCAL_X_MAX_MM, 490, 502, z0, z1, "ForkLip_" + tag)
    # 朝内载货识别相机：装在二级叉后横梁上，随叉与料箱保持固定距离，镜头朝+X。
    b.box(dpart, pl, -300, -280, 494, 523, -16, 16, "CargoCameraPost")
    housing_yz = [(537.0 + v, 0.0 + u) for u, v in b.rounded_rect_local(28, 44, 7)]
    b.poly_prism_x(dpart, pl, housing_yz, -292, -268, "CargoCameraHousing")
    b.box(dpart, pl, -294, -288, 552, 554, -18, 18, "CargoCameraTopTrim")
    b.cyl_x(dpart, pl, 537, 0, 8, -268, -263, "CargoCameraLensRing")
    b.cyl_x(dpart, pl, 537, 0, 5.8, -266, -263, "CargoCameraLensGlass")
    return b.save_and_close(sw, dpart, "TransferFork", infos, body_colors={
        "Stage2Guide_L": STEEL, "Stage2Guide_R": STEEL, "Stage2GuideClamp": STEEL,
        "ForkCrossbar": STEEL, "ForkTine": SILVER, "ForkLip": SILVER,
        "CargoCameraPost": DARK, "CargoCameraHousing": "#222C36",
        "CargoCameraTopTrim": ORANGE, "CargoCameraLensRing": "#9AA6B3",
        "CargoCameraLensGlass": "#12324D"})


def build_tote(sw, infos):
    """独立开口料箱；底面490 mm，底部外形276×184 mm，前壁在x=208。"""
    print("Building Tote (independent, not locked to fork)...", flush=True)
    dpart = b.new_part(sw); pl = b.find_planes(dpart)
    b.rounded_prism_y(dpart, pl, d.TOTE_X_MIN_MM, d.TOTE_X_MAX_MM,
                      d.TOTE_Z_MIN_MM, d.TOTE_Z_MAX_MM, 14, 490, 500, "ToteBottom")
    b.box(dpart, pl, 195, 208, 500, 700, -92, 92, "ToteFrontWall")
    b.box(dpart, pl, -68, -55, 500, 700, -92, 92, "ToteRearWall")
    for sign, tag in ((1, "R"), (-1, "L")):
        z0, z1 = sorted((sign * 77, sign * 92))
        b.box(dpart, pl, -68, 208, 500, 700, z0, z1, "ToteSideWall_" + tag)
    # 吊装/叉槽外侧识别码贴面预留（文字码由B贴）。
    b.box(dpart, pl, -70, -68, 540, 660, -50, 50, "ToteBinCodePatch")
    return b.save_and_close(sw, dpart, "Tote", infos, body_colors={
        "ToteBottom": BLUE, "ToteFrontWall": BLUE, "ToteRearWall": BLUE,
        "ToteSideWall": BLUE, "ToteBinCodePatch": WHITE})


def build_parcel(sw, infos):
    """独立包裹件，Motion中用Lock配合随Tote，不属于TransferFork。"""
    print("Building Parcel (independent, placed in Tote)...", flush=True)
    dpart = b.new_part(sw); pl = b.find_planes(dpart)
    b.box(dpart, pl, -40, 180, 500, 642, -65, 65, "ParcelBody")
    b.box(dpart, pl, -40, 180, 642, 644, -10, 10, "ParcelTape")
    # 正面条码贴面：朝-X，给随叉朝内相机读。
    b.box(dpart, pl, -43, -40, 520, 620, -45, 45, "ParcelCodePatch")
    return b.save_and_close(sw, dpart, "Parcel", infos, body_colors={
        "ParcelBody": BROWN, "ParcelTape": TAPE, "ParcelCodePatch": WHITE})


def build_shelf_module(sw, infos):
    """六层货架模块：层板深500、宽340、厚20；两条叉槽贯通全深500。"""
    print("Building ShelfModule (6 layers, 500 mm through-slots)...", flush=True)
    dpart = b.new_part(sw); pl = b.find_planes(dpart)
    # 两侧前/后立柱与层侧梁、后部横撑。
    for side, z0, z1 in (("L", -180, -160), ("R", 160, 180)):
        b.box(dpart, pl, 500, 520, 0, 2000, z0, z1, "ShelfFrontPost_" + side)
        b.box(dpart, pl, 980, 1000, 0, 2000, z0, z1, "ShelfBackPost_" + side)
        for layer, h in zip(d.LAYER_NAMES, d.LAYER_HEIGHTS_MM):
            b.box(dpart, pl, 520, 980, h - 38, h - 20, z0, z1, "ShelfSideBeam_%s_%s" % (layer, side))
    b.box(dpart, pl, 980, 1000, 1960, 2000, -180, 180, "ShelfTopBrace")
    b.box(dpart, pl, 500, 1000, 0, 8, -180, -160, "ShelfFoot_L")
    b.box(dpart, pl, 500, 1000, 0, 8, 160, 180, "ShelfFoot_R")
    for layer, h in zip(d.LAYER_NAMES, d.LAYER_HEIGHTS_MM):
        # 贯通槽不是布尔切孔，而是直接建三条连续层板条：
        # z<-97、[-63,63]、z>97；槽宽34、中心±80、全长500。
        b.box(dpart, pl, 500, 1000, h - 20, h, -170, -97, "Layer_%s_OuterL" % layer)
        b.box(dpart, pl, 500, 1000, h - 20, h, -63, 63, "Layer_%s_Center" % layer)
        b.box(dpart, pl, 500, 1000, h - 20, h, 97, 170, "Layer_%s_OuterR" % layer)
        b.box(dpart, pl, 970, 1000, h - 32, h - 20, -170, 170, "Layer_%s_BackTie" % layer)
        # 层口码牌预留：中心(480,H,-147)，前表面 x=478；B负责贴码/标定。
        b.box(dpart, pl, 478, 482, h - 25, h + 25, -172, -122, "CodePlate_" + layer)
        b.box(dpart, pl, 482, 505, h + 23, h + 32, -172, -122, "CodePlateBracket_" + layer)
    return b.save_and_close(sw, dpart, "ShelfModule", infos, body_colors={
        "ShelfFrontPost": STEEL, "ShelfBackPost": STEEL, "ShelfSideBeam": STEEL,
        "ShelfTopBrace": STEEL, "ShelfFoot": STEEL, "Layer_": "#C6D0DC",
        "CodePlate": WHITE, "CodePlateBracket": DARK})


NEW_BUILDERS = {
    "ToteFrame": build_tote_frame, "ToteWheel": build_tote_wheel, "MastFrame": build_mast_frame,
    "LiftCarriage": build_lift_carriage, "ForkStage1": build_fork_stage1,
    "TransferFork": build_transfer_fork, "Tote": build_tote, "Parcel": build_parcel,
    "ShelfModule": build_shelf_module,
}
NEW_ORDER = ("ToteFrame", "ToteWheel", "MastFrame", "LiftCarriage", "ForkStage1",
             "TransferFork", "Tote", "Parcel", "ShelfModule")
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
    for name in NEW_ORDER:
        NEW_BUILDERS[name](sw, infos)
    # 主线已清理A03/A03-R/A03-R2整目录；A04自带四个复用模块种子，优先用旧目录（若本机还有），
    # 否则用随A04提交的assets/a04_reused_modules。这样新克隆不必依赖已删除的A03。
    seed_root = None
    for cand in (A03_OUT, ASSET_SEED):
        try:
            inventory_ok = (cand / "parts_inventory.json").exists()
            parts_ok = all((cand / "parts" / (name + ".SLDPRT")).exists() for name in REUSED)
            if inventory_ok and parts_ok:
                seed_root = cand
                break
        except OSError:
            continue
    if seed_root is None:
        raise RuntimeError("缺少4个A04复用模块种子；应存在 assets/a04_reused_modules/parts/*.SLDPRT 与 parts_inventory.json")
    print("Reused module seed:", seed_root, flush=True)
    old_inv = {e["name"]: e for e in json.loads((seed_root / "parts_inventory.json").read_text(encoding="utf-8"))}
    for name in REUSED:
        src = seed_root / "parts" / (name + ".SLDPRT")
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
    add("ShelfModule", "ShelfModule", True, True)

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
    add("ForkStage1", "ForkStage1", False, True)
    add("TransferFork", "TransferFork", False, True)
    add("Tote", "Tote", False, True)
    add("Parcel", "Parcel", False, True)

    mates = []

    def add_mate_in_assembly(kind, fa, fb, name):
        # AddComponent5 会把最后添加的零件设为活动文档；选面前必须切回总装，
        # 否则 GetCorresponding 面仍带在装配上下文，但选择落在零件窗口，计数为0。
        b._activate(sw, asm)
        return b.add_mate(asm, kind, fa, fb, name)

    def add_lock_in_assembly(ca, cb, name):
        b._activate(sw, asm)
        return b.add_lock_mate(asm, ca, cb, name)

    # 1) 托台沿Y：导柱r14/滑套r24同心 + 后挡板/立柱平面平行。
    fa = b.pick_cyl_face(sw, comps["MastFrame"], "MastFrame.SLDPRT", 0.014, 1)
    fb = b.pick_cyl_face(sw, comps["LiftCarriage"], "LiftCarriage.SLDPRT", 0.024, 1)
    mates.append(("Carriage_Lift_Concentric", add_mate_in_assembly("concentric", fa, fb, "Carriage_Lift_Concentric")))
    fa = b.pick_plane_face(sw, comps["MastFrame"], "MastFrame.SLDPRT", 0, +1, -150.0)
    fb = b.pick_plane_face(sw, comps["LiftCarriage"], "LiftCarriage.SLDPRT", 0, +1, -120.0)
    mates.append(("Carriage_Lift_AntiRotation", add_mate_in_assembly("parallel", fa, fb, "Carriage_Lift_AntiRotation")))
    # 2) 一级叉沿X：托台固定右导轨r9/一级右滑套r15同心；一级横梁顶477与托台顶462平行。
    fa = b.pick_cyl_face(sw, comps["LiftCarriage"], "LiftCarriage.SLDPRT", 0.009, 0)
    fb = b.pick_cyl_face(sw, comps["ForkStage1"], "ForkStage1.SLDPRT", 0.015, 0)
    mates.append(("ForkStage1_Concentric", add_mate_in_assembly("concentric", fa, fb, "ForkStage1_Concentric")))
    fa = b.pick_plane_face(sw, comps["LiftCarriage"], "LiftCarriage.SLDPRT", 1, +1, CARRIAGE_DECK_TOP_Y)
    fb = b.pick_plane_face(sw, comps["ForkStage1"], "ForkStage1.SLDPRT", 1, +1, 477.0)
    mates.append(("ForkStage1_AntiRotation", add_mate_in_assembly("parallel", fa, fb, "ForkStage1_AntiRotation")))
    # 3) 二级叉沿X：一级固定右导轨r9/二级右滑套r15同心；二级横梁顶494与一级横梁顶477平行。
    fa = b.pick_cyl_face(sw, comps["ForkStage1"], "ForkStage1.SLDPRT", 0.009, 0)
    fb = b.pick_cyl_face(sw, comps["TransferFork"], "TransferFork.SLDPRT", 0.015, 0)
    mates.append(("ForkStage2_Concentric", add_mate_in_assembly("concentric", fa, fb, "ForkStage2_Concentric")))
    fa = b.pick_plane_face(sw, comps["ForkStage1"], "ForkStage1.SLDPRT", 1, +1, 477.0)
    fb = b.pick_plane_face(sw, comps["TransferFork"], "TransferFork.SLDPRT", 1, +1, 494.0)
    mates.append(("ForkStage2_AntiRotation", add_mate_in_assembly("parallel", fa, fb, "ForkStage2_AntiRotation")))
    # 4) 料箱姿态：只加两条平行约束，保留X/Y平移自由度；不把它挂在货叉上。
    fa = b.pick_plane_face(sw, comps["Tote"], "Tote.SLDPRT", 1, -1, 490.0)
    fb = b.pick_plane_face(sw, comps["MastFrame"], "MastFrame.SLDPRT", 1, +1, 249.0)
    mates.append(("Tote_Level_Parallel", add_mate_in_assembly("parallel", fa, fb, "Tote_Level_Parallel")))
    fa = b.pick_plane_face(sw, comps["Tote"], "Tote.SLDPRT", 2, +1, 92.0)
    fb = b.pick_plane_face(sw, comps["MastFrame"], "MastFrame.SLDPRT", 2, +1, 165.0)
    mates.append(("Tote_Yaw_Parallel", add_mate_in_assembly("parallel", fa, fb, "Tote_Yaw_Parallel")))
    # 5) 包裹只随料箱：Lock连接，不接触力/摩擦/重力求解。
    mates.append(("Parcel_Locked_In_Tote", add_lock_in_assembly(comps["Tote"], comps["Parcel"], "Parcel_Locked_In_Tote")))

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
    try:
        step_rc = b.call(asm, "SaveAs3", str(STEP_FILE), 0, 1)
        print("STEP saved:", STEP_FILE.exists(), STEP_FILE, "rc", step_rc, flush=True)
    except Exception as exc:
        print("STEP export warning:", exc, flush=True)
    (OUT / "assembly_inventory.json").write_text(json.dumps(inv, ensure_ascii=False, indent=2), encoding="utf-8")
    (OUT / "mate_summary.json").write_text(json.dumps([{"name": n, "type": "lock" if "Locked" in n else str(m)} for n, m in mates], ensure_ascii=False, indent=2), encoding="utf-8")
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
    print("tote model Rev.2 done in %.1fs" % (time.time() - t0), flush=True)


if __name__ == "__main__":
    main()
