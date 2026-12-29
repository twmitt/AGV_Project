# -*- coding: utf-8 -*-
"""成员A｜SolidWorks 2022 COM：方案B举升伸缩臂投递AGV的参数化概念装配。

方案B：两轮差速底盘 + 前双万向脚轮 + 后置双滚珠丝杠举升 + 两级水平伸缩投递臂。
- 收起状态用于行驶：外包络 640(X)×440(Z)×900(Y) mm，不超出名义圆半径 0.40 m；
- 作业状态在自提柜前举升300 mm，中间级伸175 mm、内臂总伸350 mm；
- 双丝杠只承担轴向举升；侧向/倾覆由导轨与宽导向靴承担，顶部双电机带失电制动器。
- 滚珠丝杠通常不自锁；丝杠滚道用环纹简化，电机/制动器和轴承座为概念几何。

运行（需要 SolidWorks 2022、Python+pywin32）：
    python scripts/build_solidworks_model.py --parts-only
    python scripts/build_solidworks_model.py            # 零件 + 子装配 + 总装
    python scripts/build_solidworks_model.py --assembly-only

坐标：X 向前、Y 向上、Z 向右，长度内部用 m。脚本可重复运行，输出位于 outputs/solidworks。
"""
from __future__ import annotations

import argparse
import json
import math
import os
import sys
import time
from pathlib import Path

import pythoncom
import win32com.client
from win32com.client import VARIANT

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "outputs" / "solidworks"
PARTS = OUT / "parts"
ASM_FILE = OUT / "AGV_Cainiao_Station.SLDASM"
TPL_PART = r"C:\ProgramData\SOLIDWORKS\SOLIDWORKS 2022\templates\gb_part.prtdot"
TPL_ASM = r"C:\ProgramData\SOLIDWORKS\SOLIDWORKS 2022\templates\gb_assembly.asmdot"

mm = 0.001
SW_ENDCOND_BLIND = 0
SW_START_SKETCHPLANE = 0
SW_START_OFFSET = 3
SW_SAVEAS_CURRENT = 0
SW_SAVEAS_SILENT = 1
SW_SOLID_BODY = 0

# 名义设计参数（mm）
BASE_L, BASE_W, STOW_H = 640.0, 440.0, 900.0
LIFT_STROKE, REACH_STROKE = 300.0, 350.0

PART_COLORS = {
    "Chassis": "#263341",
    "PowerPack": "#1D5DA8",
    "MastFrame": "#33465A",
    "LiftCarriage": "#8FA3B8",
    "BoomPayload": "#F28A25",
    "MidBoom": "#F4B04E",
    "Accent": "#F28A25",
    "Wheel_Drive": "#15191E",
    "Wheel_Caster": "#596777",
    "BallScrew": "#C7D0D9",
    "BrakeMotor": "#D95D2E",
    "BearingSeats": "#7C8A99",
}

LAYOUT = {
    "drive_wheel_centers_mm": [(-150, 80, 175), (-150, 80, -175)],
    "caster_centers_mm": [(210, 40, 150), (210, 40, -150)],
    "lift_carriage_position_mm": (0, 0, 0),
    "boom_position_mm": (0, 0, 0),
}

# SolidWorks AddComponent5 的 x/y/z 以新组件包围盒中心落位。以下为各零件在
# “设计坐标系”中的包围盒中心；用它们插入后，零件几何回到建模时定义的位置。
PART_CENTERS_MM = {
    "Chassis": (0.0, 173.5, 0.0),
    "PowerPack": (87.5, 355.0, 0.0),
    "MastFrame": (-94.0, 567.0, 0.0),
    "Accent": (0.0, 281.0, 0.0),
    "LiftCarriage": (47.0, 610.0, 0.0),
    "MidBoom": (121.0, 481.0, 0.0),
    "BoomPayload": (120.0, 535.0, 0.0),
    "BearingSeats": (-170.0, 592.5, 0.0),
}


def call(obj, name, *args):
    if obj is None:
        raise RuntimeError("COM 对象为空: " + name)
    if hasattr(obj, "_FlagAsMethod"):
        obj._FlagAsMethod(name)
    return getattr(obj, name)(*args)


def empty_callout():
    return VARIANT(pythoncom.VT_DISPATCH, None)


def connect(visible=True):
    sw = win32com.client.Dispatch("SldWorks.Application")
    sw.Visible = bool(visible)
    return sw


def new_part(sw):
    doc = call(sw, "NewDocument", TPL_PART, 0, 0, 0)
    if doc is None:
        raise RuntimeError("无法新建零件，检查模板: " + TPL_PART)
    return doc


def find_planes(doc):
    planes = {}
    f = call(doc, "FirstFeature")
    while f is not None:
        if call(f, "GetTypeName2") == "RefPlane":
            name = call(f, "Name")
            if "上视" in name: planes["top"] = f
            elif "前视" in name: planes["front"] = f
            elif "右视" in name: planes["right"] = f
        f = call(f, "GetNextFeature")
    if not {"top", "front"}.issubset(planes):
        raise RuntimeError("无法定位基准面")
    return planes


def _extrude(doc, plane, draw_fn, depth_m, start_offset_m, name):
    if not call(plane, "Select2", False, 0):
        raise RuntimeError("选中基准面失败: " + name)
    sm = call(doc, "SketchManager")
    sm.AddToDB = True
    call(sm, "InsertSketch", True)
    if draw_fn(sm) is None:
        raise RuntimeError("草图绘制失败: " + name)
    call(sm, "InsertSketch", True)
    sm.AddToDB = False
    fm = call(doc, "FeatureManager")
    t0 = SW_START_OFFSET if abs(start_offset_m) > 1e-12 else SW_START_SKETCHPLANE
    feat = call(fm, "FeatureExtrusion2", True, False, False, SW_ENDCOND_BLIND, SW_ENDCOND_BLIND,
                float(depth_m), 0.0, False, False, False, False, 0.0, 0.0,
                False, False, False, False, False, True, True, t0, float(start_offset_m), False)
    if feat is None:
        raise RuntimeError("拉伸失败: " + name)
    try: feat.Name = name
    except Exception: pass
    return feat


def draw_rect(sm, u0, v0, u1, v1):
    pts = [(u0, v0), (u1, v0), (u1, v1), (u0, v1)]
    for a, b in zip(pts, pts[1:] + pts[:1]):
        if call(sm, "CreateLine", a[0], a[1], 0.0, b[0], b[1], 0.0) is None:
            return None
    return True


def draw_polygon(sm, pts):
    for a, b in zip(pts, pts[1:] + pts[:1]):
        if call(sm, "CreateLine", a[0], a[1], 0.0, b[0], b[1], 0.0) is None:
            return None
    return True


def box(doc, planes, x0, x1, y0, y1, z0, z1, name):
    if x1 <= x0 or y1 <= y0 or z1 <= z0:
        raise ValueError("非法盒体: " + name)
    return _extrude(doc, planes["top"], lambda sm: draw_rect(sm, x0 * mm, -z1 * mm, x1 * mm, -z0 * mm), (y1 - y0) * mm, y0 * mm, name)


def box_sym(doc, planes, x0, x1, y0, y1, half_z, name):
    return box(doc, planes, x0, x1, y0, y1, -half_z, half_z, name)


def poly_prism_y(doc, planes, pts_xz, y0, y1, name):
    return _extrude(doc, planes["top"], lambda sm: draw_polygon(sm, [(x * mm, -z * mm) for x, z in pts_xz]), (y1 - y0) * mm, y0 * mm, name)


def cyl_z(doc, planes, cx, cy, r, z0, z1, name):
    return _extrude(doc, planes["front"], lambda sm: call(sm, "CreateCircle", cx * mm, cy * mm, 0.0, (cx + r) * mm, cy * mm, 0.0), (z1 - z0) * mm, z0 * mm, name)


def cyl_y(doc, planes, cx, cz, r, y0, y1, name):
    return _extrude(doc, planes["top"], lambda sm: call(sm, "CreateCircle", cx * mm, -cz * mm, 0.0, (cx + r) * mm, -cz * mm, 0.0), (y1 - y0) * mm, y0 * mm, name)


def poly_prism_z(doc, planes, pts_xy, z0, z1, name):
    """前视基准面(x,y)上的多边形沿 Z 拉伸。"""
    return _extrude(doc, planes["front"], lambda sm: draw_polygon(sm, [(x * mm, y * mm) for x, y in pts_xy]), (z1 - z0) * mm, z0 * mm, name)


def set_part_color(doc, hex_color):
    h = hex_color.lstrip("#")
    r, g, b = [int(h[i:i + 2], 16) / 255.0 for i in (0, 2, 4)]
    vals = [r, g, b, 0.55, 0.85, 0.22, 0.35, 0.0, 0.0]
    packed = VARIANT(pythoncom.VT_ARRAY | pythoncom.VT_R8, vals)
    ok = False; last = None
    try:
        doc.MaterialPropertyValues = packed; ok = True
    except Exception as exc:
        last = exc
    if not ok:
        try:
            call(doc, "SetMaterialPropertyValues", packed); ok = True
        except Exception as exc:
            last = exc
    actual = None
    try: actual = [round(float(v), 3) for v in doc.MaterialPropertyValues[:3]]
    except Exception: pass
    return {"ok": ok, "expected": [round(r, 3), round(g, 3), round(b, 3)], "actual": actual, "error": str(last) if last else ""}


def set_body_color(body, hex_color):
    h = hex_color.lstrip("#")
    r, g, b = [int(h[i:i + 2], 16) / 255.0 for i in (0, 2, 4)]
    vals = [r, g, b, 0.55, 0.85, 0.22, 0.35, 0.0, 0.0]
    packed = VARIANT(pythoncom.VT_ARRAY | pythoncom.VT_R8, vals)
    try:
        body.MaterialPropertyValues2 = packed
        return {"expected": [round(r, 3), round(g, 3), round(b, 3)], "ok": True}
    except Exception as exc:
        return {"expected": [round(r, 3), round(g, 3), round(b, 3)], "ok": False, "error": str(exc)}


def save_and_close(sw, doc, name, info_list, body_colors=None):
    box_values = call(doc, "GetPartBox", True)
    bbox_mm = [round(float(v) / mm, 2) for v in box_values]
    bodies = call(doc, "GetBodies2", SW_SOLID_BODY, True) or []
    col = set_part_color(doc, PART_COLORS[name])
    body_palette = []
    if body_colors:
        for b in bodies:
            try: bn = b.Name
            except Exception: bn = ""
            for prefix, colhex in body_colors.items():
                if bn.startswith(prefix):
                    res = set_body_color(b, colhex)
                    body_palette.append({"body": bn, "color": res})
                    break
    path = PARTS / (name + ".SLDPRT")
    call(doc, "ForceRebuild3", False)
    rc = call(doc, "SaveAs3", str(path), SW_SAVEAS_CURRENT, SW_SAVEAS_SILENT)
    exists = path.exists() and path.stat().st_size > 0
    info = {"name": name, "bbox_mm_xyz": bbox_mm, "body_count": len(bodies), "color": col,
            "body_palette": body_palette,
            "path": str(path), "save_return_code": rc, "saved": bool(exists),
            "bytes": path.stat().st_size if path.exists() else 0}
    info_list.append(info)
    print("  saved %-14s %s bbox=%s bodies=%d color=%s->%s" % (name, bool(exists), bbox_mm, len(bodies), col["expected"], col["actual"]), flush=True)
    try: call(sw, "CloseDoc", path.name)
    except Exception: pass
    return info


def build_parts(sw):
    PARTS.mkdir(parents=True, exist_ok=True)
    infos = []

    print("Building Chassis...", flush=True)
    d = new_part(sw); pl = find_planes(d)
    hull_plan = [(-300, -165), (-270, -205), (250, -205), (300, -155), (300, 155), (250, 205), (-270, 205), (-300, 165)]
    poly_prism_y(d, pl, hull_plan, 105, 290, "LowerHull")
    for sign, tag in ((1, "R"), (-1, "L")):
        z0, z1 = sorted((sign * 205, sign * 220))
        box(d, pl, -250, 240, 138, 208, z0, z1, "SideRail_" + tag)
    box_sym(d, pl, 292, 320, 132, 208, 175, "FrontBumper")
    box_sym(d, pl, -320, -292, 132, 208, 175, "RearBumper")
    cyl_z(d, pl, -150, 80, 24, -207, 207, "DriveAxle")
    for zc, tag in ((150, "R"), (-150, "L")):
        for dz, plate in ((-23, "In"), (23, "Out")):
            box(d, pl, 192, 228, 44, 112, zc + dz - 5, zc + dz + 5, "Fork_%s_%s" % (tag, plate))
        cyl_z(d, pl, 210, 40, 9, zc - 28, zc + 28, "CasterAxle_" + tag)
    # 车头左右两只低矮感知窗（深色罩），为举升臂留出上方空间
    for zc, tag in ((134, "R"), (-134, "L")):
        cyl_y(d, pl, 250, zc, 28, 284, 316, "SensorPod_" + tag)
    save_and_close(sw, d, "Chassis", infos)

    print("Building PowerPack...", flush=True)
    d = new_part(sw); pl = find_planes(d)
    pack_plan = [(-30, -138), (2, -168), (170, -168), (205, -132), (205, 132), (170, 168), (2, 168), (-30, 138)]
    poly_prism_y(d, pl, pack_plan, 300, 410, "BatteryControllerPack")
    save_and_close(sw, d, "PowerPack", infos)

    print("Building MastFrame...", flush=True)
    d = new_part(sw); pl = find_planes(d)
    box_sym(d, pl, -150, -38, 294, 315, 95, "MastBasePlate")
    for sign, tag in ((1, "R"), (-1, "L")):
        z0, z1 = sorted((sign * 52, sign * 72))
        box(d, pl, -136, -45, 300, 840, z0, z1, "GuideRail_" + tag)
    box_sym(d, pl, -147, -132, 300, 820, 55, "RearSpine")
    # 两组横向加强下肋（位于导轨外侧，不进入升降柱行程）
    box_sym(d, pl, -150, -38, 294, 322, 95, "MastFootRib")
    save_and_close(sw, d, "MastFrame", infos)

    print("Building LiftCarriage...", flush=True)
    d = new_part(sw); pl = find_planes(d)
    box_sym(d, pl, -114, -55, 320, 900, 44, "InnerLiftColumn")
    box_sym(d, pl, -120, 300, 440, 520, 48, "OuterBoomSleeve")
    box_sym(d, pl, -126, -112, 425, 535, 54, "CarriageBackCap")
    # 升降柱顶部导向头（略宽于内柱，仍在导轨之间）
    box_sym(d, pl, -117, -52, 870, 900, 49, "TopGuideHead")
    # 方案B：两侧滚珠丝杠螺母座（丝杠位于x=-170,z=±86，随滑架上下）
    for sign, tag in ((1, "R"), (-1, "L")):
        z0, z1 = sorted((sign * 72, sign * 100))
        box(d, pl, -204, -104, 480, 520, z0, z1, "NutArm_" + tag)
        cyl_y(d, pl, -170, sign * 86, 35, 472, 528, "BallNut_" + tag)
        cyl_y(d, pl, -170, sign * 86, 42, 486, 514, "BallNutFlange_" + tag)
    # 宽幅导向靴：抱在左右导轨外侧，提高滑架抗倾覆力臂
    for sign, tag in ((1, "R"), (-1, "L")):
        z0, z1 = sorted((sign * 50, sign * 90))
        box(d, pl, -152, -31, 332, 428, z0, z1, "WideGuideShoe_" + tag)
    save_and_close(sw, d, "LiftCarriage", infos)

    print("Building MidBoom (intermediate telescopic stage)...", flush=True)
    d = new_part(sw); pl = find_planes(d)
    box_sym(d, pl, -80, 320, 448, 512, 38, "IntermediateTelescopicTube")
    # 两级伸缩的硬挡块（橙色端面）分别布置在中管前端与基管配合处
    box_sym(d, pl, 314, 322, 500, 514, 30, "ExtensionStop_A")
    save_and_close(sw, d, "MidBoom", infos)

    print("Building BoomPayload (telescopic boom + held parcel)...", flush=True)
    d = new_part(sw); pl = find_planes(d)
    box_sym(d, pl, -80, 280, 452, 508, 27, "SlidingTube")
    box_sym(d, pl, 265, 290, 446, 532, 52, "WristBracket")
    box_sym(d, pl, 150, 320, 522, 532, 64, "ParcelTray")
    for sign, tag in ((1, "R"), (-1, "L")):
        z0, z1 = sorted((sign * 54, sign * 64))
        box(d, pl, 150, 320, 532, 542, z0, z1, "TrayLip_" + tag)
    # 与托盘留 0.5 mm 建模间隙，保证包裹为可单独着色的实体；概念模型中省略防滑垫。
    box_sym(d, pl, 180, 320, 532.5, 622.5, 50, "ParcelBox")
    box_sym(d, pl, 199, 211, 622.5, 624.0, 18, "TapeBand")
    save_and_close(sw, d, "BoomPayload", infos, body_colors={"ParcelBox": "#B7865D", "TapeBand": "#E9D6A7"})

    print("Building Accent...", flush=True)
    d = new_part(sw); pl = find_planes(d)
    box_sym(d, pl, 318, 320, 146, 166, 118, "FrontBumperStripe")
    box_sym(d, pl, -320, -318, 146, 166, 112, "RearBumperStripe")
    box_sym(d, pl, 148, 195, 410, 416, 44, "PowerStatusStrip")
    for zc, tag in ((134, "R"), (-134, "L")):
        cyl_y(d, pl, 250, zc, 17, 316, 321, "SensorPodRing_" + tag)
    save_and_close(sw, d, "Accent", infos)

    print("Building Wheel_Drive...", flush=True)
    d = new_part(sw); pl = find_planes(d)
    cyl_z(d, pl, 0, 0, 80, -22, 22, "TireBody")
    cyl_z(d, pl, 0, 0, 30, -32, 32, "HubBody")
    cyl_z(d, pl, 0, 0, 66, -26, 26, "RimRaised")
    save_and_close(sw, d, "Wheel_Drive", infos)

    print("Building Wheel_Caster...", flush=True)
    d = new_part(sw); pl = find_planes(d)
    cyl_z(d, pl, 0, 0, 40, -16, 16, "CasterTire")
    cyl_z(d, pl, 0, 0, 17, -19, 19, "CasterHub")
    save_and_close(sw, d, "Wheel_Caster", infos)

    # ---------------- 方案B：双滚珠丝杠举升 ----------------
    print("Building BallScrew (SFU1610 simplified external grooved representation)...", flush=True)
    d = new_part(sw); pl = find_planes(d)
    cyl_y(d, pl, 0, 0, 7.6, -275, 275, "ScrewCore_D16")
    for k, yy in enumerate(range(-270, 271, 20), 1):
        cyl_y(d, pl, 0, 0, 9.3, yy - 1.0, yy + 1.0, "ScrewRidge_%02d" % k)
    save_and_close(sw, d, "BallScrew", infos)

    print("Building BrakeMotor (top-mounted 24V brake motor)...", flush=True)
    d = new_part(sw); pl = find_planes(d)
    cyl_y(d, pl, 0, 0, 32, -5, 0, "BrakeMountFlange")
    cyl_y(d, pl, 0, 0, 27, 0, 39, "MotorBody")
    cyl_y(d, pl, 0, 0, 22, 39, 44, "FailSafeBrakeCap")
    save_and_close(sw, d, "BrakeMotor", infos)

    print("Building BearingSeats (4 screw bearing blocks)...", flush=True)
    d = new_part(sw); pl = find_planes(d)
    for yc, tag in ((365.0, "Lower"), (820.0, "Upper")):
        for sign, side in ((1, "R"), (-1, "L")):
            z0, z1 = sorted((sign * 66, sign * 106))
            box(d, pl, -206, -134, yc - 34, yc + 34, z0, z1, "ScrewBearing_%s_%s" % (tag, side))
    save_and_close(sw, d, "BearingSeats", infos)
    return infos


def _open_document(sw, path, doc_type):
    errs = VARIANT(pythoncom.VT_BYREF | pythoncom.VT_I4, 0)
    warns = VARIANT(pythoncom.VT_BYREF | pythoncom.VT_I4, 0)
    doc = call(sw, "OpenDoc6", str(path), int(doc_type), 0, "", errs, warns)
    return doc, errs.value, warns.value


def _activate(sw, asm):
    errs = VARIANT(pythoncom.VT_BYREF | pythoncom.VT_I4, 0)
    title = asm.GetTitle
    try:
        return call(sw, "ActivateDoc3", title, False, 0, errs) is not None
    except Exception:
        try:
            call(sw, "ActivateDoc2", title, False, errs)
            return True
        except Exception:
            return False


def _add_component(sw, asm, path, x=0.0, y=0.0, z=0.0):
    comp = None
    try:
        comp = call(asm, "AddComponent5", str(path), 0, "", False, "", float(x), float(y), float(z))
    except Exception:
        comp = None
    if comp is None:
        try:
            comp = call(asm, "AddComponent4", str(path), "", float(x), float(y), float(z))
        except Exception:
            comp = None
    if comp is None:
        # SW2022 空会话中常需先把零件/子装配载入内存，再激活总装添加
        doc, e, w = _open_document(sw, path, 2 if str(path).lower().endswith(".sldasm") else 1)
        if _activate(sw, asm):
            try:
                comp = call(asm, "AddComponent5", str(path), 0, "", False, "", float(x), float(y), float(z))
            except Exception:
                comp = None
            if comp is None:
                try:
                    comp = call(asm, "AddComponent4", str(path), "", float(x), float(y), float(z))
                except Exception:
                    comp = None
    return comp


def _select_component(asm, comp, mark=0):
    asm.ClearSelection2(True)
    try:
        if comp.Select4(False, empty_callout(), False):
            return True
    except Exception:
        pass
    try:
        return bool(call(asm.Extension, "SelectByID2", call(comp, "Name2"), "COMPONENT", 0.0, 0.0, 0.0, False, mark, empty_callout(), 0))
    except Exception:
        return False


def _fix(asm, comp):
    try:
        if _select_component(asm, comp):
            call(asm, "FixComponent")
            return True
    except Exception as exc:
        print("  fix failed:", exc, flush=True)
    return False


def _rebuild(asm):
    try:
        member = getattr(asm, "EditRebuild3")
        return member() if callable(member) else member
    except Exception:
        return None


def read_comp_box(comp):
    for flag in (False, True):
        try:
            b = comp.GetBox(False, flag)
            if b is not None:
                return [round(float(v) / mm, 2) for v in b]
        except Exception:
            pass
    return None


def add_boom_follow_mate(sw, asm, lift_comp, boom_comp, child_title="BoomPayload.SLDPRT", child_yrange=(507, 509), distance_m=0.012, mate_name="Boom_Follow_Lift_12mm"):
    """在滑架外滑套上表面(y=520)与内伸缩管上表面(y=508)间加12 mm距离配合。

    该配合只约束伸缩臂随滑架同步升降，保留沿X的伸出自由度，是 Motion 中
    “相对滑架伸出”能正确继承举升位移的机械约束。返回错误码（1=成功）。
    """
    docs = {d.GetTitle: d for d in sw.GetDocuments}
    def pick(comp, title, ymin, ymax):
        best = None
        for bi, body in enumerate(docs[title].GetBodies2(0, False) or []):
            for fi, face in enumerate(call(body, "GetFaces") or ()):
                try:
                    n = face.Normal; a = float(face.GetArea); bb = face.GetBox
                    ymid = (bb[1] + bb[4]) / 2.0 * 1000.0
                    if n[1] > 0.99 and ymin <= ymid <= ymax and (best is None or a > best[0]):
                        ent = comp.GetCorresponding(face)
                        if ent is not None:
                            best = (a, ent)
                except Exception:
                    pass
        if best is None:
            raise RuntimeError("无法定位配合面: " + title)
        return best[1]
    fa = pick(lift_comp, "LiftCarriage.SLDPRT", 519, 521)
    fb = pick(boom_comp, child_title, child_yrange[0], child_yrange[1])
    asm.ClearSelection2(True)
    if not (fa.Select2(False, 1) and fb.Select2(True, 1)):
        raise RuntimeError("配合面选择失败")
    if asm.SelectionManager.GetSelectedObjectCount2(-1) != 2:
        raise RuntimeError("配合选择数不为2")
    errs = VARIANT(pythoncom.VT_BYREF | pythoncom.VT_I4, 0)
    mate = call(asm, "AddMate5", 5, 0, True, distance_m, distance_m, distance_m, 0.0, 0.0, 0.0, 0.0, 0.0, False, False, 0, errs)
    if mate is None or errs.value not in (0, 1):
        raise RuntimeError("伸缩管随动距离配合创建失败: err=%s" % errs.value)
    try: mate.Name = mate_name
    except Exception: pass
    asm.ClearSelection2(True)
    return {"name": mate_name, "type": "DISTANCE", "distance_mm": round(distance_m * 1000.0, 2),
            "planes_mm_y": [520.0, (child_yrange[0] + child_yrange[1]) / 2.0], "error_code": errs.value}


def build_assembly(sw):
    OUT.mkdir(parents=True, exist_ok=True)
    try: call(sw, "CloseDoc", ASM_FILE.name)
    except Exception: pass
    asm = call(sw, "NewDocument", TPL_ASM, 0, 0, 0)
    if asm is None: raise RuntimeError("新建装配失败")
    asm.ClearSelection2(True)
    comps = {}
    for name in ("Chassis", "PowerPack", "MastFrame", "Accent"):
        cx, cy, cz = PART_CENTERS_MM[name]
        c = _add_component(sw, asm, PARTS / (name + ".SLDPRT"), cx * mm, cy * mm, cz * mm)
        if c is None: raise RuntimeError("装配添加失败: " + name)
        comps[name] = c
        if name != "Chassis": _fix(asm, c)
        print("  +", name, "->", call(c, "Name2"), flush=True)
    # 方案B：双滚珠丝杠、四个轴承座、两个顶部失电制动电机（均固定于塔架）
    cx, cy, cz = PART_CENTERS_MM["BearingSeats"]
    c = _add_component(sw, asm, PARTS / "BearingSeats.SLDPRT", cx * mm, cy * mm, cz * mm)
    if c is None: raise RuntimeError("丝杠轴承座添加失败")
    comps["BearingSeats"] = c; _fix(asm, c); print("  + BearingSeats ->", call(c, "Name2"), flush=True)
    for idx, zz in enumerate((86, -86), 1):
        c = _add_component(sw, asm, PARTS / "BallScrew.SLDPRT", -170 * mm, 575 * mm, zz * mm)
        if c is None: raise RuntimeError("滚珠丝杠添加失败")
        comps["BallScrew_%d" % idx] = c; _fix(asm, c); print("  + BallScrew", idx, "->", call(c, "Name2"), flush=True)
    for idx, zz in enumerate((86, -86), 1):
        c = _add_component(sw, asm, PARTS / "BrakeMotor.SLDPRT", -170 * mm, 874.5 * mm, zz * mm)
        if c is None: raise RuntimeError("制动电机添加失败")
        comps["BrakeMotor_%d" % idx] = c; _fix(asm, c); print("  + BrakeMotor", idx, "->", call(c, "Name2"), flush=True)
    # 升降滑架：初始位于行程下位；后续 Motion 中沿导轨 +Y 300 mm
    cx, cy, cz = PART_CENTERS_MM["LiftCarriage"]
    c = _add_component(sw, asm, PARTS / "LiftCarriage.SLDPRT", cx * mm, cy * mm, cz * mm)
    if c is None: raise RuntimeError("升降滑架添加失败")
    comps["LiftCarriage"] = c
    print("  + LiftCarriage ->", call(c, "Name2"), flush=True)
    # 中间伸缩级：初始与内臂、外滑套嵌套；Motion 中相对滑架 +X 175 mm
    cx, cy, cz = PART_CENTERS_MM["MidBoom"]
    c = _add_component(sw, asm, PARTS / "MidBoom.SLDPRT", cx * mm, cy * mm, cz * mm)
    if c is None: raise RuntimeError("中间伸缩管添加失败")
    comps["MidBoom"] = c
    print("  + MidBoom ->", call(c, "Name2"), flush=True)
    # 伸缩臂组件（含橙色伸缩臂与棕色包裹两个实体）：初始收回；后续相对滑架沿 +X 350 mm
    cx, cy, cz = PART_CENTERS_MM["BoomPayload"]
    c = _add_component(sw, asm, PARTS / "BoomPayload.SLDPRT", cx * mm, cy * mm, cz * mm)
    if c is None: raise RuntimeError("伸缩臂组件添加失败")
    comps["BoomPayload"] = c
    print("  + BoomPayload ->", call(c, "Name2"), flush=True)
    for i, (x, y, z) in enumerate(LAYOUT["drive_wheel_centers_mm"], 1):
        c = _add_component(sw, asm, PARTS / "Wheel_Drive.SLDPRT", x * mm, y * mm, z * mm)
        if c is None: raise RuntimeError("驱动轮添加失败")
        comps["Wheel_Drive_%d" % i] = c
        print("  + drive wheel", i, "->", call(c, "Name2"), flush=True)
    for i, (x, y, z) in enumerate(LAYOUT["caster_centers_mm"], 1):
        c = _add_component(sw, asm, PARTS / "Wheel_Caster.SLDPRT", x * mm, y * mm, z * mm)
        if c is None: raise RuntimeError("脚轮添加失败")
        comps["Wheel_Caster_%d" % i] = c
        print("  + caster wheel", i, "->", call(c, "Name2"), flush=True)
    mate_info = [
        add_boom_follow_mate(sw, asm, comps["LiftCarriage"], comps["MidBoom"], "MidBoom.SLDPRT", (511, 513), 0.008, "MidBoom_Follow_Lift_8mm"),
        add_boom_follow_mate(sw, asm, comps["LiftCarriage"], comps["BoomPayload"]),
    ]
    print("  + mate", mate_info, flush=True)
    asm.ClearSelection2(True)
    _rebuild(asm)
    inventory = []
    for key, c in comps.items():
        e = {"key": key}
        try: e["component_name"] = call(c, "Name2")
        except Exception: pass
        try: e["isSuppressed"] = bool(call(c, "IsSuppressed"))
        except Exception: pass
        try: e["isFixed"] = bool(call(c, "IsFixed"))
        except Exception: pass
        e["box_mm"] = read_comp_box(c)
        inventory.append(e)
    rc = call(asm, "SaveAs3", str(ASM_FILE), SW_SAVEAS_CURRENT, SW_SAVEAS_SILENT)
    print("Assembly saved:", ASM_FILE.exists(), ASM_FILE, "rc", rc, flush=True)
    return asm, comps, inventory, mate_info


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--parts-only", action="store_true")
    ap.add_argument("--assembly-only", action="store_true")
    args = ap.parse_args()
    t0 = time.time()
    sw = connect(True)
    print("SolidWorks", call(sw, "RevisionNumber"), flush=True)
    OUT.mkdir(parents=True, exist_ok=True)
    if not args.assembly_only:
        infos = build_parts(sw)
        (OUT / "parts_inventory.json").write_text(json.dumps(infos, ensure_ascii=False, indent=2), encoding="utf-8")
    if not args.parts_only:
        asm, comps, inventory, mate_info = build_assembly(sw)
        (OUT / "assembly_inventory.json").write_text(json.dumps(inventory, ensure_ascii=False, indent=2), encoding="utf-8")
        (OUT / "mate_summary.json").write_text(json.dumps(mate_info, ensure_ascii=False, indent=2), encoding="utf-8")
    print("done in %.1fs" % (time.time() - t0), flush=True)


if __name__ == "__main__":
    main()
