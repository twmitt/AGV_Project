# -*- coding: utf-8 -*-
"""成员A｜SolidWorks 2022 COM 公共函数库（保留给 A04-L 构建脚本导入）。

【停用说明】本文件顶部的 A03 建模入口已停用，当前仅作为 build_tote_agv.py /
build_tote_motion.py / build_tote_figures.py 的 SW COM 与几何公共函数库保留，
不要再直接运行本文件生成旧 A03 模型；A04-L Rev.2 请运行 build_tote_agv.py。

以下为历史 A03 构型说明（仅作函数语义参考）：

主构型：四轮麦克纳姆全向移动底盘 + 前置固定相机/激光雷达 + 后置计算板 +
        一体式三级电动升降躯干 + 回转台 + 多关节机械臂 + 腕部两节伸缩臂 +
        独立开合的两指夹爪 + 腕部近距相机 + 可夹持货物。
- 升降总行程900 mm，把肩轴由y=510 mm托到y=1410 mm，末端中心可达y=1845 mm；
- 臂段仍为上臂300 + 前臂270 mm；腕部工具保持水平（stow/deploy绝对角均为0°），
  其后接根部固定、两节各60 mm行程的伸缩臂；腕部近距相机固定在伸缩臂根座上；
- 肩、肘、腕为真实同轴转动配合；回转台保留绕Y转动自由度但本次不驱动；
- 升降三级为真实轴对称直线副；每级由独立线性马达相对母级上移300 mm；
- 两指夹爪分别由独立滑动副驱动，单指行程32 mm；开口由164 mm闭合到100 mm，
  正好夹住100 mm宽的货物箱；货物用随动约束表示“已夹持”，不是接触动力学；
- 本文件生成的是概念外形/机构，不包含真实舵机、线束、轴承与紧固件选型。

运行（需要 SolidWorks 2022、Python+pywin32）：
    python scripts/build_solidworks_model.py --parts-only
    python scripts/build_solidworks_model.py
    python scripts/build_solidworks_model.py --assembly-only

坐标：X 向前、Y 向上、Z 向右，长度内部用 m。脚本可重复运行，输出位于 outputs/solidworks。
"""
from __future__ import annotations

import argparse
import json
import math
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

# ---------------------------------------------------------------------------
# 几何/运动基准（mm；SolidWorks 内部转 m）
# ---------------------------------------------------------------------------
YAW_AXIS_XZ = (35.0, 0.0)
SHOULDER_XY = (35.0, 510.0)
SHOULDER_FULL_LIFT_XY = (35.0, 1410.0)
LIFT_STAGE_COUNT = 3
LIFT_STROKE_PER_STAGE_MM = 300.0
LIFT_TOTAL_STROKE_MM = 900.0
LIFT_TOP_BEARING_Y = 460.0
L_UPPER = 300.0
L_FORE = 270.0
L_TOOL = 160.0
STOW_ANGLES_DEG = (103.0, -52.0, 0.0)   # 肩、肘(绝对)、腕/工具(绝对)；腕水平向前，便于低位取货台夹取
# 顶层目标：升降全伸后肩轴(35,1410)，腕轴(294,1845) mm，工具水平。
# 腕部伸缩缩回时货物中心=(498,1845) mm，货箱底面=1800 mm，正好落在A包顶层货架面。
DEPLOY_ANGLES_DEG = (85.06275959335964, 30.27313272132544, 0.0)
GRIPPER_TRAVEL_MM = 120.0       # 两节伸缩各60 mm
JAW_STROKE_MM = 32.0            # 每指闭合行程；开口164→100 mm
PARCEL_SIZE_MM = (140.0, 90.0, 100.0)   # X向长、Y向高、Z向宽
TURRET_Y0, TURRET_Y1 = 460.0, 484.0
ROBOT_REAR_X, ROBOT_FRONT_X = -320.0, 320.0

WHEEL_POS_XZ = [(-190.0, 175.0), (-190.0, -175.0), (180.0, 175.0), (180.0, -175.0)]
WHEEL_RADIUS_NOM = 65.0
WHEEL_AXIS_Y = 61.17  # 与MecanumWheel.SLDPRT实际包围盒最低点一致；轮底落在y=0

PART_COLORS = {
    # 现代选手/科研机器人语言：黑色阳极氧化铝 + 石墨底盘 + Cainiao橙关节 + 银色紧固件。
    "MobilityFrame": "#1E2630",
    "PowerPack": "#242E39",
    "ComputeBoard": "#113B32",
    "LiDAR": "#1B232C",
    "ArmTurret": "#202A34",
    "VisionCamera": "#222C36",
    "LiftColumn": "#1E2630",
    "LiftStage1": "#26323E",
    "LiftStage2": "#2B3845",
    "LiftStage3": "#303D4A",
    "UpperArm": "#1B242D",
    "Forearm": "#1B242D",
    "WristGripper": "#1B242D",
    "WristBoomBase": "#1B242D",
    "TelescopeStage1": "#26323E",
    "TelescopeStage2": "#303D4A",
    "GripperCarriage": "#1B242D",
    "GripperJaw_R": "#202A34",
    "GripperJaw_L": "#202A34",
    "PayloadParcel": "#B9895F",
    "PickupStand": "#34414D",
    "MecanumWheel": "#151A20",
    "Accent": "#FF7A1A",
}

ORANGE = "#FF7A1A"
ORANGE_DARK = "#D95F1C"
GREEN = "#29D99A"
SILVER = "#BEC8D2"
STEEL = "#8C98A5"
GRAPHITE = "#2B3743"
GLASS = "#080D13"


def call(obj, name, *args):
    if obj is None:
        raise RuntimeError("COM 对象为空: " + name)
    if hasattr(obj, "_FlagAsMethod"):
        obj._FlagAsMethod(name)
    return getattr(obj, name)(*args)


def prop(obj, name):
    value = getattr(obj, name)
    if hasattr(value, "_FlagAsMethod") or callable(value):
        try:
            return value()
        except Exception:
            pass
    return value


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
            if "上视" in name:
                planes["top"] = f
            elif "前视" in name:
                planes["front"] = f
            elif "右视" in name:
                planes["right"] = f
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
    try:
        feat.Name = name
    except Exception:
        pass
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


def rounded_rect_local(L, W, r, seg=6):
    """以原点为中心的圆角矩形二维点列。"""
    r = min(float(r), L / 2.0, W / 2.0)
    hx, hy = L / 2.0, W / 2.0
    pts = []
    for cx, cy, a0 in ((hx - r, hy - r, 0.0), (-hx + r, hy - r, 90.0),
                       (-hx + r, -hy + r, 180.0), (hx - r, -hy + r, 270.0)):
        for k in range(seg + 1):
            a = math.radians(a0 + 90.0 * k / seg)
            pts.append((cx + r * math.cos(a), cy + r * math.sin(a)))
    return pts


def rounded_rect_xy(cx, cy, L, W, angle_deg, r, seg=6):
    """XY平面内任意转动角度的圆角矩形点列。"""
    ca, sa = math.cos(math.radians(angle_deg)), math.sin(math.radians(angle_deg))
    raw = [(round(cx + u * ca - v * sa, 3), round(cy + u * sa + v * ca, 3))
           for u, v in rounded_rect_local(L, W, r, seg)]
    out = []
    for p in raw:
        if not out or math.hypot(p[0] - out[-1][0], p[1] - out[-1][1]) > 1e-5:
            out.append(p)
    if len(out) > 1 and math.hypot(out[0][0] - out[-1][0], out[0][1] - out[-1][1]) < 1e-5:
        out.pop()
    return out


def link_bar_xy(a, b, width, seg=6):
    """沿两点中心线、带半圆端部的杆件轮廓（总长 = 中心距 + width）。"""
    dx, dy = b[0] - a[0], b[1] - a[1]
    L = math.hypot(dx, dy) + width
    ang = math.degrees(math.atan2(dy, dx))
    return rounded_rect_xy((a[0] + b[0]) / 2.0, (a[1] + b[1]) / 2.0, L, width, ang, width / 2.0, seg)


def box(doc, planes, x0, x1, y0, y1, z0, z1, name):
    if x1 <= x0 or y1 <= y0 or z1 <= z0:
        raise ValueError("非法盒体: " + name)
    return _extrude(doc, planes["top"], lambda sm: draw_rect(sm, x0 * mm, -z1 * mm, x1 * mm, -z0 * mm), (y1 - y0) * mm, y0 * mm, name)


def box_sym(doc, planes, x0, x1, y0, y1, half_z, name):
    return box(doc, planes, x0, x1, y0, y1, -half_z, half_z, name)


def poly_prism_y(doc, planes, pts_xz, y0, y1, name):
    return _extrude(doc, planes["top"], lambda sm: draw_polygon(sm, [(x * mm, -z * mm) for x, z in pts_xz]), (y1 - y0) * mm, y0 * mm, name)


def rounded_prism_y(doc, planes, x0, x1, z0, z1, r, y0, y1, name):
    cx, cz = (x0 + x1) / 2.0, (z0 + z1) / 2.0
    pts = [(round(cx + u, 3), round(cz + v, 3)) for u, v in rounded_rect_local(x1 - x0, z1 - z0, r)]
    return poly_prism_y(doc, planes, pts, y0, y1, name)


def rounded_prism_y_with_hole(doc, planes, x0, x1, z0, z1, r, hole_cx, hole_cz, hole_r,
                              y0, y1, name):
    """圆角矩形甲板中央开圆孔：外轮廓与内孔两闭合环同草图拉伸，得到真实贯通环板。"""
    cx, cz = (x0 + x1) / 2.0, (z0 + z1) / 2.0
    pts = [(round(cx + u, 3), round(cz + v, 3)) for u, v in rounded_rect_local(x1 - x0, z1 - z0, r)]

    def draw(sm):
        if draw_polygon(sm, [(x * mm, -z * mm) for x, z in pts]) is None:
            return None
        if call(sm, "CreateCircle", hole_cx * mm, -hole_cz * mm, 0.0,
                (hole_cx + hole_r) * mm, -hole_cz * mm, 0.0) is None:
            return None
        return True

    return _extrude(doc, planes["top"], draw, (y1 - y0) * mm, y0 * mm, name)


def cyl_z(doc, planes, cx, cy, r, z0, z1, name):
    if z1 < z0:
        z0, z1 = z1, z0
    return _extrude(doc, planes["front"], lambda sm: call(sm, "CreateCircle", cx * mm, cy * mm, 0.0, (cx + r) * mm, cy * mm, 0.0), (z1 - z0) * mm, z0 * mm, name)


def cyl_x(doc, planes, cy, cz, r, x0, x1, name):
    """轴线沿X的圆柱：右视基准面(u=-z,v=y)上画圆，沿X拉伸。"""
    if x1 < x0:
        x0, x1 = x1, x0
    return _extrude(doc, planes["right"], lambda sm: call(sm, "CreateCircle", -cz * mm, cy * mm, 0.0,
                                                           (-cz + r) * mm, cy * mm, 0.0),
                    (x1 - x0) * mm, x0 * mm, name)


def cyl_y(doc, planes, cx, cz, r, y0, y1, name):
    if y1 < y0:
        y0, y1 = y1, y0
    return _extrude(doc, planes["top"], lambda sm: call(sm, "CreateCircle", cx * mm, -cz * mm, 0.0, (cx + r) * mm, -cz * mm, 0.0), (y1 - y0) * mm, y0 * mm, name)


def poly_prism_z(doc, planes, pts_xy, z0, z1, name):
    """前视基准面(x,y)上的任意多边形沿Z拉伸；用于连杆、夹爪和门形轮廓。"""
    if z1 < z0:
        z0, z1 = z1, z0
    return _extrude(doc, planes["front"], lambda sm: draw_polygon(sm, [(x * mm, y * mm) for x, y in pts_xy]), (z1 - z0) * mm, z0 * mm, name)


def poly_prism_x(doc, planes, pts_yz, x0, x1, name):
    """右视基准面(y,z)上的多边形沿X拉伸；用于前向相机圆角横条外壳。"""
    if x1 < x0:
        x0, x1 = x1, x0
    return _extrude(doc, planes["right"], lambda sm: draw_polygon(sm, [(-z * mm, y * mm) for y, z in pts_yz]),
                    (x1 - x0) * mm, x0 * mm, name)


def set_part_color(doc, hex_color):
    h = hex_color.lstrip("#")
    r, g, b = [int(h[i:i + 2], 16) / 255.0 for i in (0, 2, 4)]
    vals = [r, g, b, 0.55, 0.85, 0.22, 0.35, 0.0, 0.0]
    packed = VARIANT(pythoncom.VT_ARRAY | pythoncom.VT_R8, vals)
    ok = False
    last = None
    try:
        doc.MaterialPropertyValues = packed
        ok = True
    except Exception as exc:
        last = exc
    if not ok:
        try:
            call(doc, "SetMaterialPropertyValues", packed)
            ok = True
        except Exception as exc:
            last = exc
    actual = None
    try:
        actual = [round(float(v), 3) for v in doc.MaterialPropertyValues[:3]]
    except Exception:
        pass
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
            try:
                bn = b.Name
            except Exception:
                bn = ""
            for prefix, colhex in body_colors.items():
                if bn.startswith(prefix):
                    body_palette.append({"body": bn, "color": set_body_color(b, colhex)})
                    break
    path = PARTS / (name + ".SLDPRT")
    call(doc, "ForceRebuild3", False)
    rc = call(doc, "SaveAs3", str(path), SW_SAVEAS_CURRENT, SW_SAVEAS_SILENT)
    exists = path.exists() and path.stat().st_size > 0
    info = {"name": name, "bbox_mm_xyz": bbox_mm, "body_count": len(bodies), "color": col,
            "body_palette": body_palette, "path": str(path), "save_return_code": rc,
            "saved": bool(exists), "bytes": path.stat().st_size if path.exists() else 0}
    info_list.append(info)
    print("  saved %-14s %s bbox=%s bodies=%d color=%s->%s" % (
        name, bool(exists), bbox_mm, len(bodies), col["expected"], col["actual"]), flush=True)
    try:
        call(sw, "CloseDoc", path.name)
    except Exception:
        pass
    return info


def arm_joint_points():
    """返回肩、肘、腕(俯仰轴)和工具端点；腕长 L_TOOL 从腕轴沿腕杆方向量。"""
    p2 = SHOULDER_XY
    th2, th3, th4 = [math.radians(a) for a in STOW_ANGLES_DEG]
    e = (p2[0] + L_UPPER * math.cos(th2), p2[1] + L_UPPER * math.sin(th2))
    w = (e[0] + L_FORE * math.cos(th3), e[1] + L_FORE * math.sin(th3))
    t = (w[0] + L_TOOL * math.cos(th4), w[1] + L_TOOL * math.sin(th4))
    return {"P2": p2, "E": e, "W": w, "T": t, "theta": STOW_ANGLES_DEG}


def build_mobility_frame(sw, infos):
    """底盘甲板（中央升降井）+ 四组立臂/轮毂电机舱，让每个轮组明确连接到车架。"""
    print("Building MobilityFrame (4WD mecanum chassis)...", flush=True)
    d = new_part(sw); pl = find_planes(d)
    # 中央r63升降井为LiftColumn(r60)留出3 mm间隙；旧TurretSeat已拆除，由升降柱法兰承托。
    rounded_prism_y_with_hole(d, pl, -300, 270, -200, 200, 45, YAW_AXIS_XZ[0], YAW_AXIS_XZ[1],
                              63.0, 45, 235, "MainDeck")
    for sign, tag in ((1, "R"), (-1, "L")):
        z0, z1 = sorted((sign * 165, sign * 202))
        box(d, pl, -240, 240, 190, 235, z0, z1, "SideRail_" + tag)
    # 前后防撞挡板：顶部加高到238 mm，与甲板下表面的承托横梁/斜撑真实相接。
    rounded_prism_y(d, pl, 267, 318, -180, 180, 24, 125, 238, "FrontBumper")
    rounded_prism_y(d, pl, -318, -267, -180, 180, 24, 125, 238, "RearBumper")
    box(d, pl, 242, 292, 218, 240, -160, 160, "FrontCarrierBeam")
    box(d, pl, -292, -242, 218, 240, -160, 160, "RearCarrierBeam")
    for sign, tag in ((1, "R"), (-1, "L")):
        z0, z1 = sorted((sign * 115, sign * 137))
        poly_prism_z(d, pl, link_bar_xy((245, 236), (297, 213), 24), z0, z1,
                     "FrontBumperStay_" + tag)
        poly_prism_z(d, pl, link_bar_xy((-245, 236), (-297, 213), 24), z0, z1,
                     "RearBumperStay_" + tag)
    bolt_pos = [(-280, 180), (-280, -180), (250, 180), (250, -180),
                (-130, 185), (90, 185), (-130, -185), (90, -185), (-20, 185), (-20, -185)]
    for k, (bx, bz) in enumerate(bolt_pos, 1):
        cyl_y(d, pl, bx, bz, 4.2, 260, 263, "DeckBolt_%02d" % k)

    # 四组轮组吊装：甲板立臂（扁平铝臂）+ 横向轮毂电机舱，舱体端面与轮组内侧相接。
    for idx, (wx, wz) in enumerate(WHEEL_POS_XZ, 1):
        side = "R" if wz > 0 else "L"
        zsign = 1 if wz > 0 else -1
        z0, z1 = sorted((zsign * 119, zsign * 141))
        poly_prism_z(d, pl, link_bar_xy((wx, 235), (wx, WHEEL_AXIS_Y), 36),
                     z0, z1, "WheelUpright_%s%d" % (side, idx))
        pz0, pz1 = sorted((zsign * 92, zsign * 142))
        cyl_z(d, pl, wx, WHEEL_AXIS_Y, 30, pz0, pz1, "HubMotorPod_%s%d" % (side, idx))
        # 立臂上端与甲板之间的加强枢轴法兰（沿Z），提高“轮—臂—车架”的连接可读性
        fz0, fz1 = sorted((zsign * 113, zsign * 147))
        cyl_z(d, pl, wx, 220, 20, fz0, fz1, "WheelArmPivot_%s%d" % (side, idx))

    return save_and_close(sw, d, "MobilityFrame", infos, body_colors={
        "FrontBumper": "#2A3540", "RearBumper": "#2A3540", "DeckBolt": SILVER,
        "WheelUpright": "#34424F",
        "HubMotorPod": "#8794A2", "WheelArmPivot": "#202B35",
        "FrontCarrierBeam": "#2A3742", "RearCarrierBeam": "#2A3742",
        "FrontBumperStay": "#8B98A5", "RearBumperStay": "#8B98A5"})


def build_lift_column(sw, infos):
    """固定在甲板上的升降外筒：经r63甲板中央升降井贯穿甲板，顶部r68橙色环承托Stage1。"""
    print("Building LiftColumn (outer lift housing, 900 mm integrated torso)...", flush=True)
    d = new_part(sw); pl = find_planes(d); cx, cz = YAW_AXIS_XZ
    cyl_y(d, pl, cx, cz, 60, 100, 438, "LiftOuterTube")
    cyl_y(d, pl, cx, cz, 76, 235, 247, "LiftBaseFlange")
    cyl_y(d, pl, cx, cz, 67, 424, 438, "LiftTopCollar")
    cyl_y(d, pl, cx, cz, 68, 438, 442, "LiftOrangeBand")
    # 外侧+导向键：提供抗转动的平面，与各级导向键构成"同心+平行"的单个移动自由度。
    box(d, pl, 94, 102, 110, 426, -5, 5, "LiftColumnGuideKey")
    for k in range(8):
        a = math.radians(k * 45.0 + 22.5)
        bx, bz = cx + 69.5 * math.cos(a), cz + 69.5 * math.sin(a)
        cyl_y(d, pl, bx, bz, 4.2, 247, 253, "LiftFlangeBolt_%02d" % (k + 1))
    return save_and_close(sw, d, "LiftColumn", infos, body_colors={
        "LiftOuterTube": "#1E2630", "LiftBaseFlange": "#303D49", "LiftTopCollar": "#28333F",
        "LiftOrangeBand": ORANGE, "LiftColumnGuideKey": ORANGE, "LiftFlangeBolt": SILVER})


def _build_lift_stage(sw, infos, name, radius, y0, y1, band_radius, band_y0, band_y1,
                      top_bearing=False):
    """一级中空套筒式升降柱；初始位置已按收拢状态建模，各级相对母级可由线性马达上移300 mm。"""
    print("Building %s (telescopic lift stage)..." % name, flush=True)
    d = new_part(sw); pl = find_planes(d); cx, cz = YAW_AXIS_XZ
    cyl_y(d, pl, cx, cz, radius, y0, y1, name[4:] + "Tube")
    cyl_y(d, pl, cx, cz, band_radius, band_y0, band_y1, name[4:] + "Band")
    # 前侧竖向导向键，既不改变圆形升降副外观识别，又为平行副提供平面。
    kx0, kx1 = cx + radius - 2.0, cx + radius + 7.0
    box(d, pl, kx0, kx1, y0 + 4, band_y0 - 2, -4, 4, name[4:] + "GuideKey")
    if top_bearing:
        cyl_y(d, pl, cx, cz, 56, 446, LIFT_TOP_BEARING_Y, "LiftTopBearing")
    return save_and_close(sw, d, name, infos, body_colors={
        name[4:] + "Tube": "#26323E", name[4:] + "Band": ORANGE if name in ("LiftStage1", "LiftStage3") else SILVER,
        name[4:] + "GuideKey": ORANGE if name == "LiftStage1" else "#AEBBC8",
        "LiftTopBearing": "#3E4B59"})


def build_lift_stage1(sw, infos):
    return _build_lift_stage(sw, infos, "LiftStage1", 51.0, 96.0, 446.0, 52.5, 432.0, 446.0)


def build_lift_stage2(sw, infos):
    return _build_lift_stage(sw, infos, "LiftStage2", 42.0, 103.0, 453.0, 43.5, 439.0, 453.0)


def build_lift_stage3(sw, infos):
    return _build_lift_stage(sw, infos, "LiftStage3", 33.0, 110.0, 460.0, 34.5, 432.0, 446.0,
                             top_bearing=True)


def build_vision_camera(sw, infos):
    """前向固定二维码/RGB相机：类似双目RGB-D横条，装在车头前挡板上，不随臂运动。"""
    print("Building VisionCamera (fixed forward QR/RGB camera)...", flush=True)
    d = new_part(sw); pl = find_planes(d)
    # 机身/前玻璃/顶部识别条
    # 注意：poly_prism_x 的输入为(y,z)；rounded_rect_local先产生(z,y)
    housing = [(331.0 + y, z) for z, y in rounded_rect_local(96, 28, 10)]
    poly_prism_x(d, pl, housing, 288.0, 313.5, "CameraHousing")
    glass = [(331.0 + y, z) for z, y in rounded_rect_local(82, 19, 8)]
    poly_prism_x(d, pl, glass, 313.5, 316.5, "CameraFrontGlass")
    box(d, pl, 292, 309, 345.0, 347.0, -28, 28, "CameraTopTrim")
    # 左右立体镜头 + 中央IR投影/测距镜头（轴线+X）
    for sign, tag in ((-1, "L"), (1, "R")):
        cyl_x(d, pl, 331, sign * 27.5, 9.4, 316.2, 320.0, "CameraLensRing_" + tag)
        cyl_x(d, pl, 331, sign * 27.5, 6.7, 318.2, 320.0, "CameraLensGlass_" + tag)
    cyl_x(d, pl, 331, 0, 5.3, 316.2, 320.0, "CameraIRRing")
    cyl_x(d, pl, 331, 0, 3.5, 318.2, 320.0, "CameraIRLens")
    cyl_x(d, pl, 336.5, 39.5, 2.0, 316.8, 318.2, "CameraStatusLED")
    # 车头前挡板上的相机底座 + 竖直相机支架（与挡板和机身实体相交）
    box(d, pl, 282, 312, 230, 246, -24, 24, "CameraBase")
    poly_prism_z(d, pl, link_bar_xy((300, 236), (300, 323), 30), -13, 13, "CameraMast")
    return save_and_close(sw, d, "VisionCamera", infos, body_colors={
        "CameraHousing": "#222C36", "CameraFrontGlass": GLASS, "CameraTopTrim": ORANGE,
        "CameraLensRing": "#9AA6B3", "CameraLensGlass": "#12324D", "CameraIRRing": "#596774",
        "CameraIRLens": "#24527A", "CameraStatusLED": GREEN, "CameraBase": "#2A3540",
        "CameraMast": "#33414E"})


def build_wrist_boom_base(sw, infos):
    """固定在J4腕轴上的伸缩臂根座：腕毂 + 方形外筒 + 橙色前箍 + 腕部近距双目相机。"""
    print("Building WristBoomBase (wrist hub + outer sleeve + wrist camera)...", flush=True)
    d = new_part(sw); pl = find_planes(d)
    bx, by = arm_joint_points()["W"]
    cyl_z(d, pl, bx, by, 27, -28, 28, "WristHub")
    for k in range(6):
        a = math.radians(k * 60 + 30)
        px, py = bx + 24.8 * math.cos(a), by + 24.8 * math.sin(a)
        for sign, tag in ((1, "R"), (-1, "L")):
            z0, z1 = sorted((sign * 28, sign * 31))
            cyl_z(d, pl, px, py, 3.2, z0, z1, "WristBolt_%s_%02d" % (tag, k + 1))
    # 方形外筒：x=bx+4..bx+80；外轮廓y=by±32,z=±34，壁厚5→内腔y=by±27,z=±29。
    x0, x1 = bx + 4, bx + 80
    box(d, pl, x0, x1, by + 27, by + 32, -34, 34, "SleeveWall_Top")
    box(d, pl, x0, x1, by - 32, by - 27, -34, 34, "SleeveWall_Bottom")
    box(d, pl, x0, x1, by - 27, by + 27, 29, 34, "SleeveWall_R")
    box(d, pl, x0, x1, by - 27, by + 27, -34, -29, "SleeveWall_L")
    # 外筒前端橙色围箍，内腔仍为±27/±29，梯形内臂从中穿出。
    x0, x1 = bx + 72, bx + 82
    box(d, pl, x0, x1, by + 27, by + 36, -38, 38, "SleeveCollar_Top")
    box(d, pl, x0, x1, by - 36, by - 27, -38, 38, "SleeveCollar_Bottom")
    box(d, pl, x0, x1, by - 27, by + 27, 29, 38, "SleeveCollar_R")
    box(d, pl, x0, x1, by - 27, by + 27, -38, -29, "SleeveCollar_L")
    # 腕部近距双目/IR相机：安装在外筒上方，光轴沿工具+X方向；FOV/俯仰需实机标定。
    cam_cy = by + 78.0
    box(d, pl, bx + 50, bx + 72, by + 30, by + 68, -14, 14, "WristCameraMount")
    housing = [(cam_cy + vy, vz) for vz, vy in rounded_rect_local(62, 28, 9)]
    poly_prism_x(d, pl, housing, bx + 48, bx + 88, "WristCameraHousing")
    for sign, tag in ((-1, "L"), (1, "R")):
        cyl_x(d, pl, cam_cy, sign * 19.5, 8.5, bx + 88.0, bx + 93.2, "WristCameraLensRing_" + tag)
        cyl_x(d, pl, cam_cy, sign * 19.5, 6.2, bx + 91.0, bx + 93.6, "WristCameraLensGlass_" + tag)
    cyl_x(d, pl, cam_cy, 0.0, 4.8, bx + 88.0, bx + 91.6, "WristCameraIRRing")
    cyl_x(d, pl, cam_cy, 0.0, 3.4, bx + 90.0, bx + 92.2, "WristCameraIRLens")
    cyl_x(d, pl, cam_cy - 8.0, 27.5, 1.8, bx + 88.0, bx + 90.5, "WristCameraLED")
    return save_and_close(sw, d, "WristBoomBase", infos, body_colors={
        "WristHub": ORANGE, "WristBolt": SILVER,
        "SleeveWall": "#1B242D", "SleeveCollar": ORANGE,
        "WristCameraMount": "#2A3540", "WristCameraHousing": "#222C36",
        "WristCameraLensRing": "#9AA6B3", "WristCameraLensGlass": "#12324D",
        "WristCameraIRRing": "#596774", "WristCameraIRLens": "#24527A",
        "WristCameraLED": GREEN})


def build_telescope_stage1(sw, infos):
    """第一级方形伸缩臂：中空铝方管，相对WristBoomBase沿+X伸出60 mm；后端始终留在外筒内。"""
    print("Building TelescopeStage1 (first telescopic boom stage)...", flush=True)
    d = new_part(sw); pl = find_planes(d)
    bx, by = arm_joint_points()["W"]
    x0, x1 = bx - 10, bx + 100
    box(d, pl, x0, x1, by + 23, by + 27, -29, 29, "Stage1Wall_Top")
    box(d, pl, x0, x1, by - 27, by - 23, -29, 29, "Stage1Wall_Bottom")
    box(d, pl, x0, x1, by - 23, by + 23, 25, 29, "Stage1Wall_R")
    box(d, pl, x0, x1, by - 23, by + 23, -29, -25, "Stage1Wall_L")
    x0, x1 = bx + 86, bx + 100
    box(d, pl, x0, x1, by + 23, by + 30, -32, 32, "Stage1Band_Top")
    box(d, pl, x0, x1, by - 30, by - 23, -32, 32, "Stage1Band_Bottom")
    box(d, pl, x0, x1, by - 23, by + 23, 25, 32, "Stage1Band_R")
    box(d, pl, x0, x1, by - 23, by + 23, -32, -25, "Stage1Band_L")
    return save_and_close(sw, d, "TelescopeStage1", infos, body_colors={
        "Stage1Wall": "#26323E", "Stage1Band": ORANGE})


def build_telescope_stage2(sw, infos):
    """第二级方形伸缩臂：相对Stage1再伸出60 mm，前端连接GripperCarriage。"""
    print("Building TelescopeStage2 (second telescopic boom stage)...", flush=True)
    d = new_part(sw); pl = find_planes(d)
    bx, by = arm_joint_points()["W"]
    x0, x1 = bx + 15, bx + 115
    box(d, pl, x0, x1, by + 19.5, by + 23, -25, 25, "Stage2Wall_Top")
    box(d, pl, x0, x1, by - 23, by - 19.5, -25, 25, "Stage2Wall_Bottom")
    box(d, pl, x0, x1, by - 19.5, by + 19.5, 21.5, 25, "Stage2Wall_R")
    box(d, pl, x0, x1, by - 19.5, by + 19.5, -25, -21.5, "Stage2Wall_L")
    x0, x1 = bx + 101, bx + 115
    box(d, pl, x0, x1, by + 19.5, by + 26, -28, 28, "Stage2Band_Top")
    box(d, pl, x0, x1, by - 26, by - 19.5, -28, 28, "Stage2Band_Bottom")
    box(d, pl, x0, x1, by - 19.5, by + 19.5, 21.5, 28, "Stage2Band_R")
    box(d, pl, x0, x1, by - 19.5, by + 19.5, -28, -21.5, "Stage2Band_L")
    return save_and_close(sw, d, "TelescopeStage2", infos, body_colors={
        "Stage2Wall": "#303D4A", "Stage2Band": SILVER})


def build_gripper_carriage(sw, infos):
    """伸缩臂末端滑架：外接适配块、横向掌梁、顶部Z向直线导轨及支座。"""
    print("Building GripperCarriage (palm + Z guide rail)...", flush=True)
    d = new_part(sw); pl = find_planes(d)
    bx, by = arm_joint_points()["W"]
    box(d, pl, bx + 104, bx + 124, by - 27, by + 27, -29, 29, "BoomAdapter")
    palm = [(by + vy, vz) for vz, vy in rounded_rect_local(236, 84, 14)]
    poly_prism_x(d, pl, palm, bx + 110, bx + 134, "GripperPalm")
    # 顶部圆形导轨沿Z，滑块在左右指上；导轨高度by+58，高于货物顶面(by+45)13 mm。
    cyl_z(d, pl, bx + 150, by + 58, 4.0, -112, 112, "JawGuideRail")
    for sign, tag in ((1, "R"), (-1, "L")):
        z0, z1 = sorted((sign * 96, sign * 106))
        box(d, pl, bx + 126, bx + 158, by + 30, by + 64, z0, z1, "RailBracket_" + tag)
        z0, z1 = sorted((sign * 112, sign * 119))
        cyl_z(d, pl, bx + 150, by + 58, 7.5, z0, z1, "RailEndCap_" + tag)
    return save_and_close(sw, d, "GripperCarriage", infos, body_colors={
        "BoomAdapter": "#3A4652", "GripperPalm": "#27323E", "JawGuideRail": SILVER,
        "RailBracket": "#34424F", "RailEndCap": ORANGE})


def _build_gripper_jaw(sw, infos, tag, sign):
    name = "GripperJaw_" + tag
    print("Building %s (independent sliding jaw)..." % name, flush=True)
    d = new_part(sw); pl = find_planes(d)
    bx, by = arm_joint_points()["W"]
    # 装配初始为张开：内侧面z=±87，内侧胶垫z=±82；每指向中心移动32 mm后胶垫贴住货物z=±50。
    z0, z1 = sorted((sign * 87, sign * 107))
    box(d, pl, bx + 134, bx + 190, by - 42, by + 52, z0, z1, "JawBody")
    z0, z1 = sorted((sign * 82, sign * 87))
    box(d, pl, bx + 152, bx + 186, by - 36, by + 36, z0, z1, "JawPad")
    z0, z1 = sorted((sign * 87, sign * 107))
    cyl_z(d, pl, bx + 150, by + 58, 9.0, z0, z1, "JawSlider")
    return save_and_close(sw, d, name, infos, body_colors={
        "JawBody": "#1B242D", "JawPad": ORANGE, "JawSlider": "#43515F"})


def build_gripper_jaw_r(sw, infos):
    return _build_gripper_jaw(sw, infos, "R", 1)


def build_gripper_jaw_l(sw, infos):
    return _build_gripper_jaw(sw, infos, "L", -1)


def build_payload_parcel(sw, infos):
    """可夹持货物箱：140×90×100 mm，宽100 mm沿夹爪Z向，初始坐在取货台上。"""
    print("Building PayloadParcel (graspable carton)...", flush=True)
    d = new_part(sw); pl = find_planes(d)
    bx, by = arm_joint_points()["W"]
    x0, x1 = bx + 134, bx + 274
    box(d, pl, x0, x1, by - 45, by + 45, -50, 50, "CartonBody")
    box(d, pl, bx + 194, bx + 214, by + 45, by + 46, -50, 50, "CartonTape")
    box(d, pl, bx + 230, bx + 264, by + 45, by + 45.8, -30, 30, "CartonLabel")
    return save_and_close(sw, d, "PayloadParcel", infos, body_colors={
        "CartonBody": "#B9895F", "CartonTape": "#E4C79F", "CartonLabel": "#F2EEE4"})


def build_pickup_stand(sw, infos):
    """固定环境件：低位取货台，台面top=by-45，正好托住货物箱底面；不与车体/夹爪干涉。"""
    print("Building PickupStand (fixed low pickup table)...", flush=True)
    d = new_part(sw); pl = find_planes(d)
    bx, by = arm_joint_points()["W"]
    top = by - 45.0
    box(d, pl, bx + 130, bx + 310, top - 20, top, -95, 95, "StandTop")
    box(d, pl, bx + 190, bx + 260, 0, top - 20, -55, 55, "StandColumn")
    box(d, pl, bx + 170, bx + 290, 0, 18, -80, 80, "StandBase")
    box(d, pl, bx + 296, bx + 310, top - 20, top + 3, -95, 95, "StandTrim")
    return save_and_close(sw, d, "PickupStand", infos, body_colors={
        "StandTop": "#5C6A78", "StandColumn": "#2B3743", "StandBase": "#26313C",
        "StandTrim": ORANGE})


def build_parts(sw):
    PARTS.mkdir(parents=True, exist_ok=True)
    infos = []
    arm = arm_joint_points()
    P2, E, W, T = arm["P2"], arm["E"], arm["W"], arm["T"]
    x0, x1, y0, y1 = W[0], W[1], P2[1], E[1]
    th4 = math.radians(STOW_ANGLES_DEG[2])
    dvec = (math.cos(th4), math.sin(th4))
    pvec = (-math.sin(th4), math.cos(th4))

    # ================= 1. MobilityFrame =================
    build_mobility_frame(sw, infos)

    # ================= 2. PowerPack（中央升降井两侧的对称电池舱） =================
    print("Building PowerPack (split battery packs beside the central lift well)...", flush=True)
    d = new_part(sw); pl = find_planes(d)
    # 原单舱会与新增的r60升降外筒相交；改为左右对称的窄电池舱，z=±72..±132，中央留出升降通道。
    for sign in (-1, 1):
        z0, z1 = sorted((sign * 72, sign * 132))
        rounded_prism_y(d, pl, -115, 115, z0, z1, 18, 92, 226, "BatteryModule_" + ("R" if sign > 0 else "L"))
    for sign, tag in ((1, "R"), (-1, "L")):
        z0, z1 = sorted((sign * 132, sign * 134.0))
        box(d, pl, -92, -34, 160, 210, z0, z1, "PowerLabel_" + tag)
        box(d, pl, -5, 42, 148, 157, z0, z1, "ChargeBar_" + tag)
    for k, (xc, zc) in enumerate(((-100, -104), (-100, 120), (100, -104), (100, 120),
                                  (-100, -80), (-100, 96), (100, -80), (100, 96)), 1):
        cyl_y(d, pl, xc, zc, 5.0, 92, 226, "PackMountBolt_%d" % k)
    save_and_close(sw, d, "PowerPack", infos, body_colors={
        "PowerLabel": ORANGE, "ChargeBar": GREEN, "PackMountBolt": SILVER})

    # ================= 3. ComputeBoard（外露计算板） =================
    print("Building ComputeBoard (exposed controller deck)...", flush=True)
    d = new_part(sw); pl = find_planes(d)
    rounded_prism_y(d, pl, -250, -85, -135, 135, 10, 263, 268, "PCB")
    for xc, zc in ((-240, -125), (-240, 125), (-95, -125), (-95, 125), (-168, -100), (-168, 100)):
        cyl_y(d, pl, xc, zc, 4.0, 260, 263, "Standoff")
    box(d, pl, -235, -208, 268, 272, -45, 45, "MCU")
    rounded_prism_y(d, pl, -204, -150, -57, 57, 10, 268, 272, "HeatsinkBase")
    for k, zz in enumerate([-50 + 12.5 * i for i in range(9)], 1):
        box(d, pl, -203, -150, 272, 288, zz - 4.5, zz + 4.5, "Fin_%02d" % k)
    box(d, pl, -248, -236, 268, 283, -122, -80, "ConnectorPower")
    box(d, pl, -248, -236, 268, 278, -64, -34, "ConnectorData")
    box(d, pl, -248, -236, 268, 277, -18, 10, "ConnectorEthernet")
    box(d, pl, -205, -165, 268, 274, 85, 118, "GPIOHeader")
    box(d, pl, -128, -101, 268, 275, 82, 112, "USBPort_A")
    box(d, pl, -128, -101, 268, 275, 112, 128, "USBPort_B")
    save_and_close(sw, d, "ComputeBoard", infos, body_colors={
        "Standoff": SILVER, "HeatsinkBase": "#4C5A67", "Fin": "#A6B2BE",
        "Connector": "#C4CED8", "GPIOHeader": "#D8B25C", "USBPort": "#1D84C9", "MCU": "#12171C"})

    # ================= 4. LiDAR =================
    print("Building LiDAR...", flush=True)
    d = new_part(sw); pl = find_planes(d)
    cyl_y(d, pl, 225, 0, 36, 260, 272, "LidarBase")
    cyl_y(d, pl, 225, 0, 29, 272, 301, "LidarBody")
    cyl_y(d, pl, 225, 0, 24, 301, 305, "LidarWindow")
    save_and_close(sw, d, "LiDAR", infos, body_colors={
        "LidarBase": "#2B3743", "LidarBody": "#222C36", "LidarWindow": GLASS})

    build_vision_camera(sw, infos)

    # ================= 5. 一体式三级升降躯干 =================
    build_lift_column(sw, infos)
    build_lift_stage1(sw, infos)
    build_lift_stage2(sw, infos)
    build_lift_stage3(sw, infos)

    # ================= 6. ArmTurret（坐落在三级升降顶轴承上） =================
    print("Building ArmTurret (compact yaw turntable + shoulder axle on lift top bearing)...", flush=True)
    d = new_part(sw); pl = find_planes(d)
    cyl_y(d, pl, YAW_AXIS_XZ[0], YAW_AXIS_XZ[1], 55, 460, 478, "Turntable")
    # 圆盘顶面的橙色状态/识别环做成实心盘（无布尔环孔；外观上形成橙色台面）
    cyl_y(d, pl, YAW_AXIS_XZ[0], YAW_AXIS_XZ[1], 45, 478, 484, "TurntableTop")
    tower_profile = [(15, 484), (55, 484), (55, 498), (75, 510), (-5, 510), (15, 498)]
    poly_prism_z(d, pl, tower_profile, -30, 30, "TurretTower")
    cyl_z(d, pl, P2[0], P2[1], 22, -54, 54, "ShoulderAxle")
    for sign, tag in ((1, "R"), (-1, "L")):
        z0, z1 = sorted((sign * 34, sign * 36))
        cyl_z(d, pl, P2[0], P2[1], 30, z0, z1, "ShoulderWasher_" + tag)
        z0, z1 = sorted((sign * 54, sign * 58))
        cyl_z(d, pl, P2[0], P2[1], 15, z0, z1, "ShoulderEndCap_" + tag)
    save_and_close(sw, d, "ArmTurret", infos, body_colors={
        "TurntableTop": ORANGE, "ShoulderAxle": SILVER, "ShoulderWasher": "#6E7B88",
        "ShoulderEndCap": ORANGE_DARK})

    # ================= 6. UpperArm =================
    print("Building UpperArm...", flush=True)
    d = new_part(sw); pl = find_planes(d)
    cyl_z(d, pl, P2[0], P2[1], 38, -34, 34, "ShoulderHub")
    for k in range(6):
        a = math.radians(k * 60 + 30)
        bx, by = P2[0] + 34.2 * math.cos(a), P2[1] + 34.2 * math.sin(a)
        for sign, tag in ((1, "R"), (-1, "L")):
            z0, z1 = sorted((sign * 34, sign * 37.4))
            cyl_z(d, pl, bx, by, 4.0, z0, z1, "ShoulderBolt_%s_%02d" % (tag, k + 1))
    for sign, tag in ((1, "R"), (-1, "L")):
        z0, z1 = sorted((sign * 18, sign * 32))
        poly_prism_z(d, pl, link_bar_xy(P2, E, 44), z0, z1, "UpperArmPlate_" + tag)
    cyl_z(d, pl, E[0], E[1], 20, -46, 46, "ElbowAxle")
    for sign, tag in ((1, "R"), (-1, "L")):
        z0, z1 = sorted((sign * 32, sign * 34))
        cyl_z(d, pl, E[0], E[1], 27, z0, z1, "ElbowWasher_" + tag)
        z0, z1 = sorted((sign * 46, sign * 50))
        cyl_z(d, pl, E[0], E[1], 14, z0, z1, "ElbowEndCap_" + tag)
    save_and_close(sw, d, "UpperArm", infos, body_colors={
        "ShoulderHub": ORANGE, "ShoulderBolt": SILVER, "ElbowAxle": SILVER,
        "ElbowWasher": "#6E7B88", "ElbowEndCap": ORANGE_DARK})

    # ================= 7. Forearm =================
    print("Building Forearm...", flush=True)
    d = new_part(sw); pl = find_planes(d)
    cyl_z(d, pl, E[0], E[1], 33, -32, 32, "ElbowHub")
    for k in range(6):
        a = math.radians(k * 60 + 30)
        bx, by = E[0] + 30.0 * math.cos(a), E[1] + 30.0 * math.sin(a)
        for sign, tag in ((1, "R"), (-1, "L")):
            z0, z1 = sorted((sign * 32, sign * 35.2))
            cyl_z(d, pl, bx, by, 3.7, z0, z1, "ElbowBolt_%s_%02d" % (tag, k + 1))
    for sign, tag in ((1, "R"), (-1, "L")):
        z0, z1 = sorted((sign * 16, sign * 28))
        poly_prism_z(d, pl, link_bar_xy(E, W, 42), z0, z1, "ForearmPlate_" + tag)
    cyl_z(d, pl, W[0], W[1], 16, -44, 44, "WristAxle")
    for sign, tag in ((1, "R"), (-1, "L")):
        z0, z1 = sorted((sign * 28, sign * 30))
        cyl_z(d, pl, W[0], W[1], 23, z0, z1, "WristWasher_" + tag)
        z0, z1 = sorted((sign * 44, sign * 48))
        cyl_z(d, pl, W[0], W[1], 11, z0, z1, "WristEndCap_" + tag)
    save_and_close(sw, d, "Forearm", infos, body_colors={
        "ElbowHub": ORANGE, "ElbowBolt": SILVER, "WristAxle": SILVER,
        "WristWasher": "#6E7B88", "WristEndCap": ORANGE_DARK})

    # ================= 8. 伸缩夹爪总成（WristBoomBase + 两节伸缩臂 + 滑架 + 左右指） =================
    # 腕轴J4后方的工具改为水平+X；旧固定开口WristGripper已拆分为独立运动件。
    build_wrist_boom_base(sw, infos)
    build_telescope_stage1(sw, infos)
    build_telescope_stage2(sw, infos)
    build_gripper_carriage(sw, infos)
    build_gripper_jaw_r(sw, infos)
    build_gripper_jaw_l(sw, infos)
    # ================= 8b. 可夹持货物与固定低位取货台 =================
    build_payload_parcel(sw, infos)
    build_pickup_stand(sw, infos)

    # ================= 9. MecanumWheel =================
    print("Building MecanumWheel...", flush=True)
    d = new_part(sw); pl = find_planes(d)
    cyl_z(d, pl, 0, 0, 55, -25, 25, "TireBody")
    cyl_z(d, pl, 0, 0, 30, -31, 31, "HubBody")
    # 45°斜置辊子：以圆角长条在端面图示化表达，非真实鼓形辊子曲面
    for k in range(10):
        phi = k * 36.0
        rr = math.radians(phi)
        cx, cy = 41.5 * math.cos(rr), 41.5 * math.sin(rr)
        poly = rounded_rect_xy(cx, cy, 46, 16, phi + 45.0, 7)
        poly_prism_z(d, pl, poly, -28, 28, "Roller_%02d" % (k + 1))
    cyl_z(d, pl, 0, 0, 15, -34, 34, "HubCap")
    save_and_close(sw, d, "MecanumWheel", infos, body_colors={
        "TireBody": "#11161B", "Roller": "#2F3842", "HubBody": "#98A4B1", "HubCap": ORANGE})

    # ================= 10. Accent =================
    print("Building Accent (lights, e-stops, brand lines)...", flush=True)
    d = new_part(sw); pl = find_planes(d)
    for sign, tag in ((1, "R"), (-1, "L")):
        z0, z1 = sorted((sign * 202.2, sign * 204.2))
        box(d, pl, -220, 220, 200, 207, z0, z1, "SideBrandRail_" + tag)
        z0, z1 = sorted((sign * 118, sign * 166))
        box(d, pl, 317.4, 320.0, 140, 152, z0, z1, "FrontStatusLight_" + tag)
        box(d, pl, -320.0, -317.4, 140, 152, z0, z1, "RearStatusLight_" + tag)
        # 两侧急停
        ez = sign * 142.0
        cyl_y(d, pl, 170, ez, 18.0, 260, 264, "EStopYellowRing_" + tag)
        cyl_y(d, pl, 170, ez, 15.0, 264, 267, "EStopBlack_" + tag)
        cyl_y(d, pl, 170, ez, 11.5, 267, 273, "EStopRed_" + tag)
    box(d, pl, 317.4, 320.0, 158, 168, -78, 78, "FrontOrangeBar")
    box(d, pl, -320.0, -317.4, 158, 168, -78, 78, "RearOrangeBar")
    # LiDAR底部绿色工作状态环
    cyl_y(d, pl, 225, 0, 31.5, 272.2, 274.0, "LidarStatusRing")
    # 计算板上的状态LED
    box_sym(d, pl, -226, -220, 268.1, 269.4, 3, "BoardLED_01")
    box_sym(d, pl, -216, -210, 268.1, 269.4, 3, "BoardLED_02")
    box_sym(d, pl, -80, -74, 268.1, 269.4, 3, "BoardLED_03")
    save_and_close(sw, d, "Accent", infos, body_colors={
        "FrontStatusLight": GREEN, "RearStatusLight": GREEN,
        "EStopYellowRing": "#F2C84B", "EStopBlack": "#1B222A", "EStopRed": "#E23B2E",
        "LidarStatusRing": GREEN, "BoardLED": GREEN})
    return infos


# ---------------------------------------------------------------------------
# 装配
# ---------------------------------------------------------------------------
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


def _ensure_part_doc(sw, asm, title):
    """确保指定零件文档已加载并让装配体重新处于活动状态（多文档时选面前使用）。"""
    docs = {d.GetTitle for d in sw.GetDocuments}
    if title not in docs:
        doc, err, warn = _open_document(sw, PARTS / title, 1)
        if doc is None:
            raise RuntimeError("重新打开零件文档失败: %s err=%s warn=%s" % (title, err, warn))
    _activate(sw, asm)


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
        _open_document(sw, path, 1)
        if _activate(sw, asm):
            try:
                comp = call(asm, "AddComponent5", str(path), 0, "", False, "", float(x), float(y), float(z))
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
    except Exception as exc:
        print("  rebuild warning:", exc, flush=True)
        return False


def read_comp_box(comp):
    try:
        return [round(float(v) * 1000.0, 2) for v in comp.GetBox(False, False)]
    except Exception:
        return None


def _component_doc(sw, comp, title):
    docs = {d.GetTitle: d for d in sw.GetDocuments}
    if title in docs:
        return docs[title]
    try:
        return prop(comp, "GetModelDoc2")
    except Exception:
        return None


def _face_is_cyl(face):
    surf = prop(face, "GetSurface")
    if surf is None:
        return None
    try:
        if not prop(surf, "IsCylinder"):
            return None
        return surf
    except Exception:
        return None


def pick_cyl_face(sw, comp, title, radius_m, axis_idx, sign=0):
    """按半径/轴向挑选圆柱面并映射到装配上下文。"""
    doc = _component_doc(sw, comp, title)
    best = None
    for body in call(doc, "GetBodies2", SW_SOLID_BODY, False) or []:
        for face in call(body, "GetFaces") or []:
            surf = _face_is_cyl(face)
            if surf is None:
                continue
            try:
                p = prop(surf, "CylinderParams")
                rr = float(p[6]); ax = [float(p[3]), float(p[4]), float(p[5])]
                if abs(rr - radius_m) > 3e-5:
                    continue
                if abs(abs(ax[axis_idx]) - 1.0) > 1e-3 or abs(ax[(axis_idx + 1) % 3]) > 1e-3 or abs(ax[(axis_idx + 2) % 3]) > 1e-3:
                    continue
                if sign and ax[axis_idx] * sign < 0:
                    continue
                ent = comp.GetCorresponding(face)
                if ent is None:
                    continue
                area = float(prop(face, "GetArea"))
                if best is None or area > best[0]:
                    best = (area, ent)
            except Exception:
                continue
    if best is None:
        raise RuntimeError("找不到圆柱面: %s r=%.3fmm axis=%d" % (title, radius_m * 1000, axis_idx))
    return best[1]


def pick_plane_face(sw, comp, title, axis_idx, sign, coord_mm, tol_mm=0.25):
    """按法向和轴向坐标挑选平面并映射到装配上下文。"""
    doc = _component_doc(sw, comp, title)
    best = None
    for body in call(doc, "GetBodies2", SW_SOLID_BODY, False) or []:
        for face in call(body, "GetFaces") or []:
            surf = prop(face, "GetSurface")
            if surf is None:
                continue
            try:
                if not prop(surf, "IsPlane"):
                    continue
                n = face.Normal
                if float(n[axis_idx]) * sign < 0.99:
                    continue
                bb = face.GetBox
                c = (bb[axis_idx] + bb[axis_idx + 3]) / 2.0 * 1000.0
                if abs(c - coord_mm) > tol_mm:
                    continue
                ent = comp.GetCorresponding(face)
                if ent is None:
                    continue
                area = float(prop(face, "GetArea"))
                if best is None or area > best[0]:
                    best = (area, ent)
            except Exception:
                continue
    if best is None:
        raise RuntimeError("找不到平面: %s axis=%d sign=%d coord=%.2f" % (title, axis_idx, sign, coord_mm))
    return best[1]


def add_mate(asm, kind, fa, fb, name, distance_mm=0.0):
    """kind='concentric'、'coincident'或'parallel'。成功返回Mate2，失败抛错。"""
    asm.ClearSelection2(True)
    if not (fa.Select2(False, 1) and fb.Select2(True, 1)):
        raise RuntimeError("配合面选择失败: " + name)
    _cnt = asm.SelectionManager.GetSelectedObjectCount2(-1)
    if _cnt != 2:
        raise RuntimeError("配合选择数不为2: %s count=%s" % (name, _cnt))
    errs = VARIANT(pythoncom.VT_BYREF | pythoncom.VT_I4, 0)
    if kind == "concentric":
        # align=CLOSEST(2)：保留初始装配位置，避免同心配合按面孔方向翻转子件。
        mate = call(asm, "AddMate5", 1, 2, False, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, False, False, 0, errs)
    elif kind == "parallel":
        mate = call(asm, "AddMate5", 3, 2, False, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, False, False, 0, errs)
    else:
        mate = call(asm, "AddMate5", 0, 2, False, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, False, False, 0, errs)
    if mate is None or errs.value not in (0, 1):
        raise RuntimeError("AddMate5失败: %s err=%s" % (name, errs.value))
    try:
        mate.Name = name
    except Exception:
        pass
    asm.ClearSelection2(True)
    return mate


def add_lock_mate(asm, ca, cb, name):
    """Lock配合：把货物刚性地锁定在夹爪滑架上，作为运动学“已夹持”约束（不是摩擦/接触）。"""
    asm.ClearSelection2(True)
    if not (ca.Select4(False, empty_callout(), False) and cb.Select4(True, empty_callout(), False)):
        raise RuntimeError("Lock配合组件选择失败: " + name)
    if asm.SelectionManager.GetSelectedObjectCount2(-1) != 2:
        raise RuntimeError("Lock配合选择数不为2: " + name)
    errs = VARIANT(pythoncom.VT_BYREF | pythoncom.VT_I4, 0)
    mate = call(asm, "AddMate5", 16, 2, False, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, False, False, 0, errs)
    if mate is None or errs.value not in (0, 1):
        raise RuntimeError("Lock配合失败: %s err=%s" % (name, errs.value))
    try:
        mate.Name = name
    except Exception:
        pass
    asm.ClearSelection2(True)
    return mate


def build_assembly(sw, centers=None):
    OUT.mkdir(parents=True, exist_ok=True)
    if centers is None:
        cp = OUT / "part_centers.json"
        centers = json.loads(cp.read_text(encoding="utf-8")) if cp.exists() else {}
    try:
        call(sw, "CloseDoc", ASM_FILE.name)
    except Exception:
        pass
    asm = call(sw, "NewDocument", TPL_ASM, 0, 0, 0)
    if asm is None:
        raise RuntimeError("新建装配失败")
    asm.ClearSelection2(True)
    comps = {}
    records = {}
    bx, by = arm_joint_points()["W"]

    def add(name, key, fixed=False, keep_doc=True):
        cx, cy, cz = centers[name]
        c = _add_component(sw, asm, PARTS / (name + ".SLDPRT"), cx * mm, cy * mm, cz * mm)
        if c is None:
            raise RuntimeError("装配添加失败: " + name)
        comps[key] = c
        if fixed:
            _fix(asm, c)
        print("  +", key, "->", call(c, "Name2"), "fixed=", fixed, flush=True)
        if not keep_doc:
            # 18个顶层组件使SW进程同时加载的零件文档增多；不参与后续取面的文档及时关闭，
            # 防止 AddComponent5 在后续组件上因文档/内存上限返回None。配合仍保留在装配中。
            try:
                call(sw, "CloseDoc", name + ".SLDPRT")
            except Exception as exc:
                print("  close part doc warning:", name, exc, flush=True)
        return c

    add("MobilityFrame", "MobilityFrame", True, keep_doc=False)
    add("PowerPack", "PowerPack", True, keep_doc=False)
    add("ComputeBoard", "ComputeBoard", True, keep_doc=False)
    add("LiDAR", "LiDAR", True, keep_doc=False)
    add("VisionCamera", "VisionCamera", True, keep_doc=False)
    add("LiftColumn", "LiftColumn", True)
    add("LiftStage1", "LiftStage1", False)
    add("LiftStage2", "LiftStage2", False)
    add("LiftStage3", "LiftStage3", False)
    add("Accent", "Accent", True, keep_doc=False)

    # Mecanum wheels: 4个轮子作为固定轮组展示，本Motion不驱动行走。
    inv = OUT / "parts_inventory.json"
    # 从零件库存里取轮子的真实包围盒中心与最低点，保证轮子底面落在 y=0。
    parts_inv = {e["name"]: e for e in json.loads(inv.read_text(encoding="utf-8"))} if inv.exists() else {}
    wbb = parts_inv.get("MecanumWheel", {}).get("bbox_mm_xyz")
    if wbb:
        wc = [(wbb[0] + wbb[3]) / 2.0, (wbb[1] + wbb[4]) / 2.0, (wbb[2] + wbb[5]) / 2.0]
        wy_axis = -wbb[1]
    else:
        wc = [0.0, 0.0, 0.0]
        wy_axis = WHEEL_RADIUS_NOM
    print("  wheel bbox center/axis-y:", wc, wy_axis, flush=True)
    for i, (x, z) in enumerate(WHEEL_POS_XZ, 1):
        # AddComponent5 以包围盒中心落位：轮轴目标为 (x,wy,z)，落位点=目标+局部bbox中心偏移
        px, py, pz = x + wc[0], wy_axis + wc[1], z + wc[2]
        c = _add_component(sw, asm, PARTS / "MecanumWheel.SLDPRT", px * mm, py * mm, pz * mm)
        if c is None:
            raise RuntimeError("MecanumWheel 添加失败")
        comps["MecanumWheel_%d" % i] = c
        _fix(asm, c)
        print("  + wheel", i, "->", call(c, "Name2"), flush=True)
    # 4个轮组共享同一个零件文档；放齐后关闭，给后续腕/夹爪组件留出文档余量。
    try:
        call(sw, "CloseDoc", "MecanumWheel.SLDPRT")
    except Exception as exc:
        print("  close wheel doc warning:", exc, flush=True)

    add("ArmTurret", "ArmTurret", False)
    add("UpperArm", "UpperArm", False)
    add("Forearm", "Forearm", False)

    mates = []
    # 三级升降：每级与母级同心（Y向圆柱）+ 前侧导向键平行，保留下来的自由度只有沿Y平移。
    # 这里不采用SolidWorks Slider Mate（AddMate5在SW2022上对此选择返回空），
    # 而用"一个同心+一个平行"等价地消除4+1个自由度，线性马达可直接驱动剩余Y向自由度。
    lift_chain = [
        ("LiftStage1", "LiftColumn", 0.060, 0.051, "LiftColumn", "LiftStage1", 102.0, 93.0),
        ("LiftStage2", "LiftStage1", 0.051, 0.042, "LiftStage1", "LiftStage2", 93.0, 84.0),
        ("LiftStage3", "LiftStage2", 0.042, 0.033, "LiftStage2", "LiftStage3", 84.0, 75.0),
    ]
    for child, parent, rp, rc, ptitle, ctitle, px, cx in lift_chain:
        fa = pick_cyl_face(sw, comps[parent], ptitle + ".SLDPRT", rp, 1)
        fb = pick_cyl_face(sw, comps[child], ctitle + ".SLDPRT", rc, 1)
        mates.append((child + "_Concentric", add_mate(asm, "concentric", fa, fb, child + "_Concentric")))
        fa = pick_plane_face(sw, comps[parent], ptitle + ".SLDPRT", 0, +1, px)
        fb = pick_plane_face(sw, comps[child], ctitle + ".SLDPRT", 0, +1, cx)
        mates.append((child + "_AntiRotation", add_mate(asm, "parallel", fa, fb, child + "_AntiRotation")))

    # J1: 回转台绕Y；三级升降顶轴承圆柱 r56 与转台 r55 同心；顶面重合成轴定位
    fa = pick_cyl_face(sw, comps["LiftStage3"], "LiftStage3.SLDPRT", 0.056, 1)
    fb = pick_cyl_face(sw, comps["ArmTurret"], "ArmTurret.SLDPRT", 0.055, 1)
    mates.append(("J1_Yaw_Cylindrical", add_mate(asm, "concentric", fa, fb, "J1_Yaw_Cylindrical")))
    fa = pick_plane_face(sw, comps["LiftStage3"], "LiftStage3.SLDPRT", 1, +1, LIFT_TOP_BEARING_Y)
    fb = pick_plane_face(sw, comps["ArmTurret"], "ArmTurret.SLDPRT", 1, -1, LIFT_TOP_BEARING_Y)
    mates.append(("J1_Yaw_Axial", add_mate(asm, "coincident", fa, fb, "J1_Yaw_Axial")))

    # J2: 肩俯仰绕Z；母件轴r22 / 子件橙色轮毂r38；母件垫圈内端面与子件轮毂端面重合
    fa = pick_cyl_face(sw, comps["ArmTurret"], "ArmTurret.SLDPRT", 0.022, 2)
    fb = pick_cyl_face(sw, comps["UpperArm"], "UpperArm.SLDPRT", 0.038, 2)
    mates.append(("J2_Shoulder_Cylindrical", add_mate(asm, "concentric", fa, fb, "J2_Shoulder_Cylindrical")))
    fa = pick_plane_face(sw, comps["ArmTurret"], "ArmTurret.SLDPRT", 2, -1, 34.0)
    fb = pick_plane_face(sw, comps["UpperArm"], "UpperArm.SLDPRT", 2, +1, 34.0)
    mates.append(("J2_Shoulder_Axial", add_mate(asm, "coincident", fa, fb, "J2_Shoulder_Axial")))

    # J3: 肘俯仰绕Z；母件UpperArm轴r20 / 子件Forearm轮毂r33；垫圈面z=32
    fa = pick_cyl_face(sw, comps["UpperArm"], "UpperArm.SLDPRT", 0.020, 2)
    fb = pick_cyl_face(sw, comps["Forearm"], "Forearm.SLDPRT", 0.033, 2)
    mates.append(("J3_Elbow_Cylindrical", add_mate(asm, "concentric", fa, fb, "J3_Elbow_Cylindrical")))
    fa = pick_plane_face(sw, comps["UpperArm"], "UpperArm.SLDPRT", 2, -1, 32.0)
    fb = pick_plane_face(sw, comps["Forearm"], "Forearm.SLDPRT", 2, +1, 32.0)
    mates.append(("J3_Elbow_Axial", add_mate(asm, "coincident", fa, fb, "J3_Elbow_Axial")))

    # 分段装配：原升降/肩肘配合已建立，先关闭不再用于后续选面的旧零件文档，
    # 再添加伸缩腕/夹爪/货物组件，避免同时打开过多零件文档导致面选择失效。
    for old_title in ("LiftColumn.SLDPRT", "LiftStage1.SLDPRT", "LiftStage2.SLDPRT",
                      "LiftStage3.SLDPRT", "ArmTurret.SLDPRT", "UpperArm.SLDPRT"):
        try:
            call(sw, "CloseDoc", old_title)
        except Exception as exc:
            print("  close old part doc warning:", old_title, exc, flush=True)
    add("WristBoomBase", "WristBoomBase", False)
    add("TelescopeStage1", "TelescopeStage1", False)
    add("TelescopeStage2", "TelescopeStage2", False)
    add("GripperCarriage", "GripperCarriage", False)
    add("GripperJaw_R", "GripperJaw_R", False)
    add("GripperJaw_L", "GripperJaw_L", False)
    add("PayloadParcel", "PayloadParcel", False, keep_doc=False)
    add("PickupStand", "PickupStand", True, keep_doc=False)

    # J4只选Forearm与WristBoomBase两面；先关闭其余新零件文档并确保这两份文档已加载。
    for temp_title in ("TelescopeStage1.SLDPRT", "TelescopeStage2.SLDPRT", "GripperCarriage.SLDPRT",
                       "GripperJaw_R.SLDPRT", "GripperJaw_L.SLDPRT"):
        try:
            call(sw, "CloseDoc", temp_title)
        except Exception as exc:
            print("  close temp part doc warning:", temp_title, exc, flush=True)
    _ensure_part_doc(sw, asm, "Forearm.SLDPRT")
    _ensure_part_doc(sw, asm, "WristBoomBase.SLDPRT")

    # J4: 腕俯仰绕Z；母件Forearm轴r16 / 子件WristBoomBase轮毂r27；垫圈面z=28
    fa = pick_cyl_face(sw, comps["Forearm"], "Forearm.SLDPRT", 0.016, 2)
    fb = pick_cyl_face(sw, comps["WristBoomBase"], "WristBoomBase.SLDPRT", 0.027, 2)
    mates.append(("J4_Wrist_Cylindrical", add_mate(asm, "concentric", fa, fb, "J4_Wrist_Cylindrical")))
    fa = pick_plane_face(sw, comps["Forearm"], "Forearm.SLDPRT", 2, -1, 28.0)
    fb = pick_plane_face(sw, comps["WristBoomBase"], "WristBoomBase.SLDPRT", 2, +1, 28.0)
    mates.append(("J4_Wrist_Axial", add_mate(asm, "coincident", fa, fb, "J4_Wrist_Axial")))
    try:
        call(sw, "CloseDoc", "Forearm.SLDPRT")
    except Exception:
        pass

    # 两节伸缩臂：每节由两块互相垂直的平面重合配合约束，只留下沿+X的平移自由度。
    # 这样Stage1可在方形外筒内滑动、Stage2可在Stage1内滑动；由单独的线性马达驱动。
    for temp_title in ("TelescopeStage1.SLDPRT", "TelescopeStage2.SLDPRT", "GripperCarriage.SLDPRT",
                       "GripperJaw_R.SLDPRT", "GripperJaw_L.SLDPRT"):
        _ensure_part_doc(sw, asm, temp_title)
    for child, parent, rp, rc, py, pz, cy, cz in (
            ("TelescopeStage1", "WristBoomBase", "Stage1", "Stage2", 27.0, 29.0, 27.0, 29.0),
            ("TelescopeStage2", "TelescopeStage1", "Stage1", "Stage2", 23.0, 25.0, 23.0, 25.0)):
        ptitle = parent + ".SLDPRT"; ctitle = child + ".SLDPRT"
        fa = pick_plane_face(sw, comps[parent], ptitle, 1, +1, by - py)
        fb = pick_plane_face(sw, comps[child], ctitle, 1, -1, by - cy)
        mates.append((child + "_Y_Guide", add_mate(asm, "coincident", fa, fb, child + "_Y_Guide")))
        fa = pick_plane_face(sw, comps[parent], ptitle, 2, -1, pz)
        fb = pick_plane_face(sw, comps[child], ctitle, 2, +1, cz)
        mates.append((child + "_Z_Guide", add_mate(asm, "coincident", fa, fb, child + "_Z_Guide")))

    # 左右夹爪：各自通过滑块与滑架顶部圆导轨同心，再用掌梁前平面做平行防转，只留下Z向滑动。
    for jaw, tag in (("GripperJaw_R", "R"), ("GripperJaw_L", "L")):
        fa = pick_cyl_face(sw, comps["GripperCarriage"], "GripperCarriage.SLDPRT", 0.004, 2)
        fb = pick_cyl_face(sw, comps[jaw], jaw + ".SLDPRT", 0.009, 2)
        mates.append((jaw + "_Rail", add_mate(asm, "concentric", fa, fb, jaw + "_Rail")))
        fa = pick_plane_face(sw, comps["GripperCarriage"], "GripperCarriage.SLDPRT", 0, +1, bx + 134.0)
        fb = pick_plane_face(sw, comps[jaw], jaw + ".SLDPRT", 0, -1, bx + 134.0)
        mates.append((jaw + "_AntiRotation", add_mate(asm, "parallel", fa, fb, jaw + "_AntiRotation")))

    # 滑架固定在第二级伸缩臂前端（适配块为刚性连接）：用Lock配合把滑架与Stage2连成一体。
    mates.append(("Carriage_On_Stage2_Fixed", add_lock_mate(asm, comps["TelescopeStage2"], comps["GripperCarriage"], "Carriage_On_Stage2_Fixed")))

    # 货物随动约束：把货物箱Lock在GripperCarriage上，代表“已经可靠夹持”的运动学状态。
    # 夹爪闭合由两只真实滑块运动到货物两侧；在真实接触/摩擦/重力求解之前，不用本Lock结果宣称抓取力足够。
    mates.append(("Payload_Held_Kinematic", add_lock_mate(asm, comps["GripperCarriage"], comps["PayloadParcel"], "Payload_Held_Kinematic")))

    print("  + mates:", [m[0] for m in mates], flush=True)
    asm.ClearSelection2(True)
    _rebuild(asm)

    inventory = []
    for key, c in comps.items():
        e = {"key": key}
        try:
            e["component_name"] = call(c, "Name2")
        except Exception:
            pass
        try:
            e["isSuppressed"] = bool(call(c, "IsSuppressed"))
        except Exception:
            pass
        try:
            e["isFixed"] = bool(call(c, "IsFixed"))
        except Exception:
            pass
        e["box_mm"] = read_comp_box(c)
        inventory.append(e)
    rc = call(asm, "SaveAs3", str(ASM_FILE), SW_SAVEAS_CURRENT, SW_SAVEAS_SILENT)
    print("Assembly saved:", ASM_FILE.exists(), ASM_FILE, "rc", rc, flush=True)
    # 中性STEP随总装一起导出，保证仅按复现命令即可得到与SLDASM同版本的STEP。
    try:
        step_path = OUT / "AGV_Cainiao_Station.step"
        step_rc = call(asm, "SaveAs3", str(step_path), 0, 1)
        print("STEP saved:", step_path.exists(), step_path, "rc", step_rc, flush=True)
    except Exception as exc:
        print("STEP export warning:", exc, flush=True)
    return asm, comps, inventory, mates


PART_BUILDERS = {
    "MobilityFrame": build_mobility_frame,
    "PowerPack": lambda sw, infos: None,  # 以下小函数不能局部重建；全量构建会生成
    "VisionCamera": build_vision_camera,
    "LiftColumn": build_lift_column,
    "LiftStage1": build_lift_stage1,
    "LiftStage2": build_lift_stage2,
    "LiftStage3": build_lift_stage3,
    "WristBoomBase": build_wrist_boom_base,
    "TelescopeStage1": build_telescope_stage1,
    "TelescopeStage2": build_telescope_stage2,
    "GripperCarriage": build_gripper_carriage,
    "GripperJaw_R": build_gripper_jaw_r,
    "GripperJaw_L": build_gripper_jaw_l,
    "PayloadParcel": build_payload_parcel,
    "PickupStand": build_pickup_stand,
}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--parts-only", action="store_true")
    ap.add_argument("--assembly-only", action="store_true")
    ap.add_argument("--only-part", choices=["MobilityFrame", "VisionCamera", "LiftColumn", "LiftStage1",
                                           "LiftStage2", "LiftStage3", "WristBoomBase", "TelescopeStage1",
                                           "TelescopeStage2", "GripperCarriage", "GripperJaw_R",
                                           "GripperJaw_L", "PayloadParcel", "PickupStand"],
                    help="只重建指定零件并更新库存/中心，用于局部改型")
    args = ap.parse_args()
    t0 = time.time()
    sw = connect(True)
    print("SolidWorks", call(sw, "RevisionNumber"), flush=True)
    OUT.mkdir(parents=True, exist_ok=True)
    if args.only_part:
        fresh = PART_BUILDERS[args.only_part](sw, [])
        invp = OUT / "parts_inventory.json"
        inv = json.loads(invp.read_text(encoding="utf-8")) if invp.exists() else []
        inv = [e for e in inv if e.get("name") != args.only_part] + [fresh]
        inv.sort(key=lambda e: e["name"])
        invp.write_text(json.dumps(inv, ensure_ascii=False, indent=2), encoding="utf-8")
        centers = {}
        for e in inv:
            bb = e["bbox_mm_xyz"]
            centers[e["name"]] = [round((bb[0] + bb[3]) / 2.0, 2),
                                  round((bb[1] + bb[4]) / 2.0, 2),
                                  round((bb[2] + bb[5]) / 2.0, 2)]
        (OUT / "part_centers.json").write_text(json.dumps(centers, ensure_ascii=False, indent=2), encoding="utf-8")
        print("only-part done in %.1fs" % (time.time() - t0), flush=True)
        return
    centers = None
    if not args.assembly_only:
        infos = build_parts(sw)
        (OUT / "parts_inventory.json").write_text(json.dumps(infos, ensure_ascii=False, indent=2), encoding="utf-8")
        centers = {}
        for e in infos:
            bb = e["bbox_mm_xyz"]
            centers[e["name"]] = [round((bb[0] + bb[3]) / 2.0, 2),
                                  round((bb[1] + bb[4]) / 2.0, 2),
                                  round((bb[2] + bb[5]) / 2.0, 2)]
        (OUT / "part_centers.json").write_text(json.dumps(centers, ensure_ascii=False, indent=2), encoding="utf-8")
    if not args.parts_only:
        asm, comps, inventory, mates = build_assembly(sw, centers)
        (OUT / "assembly_inventory.json").write_text(json.dumps(inventory, ensure_ascii=False, indent=2), encoding="utf-8")
        (OUT / "mate_summary.json").write_text(json.dumps([{"name": n, "type": str(m)} for n, m in mates], ensure_ascii=False, indent=2), encoding="utf-8")
    print("done in %.1fs" % (time.time() - t0), flush=True)


if __name__ == "__main__":
    main()
