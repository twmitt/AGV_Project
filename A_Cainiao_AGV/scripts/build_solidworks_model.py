# -*- coding: utf-8 -*-
"""成员A｜SolidWorks 2022 COM 公共函数库（仅保留给 A04-L 构建脚本导入）。

本文件只提供 SW COM 连接、几何原语、颜色/保存与配合/选面工具；
旧 A03 建模入口与零件/装配构建函数已移除，不生成 outputs/solidworks 下的旧模型。
A04-L Rev.2 请运行 build_tote_agv.py / build_tote_motion.py；方案图运行 build_tote_figures.py。

坐标：X 向前、Y 向上、Z 向右，长度内部用 m。
"""

from __future__ import annotations

import json
import math
from pathlib import Path

import pythoncom
import win32com.client
from win32com.client import VARIANT

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "outputs" / "solidworks"
PARTS = OUT / "parts"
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



if __name__ == "__main__":
    raise SystemExit("A03 建模入口已删除：本文件仅作 SW COM 公共函数库；"
                     "A04-L Rev.2 请运行 python scripts/build_tote_agv.py。")
