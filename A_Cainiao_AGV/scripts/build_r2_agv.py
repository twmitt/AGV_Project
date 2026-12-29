# -*- coding: utf-8 -*-
"""AGV-A03-R2：严格按用户确认的R2概念图建模。

保留A03-R的大花纹宽胎四轮、宽低底盘、粗圆筒关节两段臂、回转台、腕部相机头光学件；
改动：
1) 大货箱不再挂在爪下，改放在机器人自己的前甲板货台（带橙色围挡）；
2) 夹爪重做为干净的直指平行两指：新掌座、圆角收尖指、橙色胶垫；
3) 删除车头前向相机，改为车头前缘下方z=0的下视相机；LiDAR保留但不计摄像头；
4) 相机总数2个模块：腕部WristCameraHead + 车头下视DownCamera；
5) 主模型直接保存为概念图的高位展开姿态（腕轴600,2250 mm），货箱Lock在货台上。
"""
from __future__ import annotations
import importlib
import json
import math
import os
import shutil
import sys
import time
from pathlib import Path
from win32com.client import VARIANT
import pythoncom

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))
import build_solidworks_model as a
import build_ref_agv as R

OUT = ROOT / "outputs" / "solidworks_r2"
PARTS = OUT / "parts"
ASM_FILE = OUT / "AGV_Cainiao_A03R2.SLDASM"
SRC = ROOT / "outputs" / "solidworks_ref"
mm = a.mm
WX, WY = R.WX, R.WY
S, L1, L2, STOW = R.S, R.L1, R.L2, R.STOW
# 腕轴在货箱正上方：夹爪中心x=395+50=445 mm，正对货箱中心；腕轴高度2250 mm
TARGET_WRIST = (395.0, 2250.0)
ARM_SHIFT_X = -90.0  # 用户确认：转台+两段臂+腕部相机头+两指整体沿-X后移90 mm

# 概念图中货箱与货台尺寸（mm）
TRAY_X0, TRAY_X1 = 210.0, 610.0
TRAY_Z = 160.0
TRAY_Y0, TRAY_Y1 = 485.0, 505.0
LIP_Y1 = 517.0
CARGO_X0, CARGO_X1 = 225.0, 485.0
CARGO_Z = 110.0
CARGO_Y0, CARGO_Y1 = 505.0, 665.0

# 车头下视相机：光轴参考点（z=0，光轴竖直向下，镜头安装高0.32 m）
DOWN_X, DOWN_Z = 545.0, 0.0
DOWN_LENS_CENTER_Y = 320.0
DOWN_GLASS_FRONT_Y = 300.0

# 夹爪：直指平行两指，保持概念图中的开启状态
FINGER_CX = WX + 50.0
FINGER_TOP = WY - 242.0
FINGER_LEN = 255.0
FINGER_BODY_Z = (196.0, 220.0)  # 右指；左指取负
FINGER_PAD_INNER_Z = 190.0


def _comgen_module():
    """加载已生成的SolidWorks类型库包装（用于SetTransformAndSolve2）。"""
    import win32com
    import win32com.gen_py
    gp = Path(r"D:\zuoye\_gen_py")
    if not gp.exists():
        raise RuntimeError("缺少COM包装生成目录: " + str(gp))
    win32com.__gen_path__ = str(gp)
    if str(gp) not in win32com.gen_py.__path__:
        win32com.gen_py.__path__.append(str(gp))
    return importlib.import_module("win32com.gen_py.83A33D31-27C5-11CE-BFD4-00400513BB57x0x30x0")


def transform_point(arr, p):
    r = arr[:9]; t = arr[9:12]
    return [p[0] * r[0] + p[1] * r[3] + p[2] * r[6] + t[0],
            p[0] * r[1] + p[1] * r[4] + p[2] * r[7] + t[1],
            p[0] * r[2] + p[1] * r[5] + p[2] * r[8] + t[2]]


def arm_pose_transforms(tx=TARGET_WRIST[0], ty=TARGET_WRIST[1]):
    """由A03-R的两段臂几何计算概念姿态变换；腕工具朝下，两指保持开启。"""
    dx, dy = tx - S[0], ty - S[1]
    r = math.hypot(dx, dy)
    c = (r*r - L1*L1 - L2*L2) / (2*L1*L2)
    if abs(c) > 1:
        raise RuntimeError("腕轴目标不可达")
    th2 = -math.acos(c); alpha = math.atan2(dy, dx)
    th1 = alpha - math.atan2(L2*math.sin(th2), L1 + L2*math.cos(th2))
    deploy = (math.degrees(th1), math.degrees(th1 + th2), -90.0)
    E_stow = (S[0] + L1*math.cos(math.radians(STOW[0])), S[1] + L1*math.sin(math.radians(STOW[0])))
    W_stow = (E_stow[0] + L2*math.cos(math.radians(STOW[1])), E_stow[1] + L2*math.sin(math.radians(STOW[1])))
    E_new = (S[0] + L1*math.cos(th1), S[1] + L1*math.sin(th1))
    W_new = (E_new[0] + L2*math.cos(th1 + th2), E_new[1] + L2*math.sin(th1 + th2))

    def xf(theta_deg, pivot_local, pivot_final):
        th = math.radians(theta_deg)
        cc, ss = math.cos(th), math.sin(th)
        txx = pivot_final[0] - (cc * pivot_local[0] - ss * pivot_local[1])
        tyy = pivot_final[1] - (ss * pivot_local[0] + cc * pivot_local[1])
        return [cc, ss, 0.0, -ss, cc, 0.0, 0.0, 0.0, 1.0, txx / 1000.0, tyy / 1000.0, 0.0, 1.0, 0.0, 0.0, 0.0]

    upper = xf(deploy[0] - STOW[0], S, S)
    fore = xf(deploy[1] - STOW[1], E_stow, E_new)
    wrist = xf(deploy[2] - STOW[2], W_stow, W_new)
    # 整条关节臂（转台+臂+腕部相机头+两指）整体沿-X后移；姿态角不变
    sh = ARM_SHIFT_X
    for item in (upper, fore, wrist):
        item[9] += sh / 1000.0
    turret = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, sh / 1000.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0]
    E_world = (E_new[0] + sh, E_new[1])
    W_world = (W_new[0] + sh, W_new[1])
    return {
        "deploy_angles_deg": deploy, "elbow_xy_mm": E_world, "wrist_axis_mm": W_world,
        "TurretBase": turret, "UpperArm": upper, "Forearm": fore, "WristCameraHead": wrist,
        "CleanFinger_R": wrist, "CleanFinger_L": wrist,
    }


def build_cargo_platform(sw, infos):
    print("Building CargoPlatform ...", flush=True)
    d = a.new_part(sw); pl = a.find_planes(d)
    # 前甲板货台：深色托盘 + 橙色低围挡，托盘上表面y=505
    a.rounded_prism_y(d, pl, TRAY_X0, TRAY_X1, -TRAY_Z, TRAY_Z, 18, TRAY_Y0, TRAY_Y1, "CargoTray")
    # 后部/中部滑枕落在甲板上，前部两只支脚落在前防撞梁顶面；不碰中间下视相机
    for sign, tag in ((1, "R"), (-1, "L")):
        z0, z1 = sorted((sign * 120, sign * 146))
        a.box(d, pl, 210, 260, 472, TRAY_Y0, z0, z1, "TraySkidRear_" + tag)
        a.box(d, pl, 430, 482, 472, TRAY_Y0, z0, z1, "TraySkidMid_" + tag)
        a.rounded_prism_y(d, pl, 485, 548, z0, z1, 9, 420, TRAY_Y0, "FrontSupport_" + tag)
    # 橙色围挡：围着货箱四周，货箱不压围挡
    a.box(d, pl, TRAY_X0, TRAY_X0 + 10, TRAY_Y1, LIP_Y1, -TRAY_Z, TRAY_Z, "LipRear")
    a.box(d, pl, TRAY_X1 - 10, TRAY_X1, TRAY_Y1, LIP_Y1, -TRAY_Z, TRAY_Z, "LipFront")
    for sign, tag in ((1, "R"), (-1, "L")):
        z0, z1 = sorted((sign * (TRAY_Z - 10), sign * TRAY_Z))
        a.box(d, pl, TRAY_X0, TRAY_X1, TRAY_Y1, LIP_Y1, z0, z1, "LipSide_" + tag)
    return a.save_and_close(sw, d, "CargoPlatform", infos, body_colors={
        "CargoTray": "#1D2A34", "TraySkidRear": "#2A3540", "TraySkidMid": "#2A3540", "FrontSupport": "#2A3540",
        "LipRear": a.ORANGE, "LipFront": a.ORANGE, "LipSide": a.ORANGE})


def build_sensor_pack(sw, infos):
    print("Building SensorPack R2 (no forward camera; LiDAR kept) ...", flush=True)
    d = a.new_part(sw); pl = a.find_planes(d)
    # 开放式计算板：转台后移后改到右后侧，避开转台（x=-480..-260,z=80..280）
    a.rounded_prism_y(d, pl, -480, -260, 80, 280, 12, 478, 484, "PCB")
    a.box(d, pl, -458, -432, 484, 488, 110, 170, "MCU")
    a.rounded_prism_y(d, pl, -423, -374, 162, 222, 8, 484, 488, "HeatsinkBase")
    for k, zz in enumerate([172 + 13 * i for i in range(8)], 1):
        a.box(d, pl, -420, -378, 488, 503, zz - 4.5, zz + 4.5, "Fin_%02d" % k)
    for k, (x0, x1, z0, z1, nm) in enumerate(((-476, -464, 96, 128, "PortA"), (-476, -464, 140, 172, "PortB"), (-476, -464, 190, 222, "PortC")), 1):
        a.box(d, pl, x0, x1, 484, 494, z0, z1, "Connector_" + nm)
    # LiDAR保留在车头左前侧；不计入2个相机模块
    a.cyl_y(d, pl, 380, -230, 52, 470, 505, "LidarBase")
    a.cyl_y(d, pl, 380, -230, 42, 505, 548, "LidarBody")
    a.cyl_y(d, pl, 380, -230, 33, 548, 556, "LidarWindow")
    return a.save_and_close(sw, d, "SensorPack", infos, body_colors={
        "PCB": "#123C33", "MCU": "#11161B", "HeatsinkBase": "#4B5966", "Fin": "#A6B2BE",
        "Connector": "#C4CED8", "LidarBase": "#2B3743", "LidarBody": "#222C36",
        "LidarWindow": a.GLASS})


def build_down_camera(sw, infos):
    print("Building DownCamera (front lip, z=0, optical axis -Y) ...", flush=True)
    d = a.new_part(sw); pl = a.find_planes(d)
    # 安装板/竖直支架：从货台前缘下方挂下来，z居中，避开两侧支脚
    a.rounded_prism_y(d, pl, 515, 580, -48, 48, 14, 478, 486, "CamMountPlate")
    a.box(d, pl, 530, 560, 350, 486, -18, 18, "CamBracket")
    # 相机本体与橙色腰环
    a.rounded_prism_y(d, pl, 515, 575, -45, 45, 18, 336, 376, "CamHousing")
    a.rounded_prism_y(d, pl, 521, 569, -34, 34, 12, 331, 337, "CamAccent")
    # 向下镜头：镜头玻璃前端y=300，光轴参考点y=320；z=0
    a.cyl_y(d, pl, DOWN_X, DOWN_Z, 27, 306, 332, "CamBarrel")
    a.cyl_y(d, pl, DOWN_X, DOWN_Z, 22, 303, 307, "CamBezel")
    a.cyl_y(d, pl, DOWN_X, DOWN_Z, 15, DOWN_GLASS_FRONT_Y, 304, "CamLensGlass")
    return a.save_and_close(sw, d, "DownCamera", infos, body_colors={
        "CamMountPlate": "#2A3540", "CamBracket": "#2A3540", "CamHousing": "#222C36",
        "CamAccent": a.ORANGE, "CamBarrel": "#3D4A56", "CamBezel": a.SILVER,
        "CamLensGlass": "#12324D"})


def build_wrist_camera_head(sw, infos):
    print("Building WristCameraHead R2 (original camera optics + clean palm) ...", flush=True)
    d = a.new_part(sw); pl = a.find_planes(d)
    cy = WY - 145.0
    # 腕毂与相机头光学件保持不变
    a.cyl_z(d, pl, WX, WY, 95, -90, 90, "WristHub")
    for sign, tag in ((1, "R"), (-1, "L")):
        z0, z1 = sorted((sign * 78, sign * 90))
        a.cyl_z(d, pl, WX, WY, 99, z0, z1, "WristRing_" + tag)
    head = [(cy + vy, vz) for vz, vy in a.rounded_rect_local(180, 120, 18)]
    a.poly_prism_x(d, pl, head, WX - 60, WX + 150, "CameraHead")
    a.box(d, pl, WX + 144, WX + 152, WY - 100, WY - 88, -72, 72, "HeadAccent")
    for zz, tag in ((-48, "L"), (48, "R")):
        a.cyl_x(d, pl, cy, zz, 26, WX + 150, WX + 158, "HeadLensRing_" + tag)
        a.cyl_x(d, pl, cy, zz, 18, WX + 154, WX + 160, "HeadLensGlass_" + tag)
    a.cyl_x(d, pl, cy, 0, 12, WX + 150, WX + 156.5, "HeadIRRing")
    a.cyl_x(d, pl, cy, 0, 8, WX + 154, WX + 159.5, "HeadIRLens")
    a.cyl_x(d, pl, WY - 180, 70, 3.0, WX + 150, WX + 153, "HeadLED")
    # 干净的夹爪掌座：横跨两指，圆角长条；橙色长槽+绿色状态灯在正面
    palm_yc = WY - 222.0
    palm_yz = [(palm_yc + vy, vz) for vz, vy in a.rounded_rect_local(440, 52, 18)]
    a.poly_prism_x(d, pl, palm_yz, WX + 15, WX + 85, "GripperPalm")
    slot_yc = WY - 235.0  # 放在相机头下缘以下，正面可清楚看到橙色长槽
    slot_yz = [(slot_yc + vy, vz) for vz, vy in a.rounded_rect_local(200, 16, 6)]
    a.poly_prism_x(d, pl, slot_yz, WX + 83, WX + 89, "PalmOrangeSlot")
    a.box(d, pl, WX + 84, WX + 89, slot_yc - 7, slot_yc + 7, 146, 162, "PalmLED")
    return a.save_and_close(sw, d, "WristCameraHead", infos, body_colors={
        "WristHub": "#1B242D", "WristRing": a.ORANGE, "CameraHead": "#222C36",
        "HeadAccent": a.ORANGE, "HeadLensRing": "#9AA6B3", "HeadLensGlass": "#12324D",
        "HeadIRRing": "#596774", "HeadIRLens": "#24527A", "HeadLED": a.GREEN,
        "GripperPalm": "#1D2731", "PalmOrangeSlot": a.ORANGE, "PalmLED": a.GREEN})


def _build_clean_finger(sw, infos, tag, sign):
    name = "CleanFinger_" + tag
    print("Building %s (straight, tapered, round tip) ..." % name, flush=True)
    d = a.new_part(sw); pl = a.find_planes(d)
    top = FINGER_TOP
    cx = FINGER_CX
    tip_r = 17.0
    tip_c = top - (FINGER_LEN - tip_r)  # down to top-255
    outline = [(cx - 26.0, top), (cx + 26.0, top), (cx + tip_r, tip_c)]
    for k in range(1, 13):
        th = math.radians(180.0 * k / 12.0)
        outline.append((cx + tip_r * math.cos(th), tip_c + tip_r * math.sin(th)))
    z0, z1 = sorted((sign * FINGER_BODY_Z[0], sign * FINGER_BODY_Z[1]))
    a.poly_prism_z(d, pl, outline, z0, z1, "FingerBody")
    pz0, pz1 = sorted((sign * FINGER_PAD_INNER_Z, sign * FINGER_BODY_Z[0]))
    a.box(d, pl, cx - 16, cx + 16, top - 220, top - 35, pz0, pz1, "FingerPad")
    cz0, cz1 = sorted((sign * 195, sign * 221))
    a.box(d, pl, cx - 29, cx + 29, top - 28, top - 4, cz0, cz1, "FingerCuff")
    return a.save_and_close(sw, d, name, infos, body_colors={
        "FingerBody": "#1A222B", "FingerPad": a.ORANGE, "FingerCuff": a.SILVER})


def build_clean_finger_r(sw, infos):
    return _build_clean_finger(sw, infos, "R", 1)


def build_clean_finger_l(sw, infos):
    return _build_clean_finger(sw, infos, "L", -1)


def build_new_parts(sw):
    print("Preparing R2 parts ...", flush=True)
    OUT.mkdir(parents=True, exist_ok=True)
    # 保留正在被PowerShell占用的_build.log，其余R2输出重建
    for child in list(OUT.iterdir()):
        if child.name == "_build.log":
            continue
        if child.is_dir():
            shutil.rmtree(child)
        else:
            child.unlink()
    PARTS.mkdir(parents=True, exist_ok=True)
    copied = ["HeavyChassis", "RuggedWheel", "TurretBase", "UpperArm", "Forearm", "BigParcel"]
    for n in copied:
        shutil.copy2(SRC / "parts" / (n + ".SLDPRT"), PARTS / (n + ".SLDPRT"))
    a.OUT = OUT; a.PARTS = PARTS; a.ASM_FILE = ASM_FILE
    a.PART_COLORS.update({
        "HeavyChassis": "#222C36", "RuggedWheel": "#11161B", "SensorPack": "#222C36",
        "TurretBase": "#1E2630", "WristCameraHead": "#1B242D", "CleanFinger_R": "#1A222B",
        "CleanFinger_L": "#1A222B", "BigParcel": "#B9895F", "CargoPlatform": "#1D2A34",
        "DownCamera": "#222C36"})
    new_infos = []
    build_cargo_platform(sw, new_infos)
    build_sensor_pack(sw, new_infos)
    build_down_camera(sw, new_infos)
    build_wrist_camera_head(sw, new_infos)
    build_clean_finger_r(sw, new_infos)
    build_clean_finger_l(sw, new_infos)
    old_infos = json.loads((SRC / "parts_inventory.json").read_text(encoding="utf-8"))
    all_infos = [e for e in old_infos if e["name"] in copied] + new_infos
    (OUT / "parts_inventory.json").write_text(json.dumps(all_infos, ensure_ascii=False, indent=2), encoding="utf-8")
    centers = {}
    for e in all_infos:
        bb = e["bbox_mm_xyz"]; centers[e["name"]] = [round((bb[0]+bb[3])/2, 3), round((bb[1]+bb[4])/2, 3), round((bb[2]+bb[5])/2, 3)]
    (OUT / "part_centers.json").write_text(json.dumps(centers, ensure_ascii=False, indent=2), encoding="utf-8")
    print("R2 new parts built:", [e["name"] for e in new_infos], flush=True)
    return all_infos, centers


def add_lock(asm, ca, cb, name):
    return a.add_lock_mate(asm, ca, cb, name)


def build_assembly(sw, infos, centers):
    print("Building R2 assembly at deployed concept pose ...", flush=True)
    mo = _comgen_module()
    try:
        sw.CloseAllDocuments(True)
    except Exception:
        pass
    # 解析计算概念姿态：夹爪中心正在货箱上方，两指保持开启（z不闭合）
    pose = arm_pose_transforms()
    wrist_xf = pose["WristCameraHead"]
    asm = a.call(sw, "NewDocument", a.TPL_ASM, 0, 0, 0)
    if asm is None:
        raise RuntimeError("新建R2总装失败")
    asm.ClearSelection2(True)
    comps = {}

    def add(name, key=None, fixed=True, keep=False, pos=None):
        key = key or name
        cx, cy, cz = pos if pos else centers[name]
        c = a._add_component(sw, asm, PARTS / (name + ".SLDPRT"), cx * mm, cy * mm, cz * mm)
        if c is None:
            raise RuntimeError("装配添加失败: " + name)
        comps[key] = c
        if fixed:
            a._fix(asm, c)
        print("  +", key, "fixed", fixed, "->", c.Name2, flush=True)
        if not keep:
            try:
                a.call(sw, "CloseDoc", name + ".SLDPRT")
            except Exception:
                pass
        return c

    add("HeavyChassis", fixed=True, keep=True)
    add("SensorPack", fixed=True)
    for i, (x, z) in enumerate(R.WHEEL_POS, 1):
        c = a._add_component(sw, asm, PARTS / "RuggedWheel.SLDPRT", x * mm, R.WHEEL_CENTER_Y * mm, z * mm)
        if c is None:
            raise RuntimeError("轮组添加失败")
        comps["RuggedWheel_%d" % i] = c; a._fix(asm, c); print("  + wheel", i, flush=True)
    try:
        a.call(sw, "CloseDoc", "RuggedWheel.SLDPRT")
    except Exception:
        pass
    add("CargoPlatform", fixed=False, keep=True)
    add("DownCamera", fixed=False, keep=True)
    add("TurretBase", fixed=False, keep=True)
    add("UpperArm", fixed=False, keep=True)
    add("Forearm", fixed=False, keep=True)
    add("WristCameraHead", fixed=False, keep=True)
    add("CleanFinger_R", fixed=False, keep=True)
    add("CleanFinger_L", fixed=False, keep=True)
    # 大货箱放在货台上：bbox中心(355,585.5,0) -> 箱体底面y=505，顶部665（胶带+1）
    add("BigParcel", fixed=False, keep=False, pos=(355.0, 585.5, 0.0))
    a._activate(sw, asm)
    # 将臂、腕、两指放到概念图的高位展开姿态
    typed_sw = mo.ISldWorks(sw._oleobj_)
    mu = mo.IMathUtility(typed_sw.GetMathUtility()._oleobj_)

    def set_xf(comp, xf):
        arr = VARIANT(pythoncom.VT_ARRAY | pythoncom.VT_R8, tuple(float(v) for v in xf))
        tr = mu.CreateTransform(arr)
        tc = mo.IComponent2(comp._oleobj_)
        ok = tc.SetTransformAndSolve2(tr)
        if not ok:
            raise RuntimeError("设置组件姿态失败: " + comp.Name2)
        print("  pose", comp.Name2, [round(float(v), 6) for v in comp.Transform2.ArrayData[9:12]], flush=True)

    set_xf(comps["TurretBase"], pose["TurretBase"])
    set_xf(comps["UpperArm"], pose["UpperArm"])
    set_xf(comps["Forearm"], pose["Forearm"])
    set_xf(comps["WristCameraHead"], wrist_xf)
    set_xf(comps["CleanFinger_R"], wrist_xf)  # 不闭合，保持开口
    set_xf(comps["CleanFinger_L"], wrist_xf)
    a._activate(sw, asm)
    # 这些零件在add()中均以keep=True打开；不再重复打开，避免多文档状态下卡住
    print("  all pose transforms done; creating mates ...", flush=True)
    mates = []
    # 转台后移90 mm后锁定到底盘（相当于固定转台，但保留可核对的位置）
    mates.append(("TurretBase_Lock", add_lock(asm, comps["HeavyChassis"], comps["TurretBase"], "TurretBase_Lock")))
    print("  + TurretBase_Lock", flush=True)
    # 既有肩/肘/腕配合
    fa = a.pick_cyl_face(sw, comps["TurretBase"], "TurretBase.SLDPRT", 0.070, 2)
    fb = a.pick_cyl_face(sw, comps["UpperArm"], "UpperArm.SLDPRT", 0.150, 2)
    mates.append(("J2_Shoulder_Cylindrical", a.add_mate(asm, "concentric", fa, fb, "J2_Shoulder_Cylindrical")))
    fa = a.pick_plane_face(sw, comps["TurretBase"], "TurretBase.SLDPRT", 2, -1, 125.0)
    fb = a.pick_plane_face(sw, comps["UpperArm"], "UpperArm.SLDPRT", 2, +1, 125.0)
    mates.append(("J2_Shoulder_Axial", a.add_mate(asm, "coincident", fa, fb, "J2_Shoulder_Axial")))
    fa = a.pick_cyl_face(sw, comps["UpperArm"], "UpperArm.SLDPRT", 0.055, 2)
    fb = a.pick_cyl_face(sw, comps["Forearm"], "Forearm.SLDPRT", 0.130, 2)
    mates.append(("J3_Elbow_Cylindrical", a.add_mate(asm, "concentric", fa, fb, "J3_Elbow_Cylindrical")))
    fa = a.pick_plane_face(sw, comps["UpperArm"], "UpperArm.SLDPRT", 2, -1, 110.0)
    fb = a.pick_plane_face(sw, comps["Forearm"], "Forearm.SLDPRT", 2, +1, 110.0)
    mates.append(("J3_Elbow_Axial", a.add_mate(asm, "coincident", fa, fb, "J3_Elbow_Axial")))
    fa = a.pick_cyl_face(sw, comps["Forearm"], "Forearm.SLDPRT", 0.050, 2)
    fb = a.pick_cyl_face(sw, comps["WristCameraHead"], "WristCameraHead.SLDPRT", 0.095, 2)
    mates.append(("J4_Wrist_Cylindrical", a.add_mate(asm, "concentric", fa, fb, "J4_Wrist_Cylindrical")))
    fa = a.pick_plane_face(sw, comps["Forearm"], "Forearm.SLDPRT", 2, -1, 90.0)
    fb = a.pick_plane_face(sw, comps["WristCameraHead"], "WristCameraHead.SLDPRT", 2, +1, 90.0)
    mates.append(("J4_Wrist_Axial", a.add_mate(asm, "coincident", fa, fb, "J4_Wrist_Axial")))
    # R2结构连接：掌座固定两指；货台固定在底盘上；货箱/下视相机固定在货台上
    for jaw in ("CleanFinger_R", "CleanFinger_L"):
        mates.append((jaw + "_PalmLock", add_lock(asm, comps["WristCameraHead"], comps[jaw], jaw + "_PalmLock")))
    mates.append(("CargoPlatform_Lock", add_lock(asm, comps["HeavyChassis"], comps["CargoPlatform"], "CargoPlatform_Lock")))
    mates.append(("BigParcel_OnDeck", add_lock(asm, comps["CargoPlatform"], comps["BigParcel"], "BigParcel_OnDeck")))
    mates.append(("DownCamera_OnDeckLip", add_lock(asm, comps["CargoPlatform"], comps["DownCamera"], "DownCamera_OnDeckLip")))
    print("  + mates:", [m[0] for m in mates], flush=True)
    asm.ClearSelection2(True); a._rebuild(asm)
    inventory = []
    for key, c in comps.items():
        e = {"key": key}
        try:
            e["component_name"] = c.Name2
        except Exception:
            pass
        try:
            e["isFixed"] = bool(c.IsFixed)
        except Exception:
            pass
        e["box_mm"] = a.read_comp_box(c)
        inventory.append(e)
    # 设计基准自检
    check = {}
    wrist = comps["WristCameraHead"]
    check["wrist_axis_mm"] = [round(v * 1000, 3) for v in transform_point(wrist.Transform2.ArrayData, [WX / 1000.0, WY / 1000.0, 0.0])]
    check["wrist_primary_lens_mm"] = [round(v * 1000, 3) for v in transform_point(wrist.Transform2.ArrayData, [(WX + 157.0) / 1000.0, (WY - 145.0) / 1000.0, 48.0 / 1000.0])]
    check["arm_deploy_angles_deg"] = [round(v, 6) for v in pose["deploy_angles_deg"]]
    check["arm_shift_x_mm"] = ARM_SHIFT_X
    check["gripper_center_x_mm"] = 355.0
    check["down_lens_ref_mm"] = [DOWN_X, DOWN_LENS_CENTER_Y, DOWN_Z]
    check["down_lens_front_y_mm"] = DOWN_GLASS_FRONT_Y
    check["cargo_box_mm"] = a.read_comp_box(comps["BigParcel"])
    check["platform_box_mm"] = a.read_comp_box(comps["CargoPlatform"])
    check["camera_module_count"] = 2
    check["lidar_is_camera"] = False
    (OUT / "design_checks.json").write_text(json.dumps(check, ensure_ascii=False, indent=2), encoding="utf-8")
    print("design_checks", json.dumps(check, ensure_ascii=False), flush=True)
    rc = a.call(asm, "SaveAs3", str(ASM_FILE), 0, 1)
    print("Assembly saved:", ASM_FILE.exists(), "rc", rc, flush=True)
    (OUT / "assembly_inventory.json").write_text(json.dumps(inventory, ensure_ascii=False, indent=2), encoding="utf-8")
    (OUT / "mate_summary.json").write_text(json.dumps([{"name": n, "type": str(m)} for n, m in mates], ensure_ascii=False, indent=2), encoding="utf-8")
    return asm, comps, inventory, mates


def main():
    t0 = time.time(); sw = a.connect(True)
    print("SolidWorks", a.call(sw, "RevisionNumber"), flush=True)
    if "--assembly-only" in sys.argv:
        infos = json.loads((OUT / "parts_inventory.json").read_text(encoding="utf-8"))
        centers = json.loads((OUT / "part_centers.json").read_text(encoding="utf-8"))
        a.OUT = OUT; a.PARTS = PARTS; a.ASM_FILE = ASM_FILE
        a.PART_COLORS.update({
            "HeavyChassis": "#222C36", "RuggedWheel": "#11161B", "SensorPack": "#222C36",
            "TurretBase": "#1E2630", "WristCameraHead": "#1B242D", "CleanFinger_R": "#1A222B",
            "CleanFinger_L": "#1A222B", "BigParcel": "#B9895F", "CargoPlatform": "#1D2A34",
            "DownCamera": "#222C36"})
        print("assembly-only using", len(infos), "existing parts", flush=True)
    else:
        infos, centers = build_new_parts(sw)
    asm, comps, inventory, mates = build_assembly(sw, infos, centers)
    print("A03-R2 done in %.1fs comps=%d mates=%d" % (time.time()-t0, len(inventory), len(mates)), flush=True)
    try:
        step = OUT / "AGV_Cainiao_A03R2.step"; src = asm.SaveAs3(str(step), 0, 1)
        print("STEP", step.exists(), step.stat().st_size if step.exists() else None, "rc", src, flush=True)
    except Exception as exc:
        print("STEP export warning", exc, flush=True)


if __name__ == "__main__":
    main()
