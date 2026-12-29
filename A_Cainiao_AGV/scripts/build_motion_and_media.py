# -*- coding: utf-8 -*-
"""成员A｜AGV-A03 伸缩夹爪抓取与高位搬运：真实10马达 SolidWorks Motion 算例与媒体。

前置：运行 build_solidworks_model.py 生成带三级升降、J1–J4同轴转动、两节腕部伸缩、
独立左右夹爪滑块的A03总装。本算例在同一个5 s时间轴内顺序驱动：
  0.15–0.80 s  左右夹爪各闭合32 mm，开口164→100 mm，胶垫到货物箱两侧；
  0.85–3.00 s  三级升降各+300 mm，肩/肘/腕展开到高位，托着货物离开低位取货台；
  2.95–3.85 s  两节腕部伸缩各+60 mm（合计+120 mm），伸出至深位；
  3.85–4.10 s  保持伸出；
  4.10–4.80 s  两节伸缩回到0，货物仍被夹持；
  4.80–5.00 s  高位保持。
定时线性/旋转马达用DistanceMotor，伸缩用单马达样条（位移-时间）实现伸出后缩回。
角度/位移读取求解后的IComponent2.Transform2/GetBox，不靠截图判断。

重要边界：货物件通过Lock配合随夹爪滑架运动，代表“已经可靠夹持”的运动学状态；
夹爪闭合是真实滑块运动，但没有接触力、摩擦、重力、柔性或抓取力校核；也没有松爪/放箱。
"""
from __future__ import annotations

import json
import math
import sys
import time
from pathlib import Path

import pythoncom
from win32com.client import VARIANT

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))
import build_solidworks_model as b  # noqa: E402
from PIL import Image  # noqa: E402

OUT = ROOT / "outputs" / "solidworks"
FRAMES = OUT / "motion_frames"
PREVIEWS = OUT / "previews"
PROFILES = OUT / "motion_profiles"
FPS = 10.0
DURATION = 5.0

JAW_START = 0.15
JAW_DURATION = 0.65
DEPLOY_START = 0.85
DEPLOY_DURATION = 2.15
TEL_EXT_START = 2.95
TEL_EXT_END = 3.85
TEL_RETRACT_START = 4.10
TEL_RETRACT_END = 4.80
TEL_PEAK_TIME = 3.97

BX, BY = b.arm_joint_points()["W"]

# 初始角见 b.STOW_ANGLES_DEG=(肩绝对,前臂绝对,腕/工具绝对)，腕部水平向前。
# 顶层目标：升降全伸后肩轴(35,1410)，腕轴(294,1845) mm，工具保持水平。
JOINTS = [
    dict(key="J2", label="肩关节", parent="ArmTurret", parent_title="ArmTurret.SLDPRT",
         child="UpperArm", child_title="UpperArm.SLDPRT",
         parent_radius=0.022, child_radius=0.038,
         delta_deg=b.DEPLOY_ANGLES_DEG[0] - b.STOW_ANGLES_DEG[0], reverse=False,
         motor="肩关节_顶层展开_顺时针"),
    dict(key="J3", label="肘关节", parent="UpperArm", parent_title="UpperArm.SLDPRT",
         child="Forearm", child_title="Forearm.SLDPRT",
         parent_radius=0.020, child_radius=0.033,
         delta_deg=(b.DEPLOY_ANGLES_DEG[1] - b.DEPLOY_ANGLES_DEG[0]) -
                   (b.STOW_ANGLES_DEG[1] - b.STOW_ANGLES_DEG[0]), reverse=True,
         motor="肘关节_顶层展开_逆时针屈曲"),
    dict(key="J4", label="腕关节", parent="Forearm", parent_title="Forearm.SLDPRT",
         child="WristBoomBase", child_title="WristBoomBase.SLDPRT",
         parent_radius=0.016, child_radius=0.027,
         # 保持工具绝对水平：腕关节须反向前臂绝对角变化-82.273°（短路径）。
         delta_deg=((b.DEPLOY_ANGLES_DEG[2] - b.STOW_ANGLES_DEG[2]) -
                    (b.DEPLOY_ANGLES_DEG[1] - b.STOW_ANGLES_DEG[1])), reverse=False,
         motor="腕关节_顶层展开_反向调平"),
]

# 三级升降：分别相对母级线性上移300 mm；母级顶面作方向参考，子级顶面作载荷参考。
LIFT_JOINTS = [
    dict(key="LiftStage1", label="一级升降", parent="LiftColumn", parent_title="LiftColumn.SLDPRT",
         child="LiftStage1", child_title="LiftStage1.SLDPRT", parent_radius=0.060, child_radius=0.051,
         parent_top_y=442.0, child_top_y=446.0, stroke_mm=300.0, reverse=False,
         motor="一级升降_定时300mm"),
    dict(key="LiftStage2", label="二级升降", parent="LiftStage1", parent_title="LiftStage1.SLDPRT",
         child="LiftStage2", child_title="LiftStage2.SLDPRT", parent_radius=0.051, child_radius=0.042,
         parent_top_y=446.0, child_top_y=453.0, stroke_mm=300.0, reverse=False,
         motor="二级升降_定时300mm"),
    dict(key="LiftStage3", label="三级升降", parent="LiftStage2", parent_title="LiftStage2.SLDPRT",
         child="LiftStage3", child_title="LiftStage3.SLDPRT", parent_radius=0.042, child_radius=0.033,
         parent_top_y=453.0, child_top_y=460.0, stroke_mm=300.0, reverse=False,
         motor="三级升降_定时300mm"),
]

# 两节伸缩臂：各+60 mm，合计工具伸出+120 mm；由同一条位移-时间样条驱动。
TELESCOPE_JOINTS = [
    dict(key="TelescopeStage1", label="一级伸缩", parent="WristBoomBase", parent_title="WristBoomBase.SLDPRT",
         child="TelescopeStage1", child_title="TelescopeStage1.SLDPRT", stroke_mm=60.0,
         parent_front_x=BX + 82.0, child_front_x=BX + 100.0, motor="一级伸缩_伸出60_保持_缩回"),
    dict(key="TelescopeStage2", label="二级伸缩", parent="TelescopeStage1", parent_title="TelescopeStage1.SLDPRT",
         child="TelescopeStage2", child_title="TelescopeStage2.SLDPRT", stroke_mm=60.0,
         parent_front_x=BX + 100.0, child_front_x=BX + 115.0, motor="二级伸缩_伸出60_保持_缩回"),
]

# 左右指各自沿Z滑动32 mm；滑架掌梁侧面法向+Z作方向参考。R反向(-Z)，L正向(+Z)。
JAWS = [
    dict(key="GripperJaw_R", label="右指", parent="GripperCarriage", parent_title="GripperCarriage.SLDPRT",
         child="GripperJaw_R", child_title="GripperJaw_R.SLDPRT", stroke_mm=32.0, sign=1,
         outer_z_mm=107.0, reverse=True, motor="右指_闭合32mm_贴紧货物"),
    dict(key="GripperJaw_L", label="左指", parent="GripperCarriage", parent_title="GripperCarriage.SLDPRT",
         child="GripperJaw_L", child_title="GripperJaw_L.SLDPRT", stroke_mm=32.0, sign=-1,
         outer_z_mm=-107.0, reverse=False, motor="左指_闭合32mm_贴紧货物"),
]

TRACKED = ["ArmTurret", "UpperArm", "Forearm", "WristBoomBase", "TelescopeStage1", "TelescopeStage2",
           "GripperCarriage", "GripperJaw_R", "GripperJaw_L", "PayloadParcel",
           "LiftStage1", "LiftStage2", "LiftStage3", "PickupStand"]


def box(comp):
    return [round(float(v) * 1000.0, 2) for v in comp.GetBox(False, False)]


def get_comps(asm):
    return {c.Name2: c for c in asm.GetComponents(False)}


def xform(comp):
    return [float(v) for v in comp.Transform2.ArrayData]


def rot_angle_z(arr):
    # IComponent2.Transform2/ArrayData 前9项为旋转矩阵、其后为平移；绕Z角取atan2(r01,r00)。
    return math.degrees(math.atan2(arr[1], arr[0]))


def wrap180(a):
    while a > 180.0:
        a -= 360.0
    while a <= -180.0:
        a += 360.0
    return a


def transform_point(arr, p):
    r = arr[:9]
    t = arr[9:12]
    x = p[0] * r[0] + p[1] * r[3] + p[2] * r[6] + t[0]
    y = p[0] * r[1] + p[1] * r[4] + p[2] * r[7] + t[1]
    z = p[0] * r[2] + p[1] * r[5] + p[2] * r[8] + t[2]
    return [x, y, z]


def center(bx):
    return [round((bx[0] + bx[3]) / 2.0, 2), round((bx[1] + bx[4]) / 2.0, 2),
            round((bx[2] + bx[5]) / 2.0, 2)]


def forward_fk(angles_abs_deg, shoulder_xy=None):
    """给定(肩绝对,前臂绝对,腕/工具绝对)和肩轴坐标，返回肩/肘/腕(米)。"""
    shoulder_xy = b.SHOULDER_XY if shoulder_xy is None else shoulder_xy
    p0 = (shoulder_xy[0] / 1000.0, shoulder_xy[1] / 1000.0)
    th2, th3, th4 = [math.radians(a) for a in angles_abs_deg]
    e = (p0[0] + b.L_UPPER / 1000.0 * math.cos(th2), p0[1] + b.L_UPPER / 1000.0 * math.sin(th2))
    w = (e[0] + b.L_FORE / 1000.0 * math.cos(th3), e[1] + b.L_FORE / 1000.0 * math.sin(th3))
    return {"shoulder": p0, "elbow": e, "wrist": w}


def set_common(data, direction_face, load_face, relative_comp, reverse):
    data.DirectionReference = direction_face
    try:
        data.ReverseDirection = bool(reverse)
    except Exception as exc:
        print("  ReverseDirection warning", exc, flush=True)
    data.RelativeComponent = relative_comp
    try:
        data.Location = load_face
    except Exception:
        pass
    ok = False
    last = None
    refs_list = [tuple([load_face]), [load_face],
                 VARIANT(pythoncom.VT_ARRAY | pythoncom.VT_VARIANT, [load_face]),
                 VARIANT(pythoncom.VT_ARRAY | pythoncom.VT_DISPATCH, [load_face])]
    for refs in refs_list:
        try:
            data.LoadReferences = refs
            ok = True
            break
        except Exception as exc:
            last = exc
    if not ok:
        raise RuntimeError("LoadReferences 设置失败: " + repr(last))


def add_distance_motor(study, name, kind, direction_face, load_face, relative_comp,
                       displacement, start, duration, reverse=False):
    """kind='linear'位移用m；kind='rotary'位移用rad（SW2022实测，不是度）。"""
    type_id = 77 if kind == "linear" else 78
    data = study.CreateDefinition(type_id)
    if data is None:
        raise RuntimeError("CreateDefinition(%d) 返回空" % type_id)
    set_common(data, direction_face, load_face, relative_comp, reverse)
    data.DistanceMotor(float(displacement), float(start), float(duration))
    feat = study.CreateFeature(data)
    if feat is None:
        raise RuntimeError("CreateFeature 返回空: " + name)
    try:
        feat.Name = name
    except Exception:
        pass
    rec = {"name": name, "type": "AEMRotationalMotor" if kind == "rotary" else "AEMLinearMotor",
           "profile": "DistanceMotor", "displacement_input": float(displacement),
           "displacement_unit": "rad" if kind == "rotary" else "m",
           "start_time_s": float(start), "duration_s": float(duration),
           "reverse_input": bool(reverse), "motor_type_readback": int(data.MotorType),
           "motion_type_readback": int(data.MotionType),
           "velocity_readback": float(data.Velocity), "magnitude_readback": float(data.Magnitude)}
    return rec


def add_spline_linear_motor(study, name, direction_face, load_face, relative_comp, csv_path):
    data = study.CreateDefinition(77)
    if data is None:
        raise RuntimeError("CreateDefinition(77) 返回空")
    set_common(data, direction_face, load_face, relative_comp, False)
    data.InterpolatedMotor(0, 0)  # 位移驱动，方案0（本机实测为分段三次平滑）
    ok = data.LoadSplineData(str(csv_path))
    if not ok:
        raise RuntimeError("LoadSplineData 失败: " + str(csv_path))
    feat = study.CreateFeature(data)
    if feat is None:
        raise RuntimeError("CreateFeature 返回空: " + name)
    try:
        feat.Name = name
    except Exception:
        pass
    return {"name": name, "type": "AEMLinearMotor", "profile": "InterpolatedMotor(displacement spline)",
            "drive_type": int(data.DriveType), "interpolation_scheme": int(data.InterpolationScheme),
            "spline_data_time_value": [float(v) for v in data.SplineData],
            "csv": str(csv_path.relative_to(ROOT)).replace("\\", "/"),
            "start_time_s": float(TEL_EXT_START), "peak_time_s": float(TEL_EXT_END),
            "hold_until_s": float(TEL_RETRACT_START), "return_time_s": float(TEL_RETRACT_END),
            "motor_type_readback": int(data.MotorType), "motion_type_readback": int(data.MotionType)}


def smoothstep(u):
    u = max(0.0, min(1.0, u))
    return u * u * (3.0 - 2.0 * u)


def write_telescope_profile(stroke_m=0.060):
    PROFILES.mkdir(parents=True, exist_ok=True)
    path = PROFILES / "telescope_each_60mm_extend_hold_return.csv"
    ts = set(round(i * 0.05, 3) for i in range(int(round(DURATION / 0.05)) + 1))
    for extra in (0.0, TEL_EXT_START, TEL_EXT_END, TEL_RETRACT_START, TEL_RETRACT_END, DURATION):
        ts.add(round(extra, 3))
    rows = []
    for t in sorted(ts):
        if t <= TEL_EXT_START:
            v = 0.0
        elif t < TEL_EXT_END:
            v = stroke_m * smoothstep((t - TEL_EXT_START) / (TEL_EXT_END - TEL_EXT_START))
        elif t <= TEL_RETRACT_START:
            v = stroke_m
        elif t < TEL_RETRACT_END:
            v = stroke_m * (1.0 - smoothstep((t - TEL_RETRACT_START) / (TEL_RETRACT_END - TEL_RETRACT_START)))
        else:
            v = 0.0
        rows.append("%.3f,%.6f" % (t, v))
    path.write_text("\n".join(rows) + "\n", encoding="utf-8", newline="\n")
    return path, rows


def wait_calculated(study, timeout=90.0):
    t0 = time.time()
    while time.time() - t0 < timeout:
        try:
            t = float(study.GetTime)
            playing = bool(study.IsPlaying)
        except Exception:
            t, playing = DURATION, False
        if t >= DURATION - 0.02 and not playing:
            return True
        time.sleep(0.15)
    return False


def normalize_motor_names(study, comps):
    """按母件/类型重新给已创建马达命名。

    SolidWorks在连续CreateFeature并立即改名时，偶尔会把一个名称留给相邻特征或忽略改名。
    因此先全部改成唯一临时名，再按 RelativeComponent + 类型 + ReverseDirection 确定目标名，
    避免中文名称冲突，也保证保存重开后的名称与驱动对象一致。
    """
    feats = list(study.GetMotionFeatures or [])
    for i, f in enumerate(feats):
        try:
            f.Name = "tmp_motor_%02d" % i
        except Exception:
            pass
    mapping = {
        ("WristBoomBase-1", "AEMLinearMotor"): "一级伸缩_伸出60_保持_缩回",
        ("TelescopeStage1-1", "AEMLinearMotor"): "二级伸缩_伸出60_保持_缩回",
        ("LiftColumn-1", "AEMLinearMotor"): "一级升降_定时300mm",
        ("LiftStage1-1", "AEMLinearMotor"): "二级升降_定时300mm",
        ("LiftStage2-1", "AEMLinearMotor"): "三级升降_定时300mm",
        ("ArmTurret-1", "AEMRotationalMotor"): "肩关节_顶层展开_顺时针",
        ("UpperArm-1", "AEMRotationalMotor"): "肘关节_顶层展开_逆时针屈曲",
        ("Forearm-1", "AEMRotationalMotor"): "腕关节_顶层展开_反向调平",
    }
    for f in feats:
        tn = f.GetTypeName2
        try:
            data = b.call(f, "GetDefinition")
            rel = data.RelativeComponent.Name2
        except Exception as exc:
            print("normalize name: GetDefinition warning", exc, flush=True)
            continue
        if rel == "GripperCarriage-1" and tn == "AEMLinearMotor":
            target = "右指_闭合32mm_贴紧货物" if bool(data.ReverseDirection) else "左指_闭合32mm_贴紧货物"
        else:
            target = mapping.get((rel, tn))
        if target is None:
            print("normalize name: unknown motor", rel, tn, flush=True)
            continue
        try:
            f.Name = target
        except Exception as exc:
            print("normalize name warning", target, exc, flush=True)
    print("normalized motor names:", [f.Name for f in feats], flush=True)


def make_gif(frame_paths, gif_path, scale=0.78):
    imgs = []
    for p in frame_paths:
        im = Image.open(p).convert("RGB")
        imgs.append(im.resize((int(im.width * scale), int(im.height * scale)), Image.LANCZOS))
    pal = imgs[len(imgs) // 2].quantize(colors=128, method=Image.Quantize.MEDIANCUT)
    frames = [im.quantize(palette=pal, dither=Image.Dither.NONE) for im in imgs]
    frames[0].save(gif_path, save_all=True, append_images=frames[1:], duration=int(1000 / FPS), loop=0, optimize=True, disposal=2)
    return gif_path


def assembly_box(comps, exclude_prefixes=()):
    boxes = []
    for name, c in comps.items():
        if any(name.startswith(p + "-") for p in exclude_prefixes):
            continue
        boxes.append(box(c))
    return [min(v[0] for v in boxes), min(v[1] for v in boxes), min(v[2] for v in boxes),
            max(v[3] for v in boxes), max(v[4] for v in boxes), max(v[5] for v in boxes)]


def box_dict(boxes):
    return {"min_x": round(boxes[0], 1), "min_y": round(boxes[1], 1), "min_z": round(boxes[2], 1),
            "max_x": round(boxes[3], 1), "max_y": round(boxes[4], 1), "max_z": round(boxes[5], 1)}


def save_preview(asm, study, t, name, size=(1400, 920)):
    study.SetTime(float(t))
    asm.ShowNamedView2("*Isometric", 7)
    asm.ViewZoomtofit2()
    time.sleep(0.35)
    bmpp = PREVIEWS / (name + ".bmp")
    asm.SaveBMP(str(bmpp), size[0], size[1])
    if bmpp.exists():
        Image.open(bmpp).convert("RGB").save(PREVIEWS / (name + ".png"))
        bmpp.unlink()
        return True
    return False


def finalize_saved_media(sw, expected_boxes):
    """重新打开已保存总装，核验初始张开姿态和10个马达仍在，并重导首帧。"""
    sw.CloseAllDocuments(True)
    errs = VARIANT(pythoncom.VT_BYREF | pythoncom.VT_I4, 0)
    warns = VARIANT(pythoncom.VT_BYREF | pythoncom.VT_I4, 0)
    asm = b.call(sw, "OpenDoc6", str(b.ASM_FILE), 2, 0, "", errs, warns)
    if asm is None:
        raise RuntimeError("重新打开总装失败: %s/%s" % (errs.value, warns.value))
    comps = get_comps(asm)
    mgr = asm.Extension.GetMotionStudyManager
    names = list(mgr.GetMotionStudyNames or [])
    study = mgr.GetMotionStudy(names[0])
    try:
        mgr.ActivateMotionStudy(names[0])
        time.sleep(0.8)
    except Exception:
        pass
    feats = list(study.GetMotionFeatures or [])
    reopen = {
        "reopened": True,
        "study_names": names,
        "feature_types": [f.GetTypeName2 for f in feats],
        "feature_names": [f.Name for f in feats],
        "motor_count": len(feats),
        "duration_s": float(study.GetDuration),
        "initial_boxes_mm": {k: box(comps[k + "-1"]) for k in expected_boxes},
    }
    asm.ShowNamedView2("*Isometric", 7)
    asm.ViewZoomtofit2()
    time.sleep(0.6)
    bmpp = PREVIEWS / "agv_stowed.bmp"
    asm.SaveBMP(str(bmpp), 1400, 920)
    if bmpp.exists():
        im = Image.open(bmpp).convert("RGB")
        im.save(PREVIEWS / "agv_stowed.png")
        im.save(FRAMES / "frame_000.png")
        bmpp.unlink()
    frame_paths = sorted(FRAMES.glob("frame_*.png"))
    gif = make_gif(frame_paths, OUT / "AGV_Motion_Demo.gif")
    reopen["gif_bytes"] = gif.stat().st_size
    reopen["gif_frames"] = len(frame_paths)
    return reopen


def main():
    FRAMES.mkdir(parents=True, exist_ok=True)
    PREVIEWS.mkdir(parents=True, exist_ok=True)
    for old in list(FRAMES.glob("frame_*")) + list(PREVIEWS.glob("*.bmp")):
        try:
            old.unlink()
        except Exception:
            pass
    sw = b.connect(True)
    asm = sw.ActiveDoc
    if asm is None or str(asm.GetTitle) != b.ASM_FILE.name:
        errs = VARIANT(pythoncom.VT_BYREF | pythoncom.VT_I4, 0)
        warns = VARIANT(pythoncom.VT_BYREF | pythoncom.VT_I4, 0)
        asm = b.call(sw, "OpenDoc6", str(b.ASM_FILE), 2, 0, "", errs, warns)
        if asm is None:
            raise RuntimeError("无法打开总装进行 Motion: %s/%s" % (errs.value, warns.value))
    comps = get_comps(asm)
    initial = {k: box(comps[k + "-1"]) for k in TRACKED}
    initial_x = {k: xform(comps[k + "-1"]) for k in TRACKED}
    initial_angle = {k: wrap180(rot_angle_z(initial_x[k])) for k in TRACKED}
    print("initial boxes:", initial, flush=True)
    print("initial angles:", initial_angle, flush=True)
    mgr = asm.Extension.GetMotionStudyManager
    names = list(mgr.GetMotionStudyNames)
    study = mgr.GetMotionStudy(names[0])
    existing = list(study.GetMotionFeatures or [])
    if existing:
        raise RuntimeError("算例已有 %d 个运动特征；请先恢复干净总装" % len(existing))
    mgr.ActivateMotionStudy(names[0])
    time.sleep(0.8)
    study = mgr.GetMotionStudy(names[0])
    try:
        study.Name = "01_伸缩夹爪抓取与高位搬运"
    except Exception as e:
        print("study rename warning", e, flush=True)
    try:
        study.Activate = True
    except Exception:
        pass
    study.SetDuration(DURATION)

    motors = []
    # 1) 闭爪：左右指各32 mm，0.15–0.80 s。
    palm_side_z = 118.0
    carriage = comps["GripperCarriage-1"]
    for j in JAWS:
        child = comps[j["child"] + "-1"]
        dir_face = b.pick_plane_face(sw, carriage, j["parent_title"], 2, +1, palm_side_z)
        load_face = b.pick_plane_face(sw, child, j["child_title"], 2, j["sign"], j["outer_z_mm"])
        rec = add_distance_motor(study, j["motor"], "linear", dir_face, load_face, carriage,
                                 j["stroke_mm"] / 1000.0, JAW_START, JAW_DURATION, j["reverse"])
        rec.update({"joint": j["key"], "label": j["label"], "stroke_mm": j["stroke_mm"],
                    "parent": j["parent"], "child": j["child"]})
        motors.append(rec)
        print("motor:", rec, flush=True)

    # 2) 升降三级：各相对母级+300 mm，0.85–3.00 s。
    for j in LIFT_JOINTS:
        parent = comps[j["parent"] + "-1"]
        child = comps[j["child"] + "-1"]
        dir_face = b.pick_plane_face(sw, parent, j["parent_title"], 1, +1, j["parent_top_y"])
        load_face = b.pick_plane_face(sw, child, j["child_title"], 1, +1, j["child_top_y"])
        rec = add_distance_motor(study, j["motor"], "linear", dir_face, load_face, parent,
                                 j["stroke_mm"] / 1000.0, DEPLOY_START, DEPLOY_DURATION, j["reverse"])
        rec.update({"joint": j["key"], "label": j["label"], "stroke_mm": j["stroke_mm"],
                    "parent": j["parent"], "child": j["child"]})
        motors.append(rec)
        print("motor:", rec, flush=True)

    # 3) 肩/肘/腕：同时展开，0.85–3.00 s；旋转位移输入为弧度。
    for j in JOINTS:
        parent = comps[j["parent"] + "-1"]
        child = comps[j["child"] + "-1"]
        dir_face = b.pick_cyl_face(sw, parent, j["parent_title"], j["parent_radius"], 2)
        load_face = b.pick_cyl_face(sw, child, j["child_title"], j["child_radius"], 2)
        delta_rad = math.radians(j["delta_deg"])
        rec = add_distance_motor(study, j["motor"], "rotary", dir_face, load_face, parent,
                                 abs(delta_rad), DEPLOY_START, DEPLOY_DURATION, j["reverse"])
        rec.update({"joint": j["key"], "label": j["label"], "delta_deg": round(j["delta_deg"], 6),
                    "delta_rad_input": round(abs(delta_rad), 8),
                    "parent": j["parent"], "child": j["child"]})
        motors.append(rec)
        print("motor:", rec, flush=True)

    # 4) 伸缩：两节各60 mm；单马达位移样条含伸出、保持、缩回。
    profile_csv, profile_rows = write_telescope_profile(0.060)
    for j in TELESCOPE_JOINTS:
        parent = comps[j["parent"] + "-1"]
        child = comps[j["child"] + "-1"]
        dir_face = b.pick_plane_face(sw, parent, j["parent_title"], 0, +1, j["parent_front_x"])
        load_face = b.pick_plane_face(sw, child, j["child_title"], 0, +1, j["child_front_x"])
        rec = add_spline_linear_motor(study, j["motor"], dir_face, load_face, parent, profile_csv)
        rec.update({"joint": j["key"], "label": j["label"], "stroke_mm": j["stroke_mm"],
                    "parent": j["parent"], "child": j["child"]})
        motors.append(rec)
        print("motor:", rec, flush=True)

    normalize_motor_names(study, comps)

    study.SetTime(0.0)
    asm.ClearSelection2(True)
    t_start = time.time()
    calc = study.Calculate
    print("Calculate ->", calc, flush=True)
    finished = wait_calculated(study)
    if not finished:
        raise RuntimeError("Motion 求解未在限时内到达 %.1f s" % DURATION)

    final = {k: box(comps[k + "-1"]) for k in TRACKED}
    final_x = {k: xform(comps[k + "-1"]) for k in TRACKED}
    final_angle = {k: wrap180(rot_angle_z(final_x[k])) for k in TRACKED}
    print("final boxes:", final, flush=True)
    print("final angles:", final_angle, flush=True)

    # 升降位移：各级包围盒Y向上边实测，理论绝对上移+300/+600/+900 mm。
    lift_checks = {}
    for j, nominal_abs in zip(LIFT_JOINTS, (300.0, 600.0, 900.0)):
        k = j["key"]
        dy_min = final[k][1] - initial[k][1]
        dy_max = final[k][4] - initial[k][4]
        lift_checks[k] = {"initial_box_mm": initial[k], "final_box_mm": final[k],
                          "dy_min_mm": round(dy_min, 3), "dy_max_mm": round(dy_max, 3),
                          "expected_absolute_lift_mm": nominal_abs}
        if abs(dy_min - nominal_abs) > 1.5 or abs(dy_max - nominal_abs) > 1.5:
            raise RuntimeError("%s 升降位移错误: dy_min=%.2f dy_max=%.2f exp=%.2f" % (
                k, dy_min, dy_max, nominal_abs))
    print("lift checks:", json.dumps(lift_checks, ensure_ascii=False, indent=2), flush=True)

    # 姿态：腕轮毂/相机座最终绝对角应回到水平0°，前臂/上臂按新IK展开。
    expected_abs = list(b.DEPLOY_ANGLES_DEG)
    expected_angle = {"ArmTurret": 0.0,
                      "UpperArm": wrap180(expected_abs[0] - b.STOW_ANGLES_DEG[0]),
                      "Forearm": wrap180(expected_abs[1] - b.STOW_ANGLES_DEG[1]),
                      "WristBoomBase": wrap180(expected_abs[2] - b.STOW_ANGLES_DEG[2])}
    angle_checks = {}
    for k in ("ArmTurret", "UpperArm", "Forearm", "WristBoomBase"):
        got = wrap180(final_angle[k] - initial_angle[k])
        exp = wrap180(expected_angle[k])
        diff = wrap180(got - exp)
        angle_checks[k] = {"initial_deg": round(initial_angle[k], 3), "final_deg": round(final_angle[k], 3),
                           "delta_deg": round(got, 3), "expected_delta_deg": round(exp, 3), "diff_deg": round(diff, 3)}
        if abs(diff) > 1.5:
            raise RuntimeError("%s 转动错误: got %.2f exp %.2f" % (k, got, exp))
    print("angle checks:", json.dumps(angle_checks, ensure_ascii=False, indent=2), flush=True)

    # 腕部相机镜头中心：初始建模坐标(local)经WristBoomBase变换；部署后应随腕到(387.2,1923) mm。
    camera_local = [(BX + 93.2) / 1000.0, (BY + 78.0) / 1000.0, 0.0]
    camera_final = transform_point(final_x["WristBoomBase"], camera_local)
    camera_final_mm = [v * 1000.0 for v in camera_final]
    camera_expected = [294.0 + 93.2, 1845.0 + 78.0, 0.0]
    cam_err = math.sqrt(sum((camera_final_mm[i] - camera_expected[i]) ** 2 for i in range(3)))
    wrist_final = forward_fk(b.DEPLOY_ANGLES_DEG, b.SHOULDER_FULL_LIFT_XY)
    print("camera final mm:", [round(v * 1000, 2) for v in camera_final], "expected", camera_expected, "err", round(cam_err, 3), flush=True)

    # 终点闭爪与货物两侧的接触间隙。
    parcel = final["PayloadParcel"]
    jaw_r, jaw_l = final["GripperJaw_R"], final["GripperJaw_L"]
    grip_checks = {
        "jaw_open_pad_inner_span_mm": 164.0,
        "jaw_closed_pad_inner_span_mm": round(jaw_r[2] - jaw_l[5], 3),
        "parcel_width_z_mm": round(parcel[5] - parcel[2], 3),
        "right_pad_to_parcel_gap_mm": round(jaw_r[2] - parcel[5], 3),
        "left_pad_to_parcel_gap_mm": round(parcel[2] - jaw_l[5], 3),
        "jaw_R_dz_mm": round(jaw_r[2] - initial["GripperJaw_R"][2], 3),
        "jaw_L_dz_mm": round(jaw_l[5] - initial["GripperJaw_L"][5], 3),
        "expected_jaw_R_dz_mm": -32.0, "expected_jaw_L_dz_mm": 32.0,
    }
    print("grip checks:", grip_checks, flush=True)
    if abs(grip_checks["right_pad_to_parcel_gap_mm"]) > 0.2 or abs(grip_checks["left_pad_to_parcel_gap_mm"]) > 0.2:
        raise RuntimeError("闭爪后胶垫没有贴到货物两侧: %s" % grip_checks)
    if abs(grip_checks["jaw_R_dz_mm"] + 32.0) > 0.5 or abs(grip_checks["jaw_L_dz_mm"] - 32.0) > 0.5:
        raise RuntimeError("夹爪闭合行程错误: %s" % grip_checks)

    # 伸缩峰值采样：3.97 s。腕部整体已被升降/关节臂抬高并前移，因此伸缩位移必须减去
    # WristBoomBase的位移，用“相对腕座/相对上一级”的坐标检查，不能拿绝对x直接减初始x。
    study.SetTime(TEL_PEAK_TIME)
    ext = {k: box(comps[k + "-1"]) for k in TRACKED}
    ext_center = {k: center(ext[k]) for k in ("PayloadParcel", "GripperCarriage")}
    init_center = {k: center(initial[k]) for k in ("PayloadParcel", "GripperCarriage")}
    tel_checks = {
        "peak_sample_time_s": TEL_PEAK_TIME,
        "stage1_dx_mm": round((ext["TelescopeStage1"][0] - ext["WristBoomBase"][0]) -
                              (initial["TelescopeStage1"][0] - initial["WristBoomBase"][0]), 3),
        "stage2_dx_relative_to_stage1_mm": round((ext["TelescopeStage2"][0] - ext["TelescopeStage1"][0]) -
                                                 (initial["TelescopeStage2"][0] - initial["TelescopeStage1"][0]), 3),
        "stage2_dx_mm": round((ext["TelescopeStage2"][0] - ext["WristBoomBase"][0]) -
                              (initial["TelescopeStage2"][0] - initial["WristBoomBase"][0]), 3),
        "carriage_dx_relative_to_wrist_mm": round((ext["GripperCarriage"][0] - ext["WristBoomBase"][0]) -
                                                  (initial["GripperCarriage"][0] - initial["WristBoomBase"][0]), 3),
        "parcel_extension_dx_vs_final_retracted_mm": round(ext_center["PayloadParcel"][0] - center(final["PayloadParcel"])[0], 3),
        "parcel_center_at_peak_mm": ext_center["PayloadParcel"],
        "parcel_box_at_peak_mm": ext["PayloadParcel"],
        "parcel_carrier_offset_initial_mm": round(init_center["PayloadParcel"][0] - init_center["GripperCarriage"][0], 3),
        "parcel_carrier_offset_peak_mm": round(ext_center["PayloadParcel"][0] - ext_center["GripperCarriage"][0], 3),
        "expected_stage1_dx_mm": 60.0, "expected_stage2_dx_mm": 120.0,
        "expected_stage2_dx_relative_to_stage1_mm": 60.0,
        "expected_parcel_extension_dx_mm": 120.0,
    }
    print("telescope checks:", tel_checks, flush=True)
    if abs(tel_checks["stage1_dx_mm"] - 60.0) > 1.0 or abs(tel_checks["stage2_dx_mm"] - 120.0) > 1.0:
        raise RuntimeError("伸缩行程错误: %s" % tel_checks)
    if abs(tel_checks["stage2_dx_relative_to_stage1_mm"] - 60.0) > 1.0:
        raise RuntimeError("第二级相对第一级伸缩行程错误: %s" % tel_checks)
    if abs(tel_checks["carriage_dx_relative_to_wrist_mm"] - 120.0) > 1.2:
        raise RuntimeError("夹爪滑架没有随伸缩臂前伸: %s" % tel_checks)
    if abs(tel_checks["parcel_extension_dx_vs_final_retracted_mm"] - 120.0) > 1.2:
        raise RuntimeError("货物没有随伸缩臂一起前伸: %s" % tel_checks)
    if abs(tel_checks["parcel_carrier_offset_peak_mm"] - tel_checks["parcel_carrier_offset_initial_mm"]) > 0.5:
        raise RuntimeError("货物与滑架的随动相对位置发生变化: %s" % tel_checks)

    # 终点缩回姿态：两级应回到初始0位移，货物位于高位(498,1845,0)。
    retract_checks = {
        "final_stage1_dx_relative_to_wrist_mm": round((final["TelescopeStage1"][0] - final["WristBoomBase"][0]) -
                                                     (initial["TelescopeStage1"][0] - initial["WristBoomBase"][0]), 3),
        "final_stage2_dx_relative_to_wrist_mm": round((final["TelescopeStage2"][0] - final["WristBoomBase"][0]) -
                                                     (initial["TelescopeStage2"][0] - initial["WristBoomBase"][0]), 3),
        "final_parcel_center_mm": center(final["PayloadParcel"]),
        "final_carriage_center_mm": center(final["GripperCarriage"]),
        "expected_final_parcel_center_mm": [498.0, 1845.0, 0.0],
    }
    print("retract checks:", retract_checks, flush=True)
    if abs(retract_checks["final_stage1_dx_relative_to_wrist_mm"]) > 0.6 or abs(retract_checks["final_stage2_dx_relative_to_wrist_mm"]) > 0.6:
        raise RuntimeError("伸缩没有缩回到初始位置: %s" % retract_checks)
    if abs(retract_checks["final_parcel_center_mm"][0] - 498.0) > 1.5 or abs(retract_checks["final_parcel_center_mm"][1] - 1845.0) > 1.5:
        raise RuntimeError("终点货物不在预期高位: %s" % retract_checks)
    if abs(ext_center["PayloadParcel"][1] - 1845.0) > 1.5:
        raise RuntimeError("峰值伸出时货物不在高位: %s" % ext_center)

    # 总体包络：机器人不含货物与取货台；搬运包络含货物但不含取货台。
    study.SetTime(0.0)
    stowed_robot = assembly_box(comps, exclude_prefixes=("PayloadParcel", "PickupStand"))
    study.SetTime(TEL_PEAK_TIME)
    ext_carried = assembly_box(comps, exclude_prefixes=("PickupStand",))
    ext_robot = assembly_box(comps, exclude_prefixes=("PayloadParcel", "PickupStand"))
    study.SetTime(DURATION)
    final_carried = assembly_box(comps, exclude_prefixes=("PickupStand",))
    final_robot = assembly_box(comps, exclude_prefixes=("PayloadParcel", "PickupStand"))
    print("overall boxes stowed robot:", stowed_robot, "ext carried:", ext_carried, "final carried:", final_carried, flush=True)

    # 求解后的关键姿态预览（先保存BMP再转PNG）。
    for t, name in ((0.0, "agv_stowed"), (JAW_START + JAW_DURATION + 0.02, "agv_grasp_closed"),
                    (TEL_PEAK_TIME, "agv_deployed"), (DURATION, "agv_carried_retracted")):
        study.SetTime(float(t))
        asm.ShowNamedView2("*Isometric", 7)
        asm.ViewZoomtofit2()
        time.sleep(0.35)
        bmpp = PREVIEWS / (name + ".bmp")
        try:
            asm.SaveBMP(str(bmpp), 1400, 920)
            if bmpp.exists():
                Image.open(bmpp).convert("RGB").save(PREVIEWS / (name + ".png"))
                bmpp.unlink()
        except Exception as e:
            print("preview err", name, e, flush=True)

    # 逐帧导出并用求解后位姿生成GIF。
    samples = []
    frame_paths = []
    nframes = int(round(DURATION * FPS)) + 1
    for i in range(nframes):
        t = min(DURATION, i / FPS)
        study.SetTime(t)
        asm.ShowNamedView2("*Isometric", 7)
        asm.ViewZoomtofit2()
        time.sleep(0.12)
        bmpp = FRAMES / ("frame_%03d.bmp" % i)
        asm.SaveBMP(str(bmpp), 1400, 920)
        if not bmpp.exists():
            raise RuntimeError("SaveBMP 失败 at frame %d" % i)
        png = FRAMES / ("frame_%03d.png" % i)
        Image.open(bmpp).convert("RGB").save(png)
        bmpp.unlink()
        frame_paths.append(png)
        if i in (0, 8, 10, 20, 30, 38, 40, 48, 50):
            samples.append({"t_s": round(t, 2),
                            "parcel_center_mm": center(box(comps["PayloadParcel-1"])),
                            "jaw_R_box_mm": box(comps["GripperJaw_R-1"]),
                            "jaw_L_box_mm": box(comps["GripperJaw_L-1"]),
                            "stage1_box_mm": box(comps["TelescopeStage1-1"]),
                            "stage2_box_mm": box(comps["TelescopeStage2-1"]),
                            "z_rot_deg": {k: round(wrap180(rot_angle_z(xform(comps[k + "-1"]))), 2)
                                          for k in ("UpperArm", "Forearm", "WristBoomBase")}})
    gif = make_gif(frame_paths, OUT / "AGV_Motion_Demo.gif")
    print("GIF:", gif, gif.stat().st_size, flush=True)

    study.SetTime(0.0)
    asm.ShowNamedView2("*Isometric", 7)
    asm.ViewZoomtofit2()
    time.sleep(0.3)
    asm.ClearSelection2(True)
    save_rc = asm.SaveAs3(str(b.ASM_FILE), 0, 1)
    reopen_info = finalize_saved_media(sw, TRACKED)

    report = {
        "solidworks_revision": str(b.call(sw, "RevisionNumber")),
        "motion_study": "01_伸缩夹爪抓取与高位搬运",
        "study_type": ("10个马达：3个AEMRotationalMotor（肩J2/肘J3/腕J4反向调平）+7个AEMLinearMotor"
                       "（升降3、左右夹爪2、两节伸缩2）；J1回转台保留自由度但本算例不驱动"),
        "duration_s": DURATION, "fps": FPS, "frame_count": len(frame_paths), "solve_count": 1,
        "solve_wall_time_s": round(time.time() - t_start, 2),
        "calculate_return": str(calc), "finished_at_duration": bool(finished),
        "timeline": [
            {"phase": "jaws_close", "start_s": JAW_START, "end_s": JAW_START + JAW_DURATION, "motion": "左右指各向中心32 mm"},
            {"phase": "lift_and_arm", "start_s": DEPLOY_START, "end_s": DEPLOY_START + DEPLOY_DURATION,
             "motion": "三级升降各+300 mm；肩/肘展开，腕反向调平使工具水平"},
            {"phase": "telescope_extend", "start_s": TEL_EXT_START, "end_s": TEL_EXT_END, "motion": "两节各+60 mm，合计+120 mm"},
            {"phase": "telescope_hold", "start_s": TEL_EXT_END, "end_s": TEL_RETRACT_START, "motion": "保持伸出"},
            {"phase": "telescope_retract", "start_s": TEL_RETRACT_START, "end_s": TEL_RETRACT_END, "motion": "两节收回0"},
            {"phase": "hold_carried", "start_s": TEL_RETRACT_END, "end_s": DURATION, "motion": "高位保持夹持"},
        ],
        "motors": motors, "telescope_profile_csv": str(profile_csv.relative_to(ROOT)).replace("\\", "/"),
        "telescope_profile_rows_time_value": profile_rows,
        "initial_boxes_mm": initial, "final_boxes_mm": final,
        "initial_transforms": {k: [round(v, 8) for v in initial_x[k]] for k in ("UpperArm", "Forearm", "WristBoomBase", "TelescopeStage1", "TelescopeStage2", "GripperCarriage", "GripperJaw_R", "GripperJaw_L", "PayloadParcel")},
        "final_transforms": {k: [round(v, 8) for v in final_x[k]] for k in ("UpperArm", "Forearm", "WristBoomBase", "TelescopeStage1", "TelescopeStage2", "GripperCarriage", "GripperJaw_R", "GripperJaw_L", "PayloadParcel")},
        "initial_z_rot_deg": {k: round(v, 3) for k, v in initial_angle.items() if k in ("ArmTurret", "UpperArm", "Forearm", "WristBoomBase")},
        "final_z_rot_deg": {k: round(v, 3) for k, v in final_angle.items() if k in ("ArmTurret", "UpperArm", "Forearm", "WristBoomBase")},
        "angle_checks": angle_checks, "lift_checks": lift_checks, "grip_checks": grip_checks,
        "telescope_checks": tel_checks, "retract_checks": retract_checks,
        "wrist_camera_lens_initial_model_mm": [round(v * 1000.0, 2) for v in camera_local],
        "wrist_camera_lens_final_measured_mm": [round(v * 1000.0, 2) for v in camera_final],
        "wrist_camera_lens_final_expected_mm": camera_expected,
        "wrist_camera_lens_error_mm": round(cam_err, 3),
        "wrist_axis_fk_mm": {k: [round(v * 1000.0, 2) for v in wrist_final[k]] for k in ("shoulder", "elbow", "wrist")},
        "stowed_robot_box_mm": box_dict(stowed_robot),
        "extended_robot_box_mm": box_dict(ext_robot),
        "final_robot_box_mm": box_dict(final_robot),
        "extended_carried_box_mm": box_dict(ext_carried),
        "final_carried_box_mm": box_dict(final_carried),
        "samples": samples,
        "asserts_passed": True, "saved_rc": save_rc, "reopen_check": reopen_info,
        "note": ("本算例是带时间表的运动学驱动：DistanceMotor（线性单位m，旋转单位rad）和一条两节伸缩用位移样条。"
                 "夹爪闭合是真实左右滑块运动，但货物件从t=0起用Lock配合与GripperCarriage刚性连接，代表'已经夹持'的运动学随动；"
                 "并不证明摩擦/夹持力足够，也没有重力、接触、柔性、间隙、实际电机/传动动力学或碰撞检测。"
                 "本算例只演示低位取货台抓取（合爪）→举高展开→腕部伸缩伸出→收回；没有松爪、放箱、货架放置或完整取放闭环。"
                 "腕部相机随WristBoomBase运动，本报告只核对结构运动位置，不含FOV/分辨率/标定或识别算法验证。"),
    }
    (OUT / "motion_report.json").write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
    print(json.dumps(report, ensure_ascii=False, indent=2)[:7000], flush=True)


if __name__ == "__main__":
    main()
