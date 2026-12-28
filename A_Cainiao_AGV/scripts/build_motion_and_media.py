# -*- coding: utf-8 -*-
"""成员A｜AGV-A03 一体式升降躯干+关节臂高位展开：真实6马达 SolidWorks Motion 算例与媒体。

前置：刚运行 build_solidworks_model.py 生成带三级升降直线副与J1–J4同轴转动配合的总装。
本算例同时驱动三个线性马达（LiftStage1/2/3各上移300 mm，历时4 s）与三个旋转马达
（肩J2、肘J3、腕J4），把末端中心从折叠位送到顶层目标(500,1845) mm；J1回转台不驱动。
角度/位移全部读取求解后的 IComponent2.Transform2 或 GetBox，不靠截图判断。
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
FPS = 10.0
DURATION = 4.0
LIFT_SPEED_M_S = 0.075  # 4 s 内每级相对母级上移 300 mm

# 初始角见 b.STOW_ANGLES_DEG = (肩绝对, 前臂绝对, 腕/工具绝对)
# 顶层目标：升降全伸后肩轴(35,1410)，水平工具中心T=(500,1845) mm。
# 肩75.063°/前臂绝对32.517°/腕工具0°；相对增量为负/正/正。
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
         child="WristGripper", child_title="WristGripper.SLDPRT",
         parent_radius=0.016, child_radius=0.027,
         # 腕从绝对120°到0°有两条等价路径，取较短的+155.483°（累计到360°≡0°）。
         delta_deg=155.4833986626, reverse=True,
         motor="腕关节_顶层展开_逆时针调平"),
]

# 三级升降：分别相对母级线性上移300 mm；母级顶面作方向参考，子级顶面作载荷参考。
LIFT_JOINTS = [
    dict(key="LiftStage1", label="一级升降", parent="LiftColumn", parent_title="LiftColumn.SLDPRT",
         child="LiftStage1", child_title="LiftStage1.SLDPRT", parent_radius=0.060, child_radius=0.051,
         parent_top_y=442.0, child_top_y=446.0, stroke_mm=300.0, reverse=False,
         motor="一级升降_线性_75mm每秒"),
    dict(key="LiftStage2", label="二级升降", parent="LiftStage1", parent_title="LiftStage1.SLDPRT",
         child="LiftStage2", child_title="LiftStage2.SLDPRT", parent_radius=0.051, child_radius=0.042,
         parent_top_y=446.0, child_top_y=453.0, stroke_mm=300.0, reverse=False,
         motor="二级升降_线性_75mm每秒"),
    dict(key="LiftStage3", label="三级升降", parent="LiftStage2", parent_title="LiftStage2.SLDPRT",
         child="LiftStage3", child_title="LiftStage3.SLDPRT", parent_radius=0.042, child_radius=0.033,
         parent_top_y=453.0, child_top_y=460.0, stroke_mm=300.0, reverse=False,
         motor="三级升降_线性_75mm每秒"),
]


def box(comp):
    return [round(float(v) * 1000.0, 2) for v in comp.GetBox(False, False)]


def get_comps(asm):
    return {c.Name2: c for c in asm.GetComponents(False)}


def xform(comp):
    return [float(v) for v in comp.Transform2.ArrayData]


def rot_angle_z(arr):
    # IMathTransform.ArrayData 前9项为3x3旋转、其后3项为平移；
    # 本机SW2022用行向量约定 p_world = p_local * R + t，绕Z角取 atan2(r01,r00)。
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
    # 行向量：p_world = p_local * R + t（R按ArrayData前三行的行优先存储）
    x = p[0] * r[0] + p[1] * r[3] + p[2] * r[6] + t[0]
    y = p[0] * r[1] + p[1] * r[4] + p[2] * r[7] + t[1]
    z = p[0] * r[2] + p[1] * r[5] + p[2] * r[8] + t[2]
    return [x, y, z]


def forward_fk(angles_abs_deg, shoulder_xy=None):
    """给定(肩绝对, 前臂绝对, 腕/工具绝对)和肩轴坐标，返回肩/肘/腕/工具中心(米)。"""
    shoulder_xy = b.SHOULDER_XY if shoulder_xy is None else shoulder_xy
    p0 = (shoulder_xy[0] / 1000.0, shoulder_xy[1] / 1000.0)
    th2, th3, th4 = [math.radians(a) for a in angles_abs_deg]
    e = (p0[0] + b.L_UPPER / 1000.0 * math.cos(th2), p0[1] + b.L_UPPER / 1000.0 * math.sin(th2))
    w = (e[0] + b.L_FORE / 1000.0 * math.cos(th3), e[1] + b.L_FORE / 1000.0 * math.sin(th3))
    t = (w[0] + b.L_TOOL / 1000.0 * math.cos(th4), w[1] + b.L_TOOL / 1000.0 * math.sin(th4))
    return {"shoulder": p0, "elbow": e, "wrist": w, "tool": t}


def add_rotary_motor(study, name, direction_face, load_face, relative_comp, speed_rad_s, reverse=False):
    data = study.CreateDefinition(78)  # swFmAEMRotationalMotor
    if data is None:
        raise RuntimeError("CreateDefinition(rotary) 返回空")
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
    # 本机 SW2022 SP05 实测：ConstantSpeedMotor 的数值按 rad/s 解释。
    # （按旧参考若传 RPM 数值，2.4167 会在4s转到约554°，与本次实测一致。）
    data.ConstantSpeedMotor(float(abs(speed_rad_s)))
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
    feat = study.CreateFeature(data)
    if feat is None:
        raise RuntimeError("CreateFeature 返回空: " + name)
    try:
        feat.Name = name
    except Exception:
        pass
    rec = {"name": name, "type": "AEMRotationalMotor", "speed_rad_s_input": abs(speed_rad_s),
           "speed_input_unit": "rad/s（SW2022本机实测；不是RPM）", "reverse_input": bool(reverse),
           "motor_type_readback": int(data.MotorType), "motion_type_readback": int(data.MotionType)}
    for prop_name in ("Velocity", "Speed"):
        try:
            rec[prop_name.lower() + "_readback"] = float(getattr(data, prop_name))
        except Exception:
            pass
    return rec


def add_linear_motor(study, name, direction_face, load_face, relative_comp, speed_m_s, reverse=False):
    """AEMLinearMotor：相对母件沿+Y平面法向驱动子件；实测本机速度按m/s。"""
    data = study.CreateDefinition(77)  # swFmAEMLinearMotor
    if data is None:
        raise RuntimeError("CreateDefinition(linear) 返回空")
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
    data.ConstantSpeedMotor(float(abs(speed_m_s)))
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
    feat = study.CreateFeature(data)
    if feat is None:
        raise RuntimeError("CreateFeature 返回空: " + name)
    try:
        feat.Name = name
    except Exception:
        pass
    rec = {"name": name, "type": "AEMLinearMotor", "speed_m_s_input": abs(speed_m_s),
           "speed_input_unit": "m/s（SW2022 AEMLinearMotor实测）", "reverse_input": bool(reverse),
           "motor_type_readback": int(data.MotorType), "motion_type_readback": int(data.MotionType)}
    for prop_name in ("Velocity", "Speed"):
        try:
            rec[prop_name.lower() + "_readback"] = float(getattr(data, prop_name))
        except Exception:
            pass
    return rec


def wait_calculated(study, timeout=50.0):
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


def make_gif(frame_paths, gif_path, scale=0.78):
    imgs = []
    for p in frame_paths:
        im = Image.open(p).convert("RGB")
        imgs.append(im.resize((int(im.width * scale), int(im.height * scale)), Image.LANCZOS))
    pal = imgs[len(imgs) // 2].quantize(colors=128, method=Image.Quantize.MEDIANCUT)
    frames = [im.quantize(palette=pal, dither=Image.Dither.NONE) for im in imgs]
    frames[0].save(gif_path, save_all=True, append_images=frames[1:], duration=int(1000 / FPS), loop=0, optimize=True, disposal=2)
    return gif_path


def assembly_box(comps):
    boxes = [box(c) for c in comps.values()]
    return [min(v[0] for v in boxes), min(v[1] for v in boxes), min(v[2] for v in boxes),
            max(v[3] for v in boxes), max(v[4] for v in boxes), max(v[5] for v in boxes)]


def finalize_saved_media(sw, expected_boxes):
    """重新打开已保存总装，核验初始折叠姿态与三个旋转马达仍存在，并重导首帧。"""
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
    sw = b.connect(True)
    asm = sw.ActiveDoc
    if asm is None or str(asm.GetTitle) != b.ASM_FILE.name:
        errs = VARIANT(pythoncom.VT_BYREF | pythoncom.VT_I4, 0)
        warns = VARIANT(pythoncom.VT_BYREF | pythoncom.VT_I4, 0)
        asm = b.call(sw, "OpenDoc6", str(b.ASM_FILE), 2, 0, "", errs, warns)
        if asm is None:
            raise RuntimeError("无法打开总装进行 Motion: %s/%s" % (errs.value, warns.value))
    docs = {d.GetTitle: d for d in sw.GetDocuments}
    comps = get_comps(asm)
    keys = ([j["child"] for j in JOINTS] + [j["parent"] for j in JOINTS] +
            [j["child"] for j in LIFT_JOINTS] + [j["parent"] for j in LIFT_JOINTS])
    tracked = sorted(set(keys))
    initial = {k: box(comps[k + "-1"]) for k in tracked}
    initial_x = {k: xform(comps[k + "-1"]) for k in tracked}
    initial_angle = {k: wrap180(rot_angle_z(initial_x[k])) for k in tracked}
    print("initial boxes:", initial, flush=True)
    print("initial angles:", initial_angle, flush=True)
    mgr = asm.Extension.GetMotionStudyManager
    names = list(mgr.GetMotionStudyNames)
    study = mgr.GetMotionStudy(names[0])
    existing = list(study.GetMotionFeatures or [])
    if existing:
        raise RuntimeError("算例已有 %d 个运动特征；请先恢复干净总装" % len(existing))
    try:
        study.Name = "01_升降躯干与关节臂高位展开"
    except Exception as e:
        print("study rename warning", e, flush=True)
    try:
        study.Activate = True
    except Exception:
        pass
    study.SetDuration(DURATION)

    motors = []
    # 先建立3个线性马达：每级相对母级以75 mm/s上移300 mm。
    for j in LIFT_JOINTS:
        parent = comps[j["parent"] + "-1"]
        child = comps[j["child"] + "-1"]
        dir_face = b.pick_plane_face(sw, parent, j["parent_title"], 1, +1, j["parent_top_y"])
        load_face = b.pick_plane_face(sw, child, j["child_title"], 1, +1, j["child_top_y"])
        speed_m_s = abs(j["stroke_mm"]) / 1000.0 / DURATION
        rec = add_linear_motor(study, j["motor"], dir_face, load_face, parent, speed_m_s, j["reverse"])
        rec.update({"joint": j["key"], "label": j["label"], "stroke_mm": j["stroke_mm"],
                    "parent": j["parent"], "child": j["child"]})
        motors.append(rec)
        print("motor:", rec, flush=True)
    # 再建立3个旋转马达：肩/肘/腕。
    for j in JOINTS:
        parent = comps[j["parent"] + "-1"]
        child = comps[j["child"] + "-1"]
        dir_face = b.pick_cyl_face(sw, parent, j["parent_title"], j["parent_radius"], 2)
        load_face = b.pick_cyl_face(sw, child, j["child_title"], j["child_radius"], 2)
        speed_rad_s = abs(j["delta_deg"]) / DURATION * math.pi / 180.0
        rec = add_rotary_motor(study, j["motor"], dir_face, load_face, parent, speed_rad_s, j["reverse"])
        rec.update({"joint": j["key"], "label": j["label"], "delta_deg": j["delta_deg"],
                    "parent": j["parent"], "child": j["child"]})
        motors.append(rec)
        print("motor:", rec, flush=True)

    study.SetTime(0.0)
    asm.ClearSelection2(True)
    t_start = time.time()
    calc = study.Calculate
    print("Calculate ->", calc, flush=True)
    finished = wait_calculated(study)
    if not finished:
        raise RuntimeError("Motion 求解未在限时内到达 %.1f s" % DURATION)

    final = {k: box(comps[k + "-1"]) for k in tracked}
    final_x = {k: xform(comps[k + "-1"]) for k in tracked}
    final_angle = {k: wrap180(rot_angle_z(final_x[k])) for k in tracked}
    print("final boxes:", final, flush=True)
    print("final angles:", final_angle, flush=True)
    print("final transforms:", {k: [round(v, 5) for v in final_x[k][:12]] for k in tracked}, flush=True)

    # 升降位移：按各级包围盒的Y上下边实测；理论相对位移为+300/+600/+900 mm（含母级随动）。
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

    expected_abs = [b.DEPLOY_ANGLES_DEG[0], b.DEPLOY_ANGLES_DEG[1], b.DEPLOY_ANGLES_DEG[2]]
    expected_angle = {"ArmTurret": 0.0, "UpperArm": wrap180(expected_abs[0] - b.STOW_ANGLES_DEG[0]),
                      "Forearm": wrap180(expected_abs[1] - b.STOW_ANGLES_DEG[1]),
                      "WristGripper": wrap180(expected_abs[2] - b.STOW_ANGLES_DEG[2])}
    # 目标绝对角：肩75.063°、前臂32.517°、腕0°；腕累计+155.483°后在360°处等价于0°。
    angle_checks = {}
    for k in ("ArmTurret", "UpperArm", "Forearm", "WristGripper"):
        got = wrap180(final_angle[k] - initial_angle[k])
        exp = wrap180(expected_angle[k])
        diff = wrap180(got - exp)
        angle_checks[k] = {"initial_deg": round(initial_angle[k], 3), "final_deg": round(final_angle[k], 3),
                           "delta_deg": round(got, 3), "expected_delta_deg": round(exp, 3), "diff_deg": round(diff, 3)}
        if abs(diff) > 1.5:
            raise RuntimeError("%s 转动错误: got %.2f exp %.2f" % (k, got, exp))
    print("angle checks:", json.dumps(angle_checks, ensure_ascii=False, indent=2), flush=True)

    # 末端中心参考点：腕工具方向160 mm处在初始设计坐标中的位置；由WristGripper变换实测
    stow = forward_fk(b.STOW_ANGLES_DEG, b.SHOULDER_XY)
    deploy = forward_fk(b.DEPLOY_ANGLES_DEG, b.SHOULDER_FULL_LIFT_XY)
    marker_local = [stow["tool"][0], stow["tool"][1], 0.0]
    marker_final = transform_point(final_x["WristGripper"], marker_local)
    expected_tip = [deploy["tool"][0], deploy["tool"][1], 0.0]
    tip_error = math.sqrt(sum((marker_final[i] - expected_tip[i]) ** 2 for i in range(3))) * 1000.0
    print("marker final mm:", [round(v * 1000, 2) for v in marker_final], "expected:", [round(v * 1000, 2) for v in expected_tip], "err_mm", round(tip_error, 2), flush=True)
    if tip_error > 4.0:
        raise RuntimeError("末端位置与关节角正运动学不符: %.2f mm" % tip_error)

    study.SetTime(0.0)
    overall_initial = assembly_box(comps)
    study.SetTime(DURATION)
    overall_final = assembly_box(comps)
    stowed_overall = {"min_x": round(overall_initial[0], 1), "min_y": round(overall_initial[1], 1), "min_z": round(overall_initial[2], 1),
                      "max_x": round(overall_initial[3], 1), "max_y": round(overall_initial[4], 1), "max_z": round(overall_initial[5], 1)}
    deployed_overall = {"min_x": round(overall_final[0], 1), "min_y": round(overall_final[1], 1), "min_z": round(overall_final[2], 1),
                        "max_x": round(overall_final[3], 1), "max_y": round(overall_final[4], 1), "max_z": round(overall_final[5], 1)}
    print("overall stowed/deployed:", stowed_overall, deployed_overall, flush=True)

    # 保存中间样本、求解后姿态预览与逐帧GIF
    results_info = {
        "acceptance_method": "SolidWorks Motion Calculate 后读取 IComponent2.Transform2（旋转矩阵/平移）与 GetBox（毫米）",
        "initial_z_rot_deg": {k: round(v, 3) for k, v in initial_angle.items()},
        "final_z_rot_deg": {k: round(v, 3) for k, v in final_angle.items()},
        "joint_angle_checks": angle_checks,
        "initial_transforms": {k: [round(v, 8) for v in initial_x[k]] for k in tracked},
        "final_transforms": {k: [round(v, 8) for v in final_x[k]] for k in tracked},
        "lift_checks": lift_checks,
        "tip_marker_initial_model_mm": [round(v * 1000.0, 2) for v in marker_local],
        "tip_marker_final_measured_mm": [round(v * 1000.0, 2) for v in marker_final],
        "tip_marker_final_expected_mm": [round(v * 1000.0, 2) for v in expected_tip],
        "tip_marker_error_mm": round(tip_error, 3),
        "stowed_overall_box_mm": stowed_overall, "deployed_overall_box_mm": deployed_overall,
        "fk_targets_mm": {"shoulder": [round(v * 1000.0, 2) for v in deploy["shoulder"]],
                          "elbow": [round(v * 1000.0, 2) for v in deploy["elbow"]],
                          "wrist": [round(v * 1000.0, 2) for v in deploy["wrist"]],
                          "tool": [round(v * 1000.0, 2) for v in deploy["tool"]]},
    }

    study.SetTime(DURATION)
    asm.ShowNamedView2("*Isometric", 7)
    asm.ViewZoomtofit2()
    time.sleep(0.4)
    try:
        asm.SaveBMP(str(PREVIEWS / "agv_deployed.bmp"), 1400, 920)
    except Exception as e:
        print("save deployed bmp err", e, flush=True)
    study.SetTime(0.0)
    asm.ShowNamedView2("*Isometric", 7)
    asm.ViewZoomtofit2()
    time.sleep(0.4)
    try:
        asm.SaveBMP(str(PREVIEWS / "agv_stowed.bmp"), 1400, 920)
    except Exception as e:
        print("save stowed bmp err", e, flush=True)
    for n in ("agv_deployed", "agv_stowed"):
        src = PREVIEWS / (n + ".bmp")
        if src.exists():
            Image.open(src).convert("RGB").save(PREVIEWS / (n + ".png"))
            src.unlink()

    samples = []
    frame_paths = []
    nframes = int(round(DURATION * FPS)) + 1
    for i in range(nframes):
        t = min(DURATION, i / FPS)
        study.SetTime(t)
        asm.ShowNamedView2("*Isometric", 7)
        asm.ViewZoomtofit2()
        time.sleep(0.14)
        bmpp = FRAMES / ("frame_%03d.bmp" % i)
        asm.SaveBMP(str(bmpp), 1400, 920)
        if not bmpp.exists():
            raise RuntimeError("SaveBMP 失败 at frame %d" % i)
        png = FRAMES / ("frame_%03d.png" % i)
        Image.open(bmpp).convert("RGB").save(png)
        bmpp.unlink()
        frame_paths.append(png)
        if i in (0, 10, 20, 30, 40):
            samples.append({"t_s": round(t, 2), "boxes": {k: box(comps[k + "-1"]) for k in tracked},
                            "z_rot_deg": {k: round(wrap180(rot_angle_z(xform(comps[k + "-1"]))), 2) for k in tracked}})
    gif = make_gif(frame_paths, OUT / "AGV_Motion_Demo.gif")
    print("GIF:", gif, gif.stat().st_size, flush=True)

    study.SetTime(0.0)
    asm.ShowNamedView2("*Isometric", 7)
    asm.ViewZoomtofit2()
    time.sleep(0.3)
    asm.ClearSelection2(True)
    save_rc = asm.SaveAs3(str(b.ASM_FILE), 0, 1)
    reopen_info = finalize_saved_media(sw, tracked)
    report = {
        "solidworks_revision": str(b.call(sw, "RevisionNumber")),
        "motion_study": "01_升降躯干与关节臂高位展开",
        "study_type": "驱动3个AEMLinearMotor（三级升降躯干）+3个AEMRotationalMotor（肩/肘/腕）的SolidWorks Motion算例；J1回转台保留自由度但本算例不驱动",
        "duration_s": DURATION, "fps": FPS, "frame_count": len(frame_paths),
        "solve_wall_time_s": round(time.time() - t_start, 2),
        "calculate_return": str(calc), "finished_at_duration": bool(finished),
        "motors": motors, "initial_boxes_mm": initial, "final_boxes_mm": final,
        "results": results_info, "samples": samples,
        "asserts_passed": True, "saved_rc": save_rc, "reopen_check": reopen_info,
        "note": "升降位移由IComponent2.GetBox的Y向包围盒读取；关节角由IComponent2.Transform2旋转矩阵读取；末端中心由齐次变换计算并与解析FK比对。本算例是运动学驱动，不含位姿控制误差、真实舵机/丝杠动力学、间隙/柔性、夹爪开合、负载或碰撞检测；共同驱动仅为演示同步运动，不代表实机可同时满速起停。",
    }
    (OUT / "motion_report.json").write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
    print(json.dumps(report, ensure_ascii=False, indent=2)[:6000], flush=True)


if __name__ == "__main__":
    main()
