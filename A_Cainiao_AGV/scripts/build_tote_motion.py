# -*- coding: utf-8 -*-
"""成员A｜AGV-A04-L Rev.2：升降托台 + 两级伸缩货叉 + 解耦料箱的顺序 Motion。

设计意图（14 s，10 fps，141 帧）：
  RAISE  0.0–3.2 s  托台到料箱底 H+20；料箱Y随动
  IDENT  3.2–4.0 s  保持（QR内容校验由C/D状态机负责，本Motion不含识别）
  FORK   4.0–7.0 s  一级+390、二级相对+280，合计Fork_X=670；料箱X随动
  LOWER  7.0–7.6 s  托台下降34 mm：20 mm 落箱（料箱随动到+20留在层板）+ 14 mm 到叉唇让位位（叉唇顶低于层板顶2 mm）
  RETRACT 7.6–10.6 s 空叉收回（托台保持让位位）；料箱X/Y不再随动，留在层板
  RESET 10.6–14.0 s 托台回行驶位

注意：
- 托台、两级叉用5条位移样条马达驱动；料箱由独立X/Y两条样条驱动来表现脱叉。
  Parcel 用Lock配合随Tote。没有用重力/接触/摩擦/力控求解。
- 托台和Tote的Y曲线控制同一高度，是运动学时间重放；不是“靠重力落箱”的证明。
- 运行前必须用 build_tote_agv.py Rev.2 生成新的 SLDASM。脚本不修改旧300 mm输出。
- 需要SolidWorks 2022。运行前先用 build_tote_agv.py --assembly-only 恢复无旧算例的
  干净总装；本脚本实际求解并写入 motion_report.json、预览图和 GIF。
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
from PIL import Image
from win32com.client import VARIANT

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))
import build_solidworks_model as b  # noqa: E402
import build_tote_agv as t  # noqa: E402
import a04_layer_design as d  # noqa: E402

OUT = t.OUT
FRAMES = OUT / "motion_frames"
PREVIEWS = OUT / "previews"
PROFILES = OUT / "motion_profiles"
FPS = d.FPS
DURATION = d.DURATION_S
DEFAULT_LAYER = d.LIFT_DEFAULT_LAYER


def box(comp):
    return [round(float(v) * 1000.0, 2) for v in comp.GetBox(False, False)]


def get_comps(asm):
    return {c.Name2: c for c in asm.GetComponents(False)}


def xform(comp):
    return [float(v) for v in comp.Transform2.ArrayData]


def translation_mm(comp):
    arr = xform(comp)
    return [round(arr[9] * 1000.0, 3), round(arr[10] * 1000.0, 3), round(arr[11] * 1000.0, 3)]


def transform_point(arr, p):
    r, tt = arr[:9], arr[9:12]
    return [p[0] * r[0] + p[1] * r[3] + p[2] * r[6] + tt[0],
            p[0] * r[1] + p[1] * r[4] + p[2] * r[7] + tt[1],
            p[0] * r[2] + p[1] * r[5] + p[2] * r[8] + tt[2]]


def make_profile_csv(name, layer, key_name):
    PROFILES.mkdir(parents=True, exist_ok=True)
    path = PROFILES / ("%s_%s.csv" % (layer, name))
    keys = d.motion_keys(layer)[key_name]
    ts = set(round(i * 0.05, 3) for i in range(int(round(DURATION / 0.05)) + 1))
    for tv, _ in keys:
        ts.add(round(tv, 3))
    rows = []
    for tv in sorted(ts):
        rows.append("%.3f,%.6f" % (tv, d.profile_value(tv, keys) / 1000.0))
    path.write_text("\n".join(rows) + "\n", encoding="utf-8", newline="\n")
    return path


def add_spline_linear_motor(study, name, direction_face, load_face, relative_comp, csv_path, meta):
    data = study.CreateDefinition(77)
    if data is None:
        raise RuntimeError("CreateDefinition(77) 返回空")
    data.DirectionReference = direction_face
    data.ReverseDirection = False
    data.RelativeComponent = relative_comp
    try:
        data.Location = load_face
    except Exception:
        pass
    for refs in (tuple([load_face]), [load_face],
                 VARIANT(pythoncom.VT_ARRAY | pythoncom.VT_VARIANT, [load_face]),
                 VARIANT(pythoncom.VT_ARRAY | pythoncom.VT_DISPATCH, [load_face])):
        try:
            data.LoadReferences = refs
            break
        except Exception:
            continue
    else:
        raise RuntimeError("LoadReferences失败: " + name)
    data.InterpolatedMotor(0, 0)
    if not data.LoadSplineData(str(csv_path)):
        raise RuntimeError("LoadSplineData失败: " + str(csv_path))
    feat = study.CreateFeature(data)
    if feat is None:
        raise RuntimeError("CreateFeature返回空: " + name)
    try:
        feat.Name = name
    except Exception:
        pass
    rec = {"name": name, "type": "AEMLinearMotor", "profile": "InterpolatedMotor(displacement spline)",
           "drive_type": int(data.DriveType), "interpolation_scheme": int(data.InterpolationScheme),
           "csv": str(csv_path.relative_to(ROOT)).replace("\\", "/"),
           "start_s": 0.0, "end_s": DURATION}
    rec.update(meta)
    return rec


def wait_calculated(study, timeout=120.0):
    t0 = time.time()
    while time.time() - t0 < timeout:
        try:
            tt = float(study.GetTime); playing = bool(study.IsPlaying)
        except Exception:
            tt, playing = DURATION, False
        if tt >= DURATION - 0.02 and not playing:
            return True
        time.sleep(0.15)
    return False


def make_gif(paths, gif, scale=0.78):
    imgs = [Image.open(p).convert("RGB") for p in paths]
    imgs = [im.resize((int(im.width * scale), int(im.height * scale)), Image.LANCZOS) for im in imgs]
    pal = imgs[len(imgs) // 2].quantize(colors=128, method=Image.Quantize.MEDIANCUT)
    frames = [im.quantize(palette=pal, dither=Image.Dither.NONE) for im in imgs]
    frames[0].save(gif, save_all=True, append_images=frames[1:], duration=int(1000 / FPS), loop=0,
                   optimize=True, disposal=2)
    return gif


def snapshot(comps, tracked):
    out = {}
    for name in tracked:
        c = comps[name + "-1"]
        out[name] = {"box_mm": box(c), "translation_mm": translation_mm(c)}
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--layer", default=DEFAULT_LAYER, choices=list(d.LAYER_NAMES))
    args = ap.parse_args()
    layer = args.layer
    h = d.LAYER_HEIGHTS_MM[d.LAYER_NAMES.index(layer)]
    up, low, clear = d.raise_lift_mm(h), d.lower_lift_mm(h), d.clear_lift_mm(h)

    FRAMES.mkdir(parents=True, exist_ok=True); PREVIEWS.mkdir(parents=True, exist_ok=True); PROFILES.mkdir(parents=True, exist_ok=True)
    sw = b.connect(True)
    errs = VARIANT(pythoncom.VT_BYREF | pythoncom.VT_I4, 0); warns = VARIANT(pythoncom.VT_BYREF | pythoncom.VT_I4, 0)
    asm = b.call(sw, "OpenDoc6", str(t.ASM_FILE), 2, 0, "", errs, warns)
    if asm is None:
        raise RuntimeError("无法打开A04-L总装: %s/%s" % (errs.value, warns.value))
    comps = get_comps(asm)
    tracked = ["MastFrame", "LiftCarriage", "ForkStage1", "TransferFork", "Tote", "Parcel", "ShelfModule"]
    for name in tracked:
        if name + "-1" not in comps:
            raise RuntimeError("缺少组件: " + name + "-1")
    initial = snapshot(comps, tracked)
    print("initial translations:", {k: v["translation_mm"] for k, v in initial.items()}, flush=True)

    mgr = asm.Extension.GetMotionStudyManager
    names = list(mgr.GetMotionStudyNames)
    study = mgr.GetMotionStudy(names[0])
    existing = list(study.GetMotionFeatures or [])
    if existing:
        raise RuntimeError("算例已有 %d 个运动特征；请先恢复干净Rev.2总装" % len(existing))
    try:
        study.Name = "01_A04L_分层放箱_%s_顺序" % layer
    except Exception as exc:
        print("rename warning", exc, flush=True)
    try:
        study.Activate = True
    except Exception:
        pass
    study.SetDuration(DURATION)

    motors = []
    # 托台沿Y
    lift_parent = comps["MastFrame-1"]; lift_child = comps["LiftCarriage-1"]
    dir_lift = b.pick_plane_face(sw, lift_parent, "MastFrame.SLDPRT", 1, +1, t.MAST_TOP_Y)
    load_lift = b.pick_plane_face(sw, lift_child, "LiftCarriage.SLDPRT", 1, +1, t.CARRIAGE_DECK_TOP_Y)
    motors.append(add_spline_linear_motor(
        study, "Lift_Y_托台_升%s_降34让位_复位" % layer,
        dir_lift, load_lift, lift_parent, make_profile_csv("lift_y", layer, "lift_y"),
        {"joint": "Lift_Y", "parent": "MastFrame", "child": "LiftCarriage",
         "raise_mm": up, "landing_mm": low, "clear_mm": clear, "reset_mm": 0.0}))
    # 一级叉相对托台
    stage1 = comps["ForkStage1-1"]
    dir_f1 = b.pick_plane_face(sw, lift_child, "LiftCarriage.SLDPRT", 0, +1, 300.0)
    load_f1 = b.pick_plane_face(sw, stage1, "ForkStage1.SLDPRT", 0, +1, -120.0)
    motors.append(add_spline_linear_motor(
        study, "Fork_Stage1_一级伸缩390",
        dir_f1, load_f1, lift_child, make_profile_csv("stage1_x", layer, "stage1_x"),
        {"joint": "Fork_Stage1_X", "parent": "LiftCarriage", "child": "ForkStage1",
         "stroke_mm": d.FORK_STAGE1_STROKE_MM}))
    # 二级叉相对一级
    transfer = comps["TransferFork-1"]
    dir_f2 = b.pick_plane_face(sw, stage1, "ForkStage1.SLDPRT", 0, +1, -120.0)
    load_f2 = b.pick_plane_face(sw, transfer, "TransferFork.SLDPRT", 0, +1, -280.0)
    motors.append(add_spline_linear_motor(
        study, "Fork_Stage2_二级伸缩280",
        dir_f2, load_f2, stage1, make_profile_csv("stage2_x", layer, "stage2_x"),
        {"joint": "Fork_Stage2_X", "parent": "ForkStage1", "child": "TransferFork",
         "stroke_mm": d.FORK_STAGE2_STROKE_MM}))
    # 料箱X/Y只用于运动学重放；相对固定门架，不挂在货叉上。
    tote = comps["Tote-1"]
    dir_tx = b.pick_plane_face(sw, lift_parent, "MastFrame.SLDPRT", 0, +1, -65.0)
    load_tx = b.pick_plane_face(sw, tote, "Tote.SLDPRT", 0, +1, d.TOTE_FRONT_FACE_X_MM)
    motors.append(add_spline_linear_motor(
        study, "Tote_X_随伸叉前进670_空叉收回时保持",
        dir_tx, load_tx, lift_parent, make_profile_csv("tote_x", layer, "tote_x"),
        {"joint": "Tote_X", "parent": "MastFrame", "child": "Tote",
         "stroke_mm": d.FORK_TOTAL_STROKE_MM, "replay_only": True}))
    dir_ty = b.pick_plane_face(sw, lift_parent, "MastFrame.SLDPRT", 1, +1, t.MAST_TOP_Y)
    load_ty = b.pick_plane_face(sw, tote, "Tote.SLDPRT", 1, +1, d.TOTE_TOP_Y_MM)
    motors.append(add_spline_linear_motor(
        study, "Tote_Y_随托台升到层位_降20留层",
        dir_ty, load_ty, lift_parent, make_profile_csv("tote_y", layer, "tote_y"),
        {"joint": "Tote_Y", "parent": "MastFrame", "child": "Tote",
         "raise_mm": up, "lower_mm": low, "replay_only": True}))
    print("motors:", json.dumps(motors, ensure_ascii=False), flush=True)

    study.SetTime(0.0); asm.ClearSelection2(True)
    t0 = time.time(); calc = study.Calculate; print("Calculate ->", calc, flush=True)
    if not wait_calculated(study):
        raise RuntimeError("Motion求解未到 %.1f s" % DURATION)

    checkpoints = {}
    for tv, tag in ((0.0, "start"), (3.2, "raised"), (4.0, "identify_hold_end"),
                    (7.0, "extended"), (7.6, "lowered"), (10.6, "retracted"), (DURATION, "reset")):
        study.SetTime(tv); time.sleep(0.08)
        checkpoints[tag] = snapshot(comps, tracked)
        print(tag, "Lift", checkpoints[tag]["LiftCarriage"]["translation_mm"],
              "Stage1", checkpoints[tag]["ForkStage1"]["translation_mm"],
              "Transfer", checkpoints[tag]["TransferFork"]["translation_mm"],
              "Tote", checkpoints[tag]["Tote"]["translation_mm"], flush=True)

    def disp(tag, comp):
        a = initial[comp]["translation_mm"]; bb = checkpoints[tag][comp]["translation_mm"]
        return [round(bb[i] - a[i], 3) for i in range(3)]

    checks = {
        "raise_lift_dy_mm": disp("raised", "LiftCarriage")[1],
        "raised_tote_dx_dy_mm": disp("raised", "Tote")[1],
        "extended_stage1_dx_mm": disp("extended", "ForkStage1")[0],
        "extended_stage2_absolute_dx_mm": disp("extended", "TransferFork")[0],
        "extended_tote_dx_dy_mm": [disp("extended", "Tote")[0], disp("extended", "Tote")[1]],
        "lowered_lift_dy_mm": disp("lowered", "LiftCarriage")[1],
        "lowered_tote_dy_mm": disp("lowered", "Tote")[1],
        "retracted_stage1_dx_mm": disp("retracted", "ForkStage1")[0],
        "retracted_stage2_absolute_dx_mm": disp("retracted", "TransferFork")[0],
        "retracted_tote_dx_dy_mm": [disp("retracted", "Tote")[0], disp("retracted", "Tote")[1]],
        "reset_lift_dy_mm": disp("reset", "LiftCarriage")[1],
        "reset_fork_stage1_dx_mm": disp("reset", "ForkStage1")[0],
        "reset_fork_stage2_absolute_dx_mm": disp("reset", "TransferFork")[0],
        "reset_tote_stays_dx_dy_mm": [disp("reset", "Tote")[0], disp("reset", "Tote")[1]],
        "expected_raise_mm": up, "expected_lower_mm": low, "expected_clear_lift_mm": clear,
    }
    tol = 1.6
    assert abs(checks["raise_lift_dy_mm"] - up) <= tol, checks
    assert abs(checks["extended_stage1_dx_mm"] - d.FORK_STAGE1_STROKE_MM) <= tol, checks
    assert abs(checks["extended_stage2_absolute_dx_mm"] - d.FORK_TOTAL_STROKE_MM) <= tol, checks
    assert abs(checks["lowered_lift_dy_mm"] - clear) <= tol, checks
    assert abs(checks["lowered_tote_dy_mm"] - low) <= tol, checks
    assert abs(checks["reset_lift_dy_mm"]) <= tol, checks
    assert abs(checks["reset_fork_stage2_absolute_dx_mm"]) <= tol, checks
    # 关键脱叉断言：空叉归零后，料箱仍保持前移670和落箱高度。
    assert abs(checks["retracted_stage2_absolute_dx_mm"]) <= tol, checks
    assert abs(checks["retracted_tote_dx_dy_mm"][0] - d.FORK_TOTAL_STROKE_MM) <= tol, checks
    assert abs(checks["reset_tote_stays_dx_dy_mm"][0] - d.FORK_TOTAL_STROKE_MM) <= tol, checks
    assert abs(checks["reset_tote_stays_dx_dy_mm"][1] - low) <= tol, checks

    # 相机与码面
    cam_local = [v / 1000.0 for v in d.LOWER_CAMERA_MARKER_INITIAL_MM]
    top_local = [v / 1000.0 for v in d.TOP_CAMERA_MARKER_INITIAL_MM]
    cargo_lens_local = [v / 1000.0 for v in d.FORK_CARGO_CAMERA_LENS_MM]
    study.SetTime(3.2)
    cam_scan = transform_point(xform(comps["LiftCarriage-1"]), cam_local)
    top_scan = transform_point(xform(comps["LiftCarriage-1"]), top_local)
    qr_target = [0.480, h / 1000.0, -0.147]
    lower_dx = qr_target[0] - cam_scan[0]
    lower_axis = math.degrees(math.atan2(cam_scan[1] - qr_target[1], lower_dx))
    lower_dist = math.sqrt(sum((cam_scan[i] - qr_target[i]) ** 2 for i in range(3))) * 1000.0
    top_dx = qr_target[0] - top_scan[0]
    top_axis = math.degrees(math.atan2(top_scan[1] - qr_target[1], top_dx))
    top_dist = math.sqrt(sum((top_scan[i] - qr_target[i]) ** 2 for i in range(3))) * 1000.0
    study.SetTime(7.0)
    cargo_lens_now = transform_point(xform(comps["TransferFork-1"]), cargo_lens_local)
    study.SetTime(0.0)
    cargo_lens_initial = transform_point(xform(comps["TransferFork-1"]), cargo_lens_local)
    ground_center = transform_point(xform(comps["ToteFrame-1"]), [v / 1000.0 for v in d.GROUND_CAMERA_CENTER_MM])

    # 预览图
    for tv, fname in ((0.0, "A04L_stowed"), (3.2, "A04L_raised_%s" % layer),
                      (7.0, "A04L_extended_%s" % layer), (7.6, "A04L_landed_%s" % layer),
                      (14.0, "A04L_tote_left_on_shelf_%s" % layer)):
        study.SetTime(tv); asm.ShowNamedView2("*Isometric", 7); asm.ViewZoomtofit2(); time.sleep(0.25)
        bp = PREVIEWS / (fname + ".bmp")
        asm.SaveBMP(str(bp), 1600, 1040)
        if bp.exists():
            Image.open(bp).convert("RGB").save(PREVIEWS / (fname + ".png")); bp.unlink()
    # 逐帧 GIF
    frame_paths = []
    nframes = int(round(DURATION * FPS)) + 1
    for i in range(nframes):
        tv = min(DURATION, i / FPS)
        study.SetTime(tv); asm.ShowNamedView2("*Isometric", 7); asm.ViewZoomtofit2(); time.sleep(0.10)
        bp = FRAMES / ("frame_%03d.bmp" % i); png = FRAMES / ("frame_%03d.png" % i)
        asm.SaveBMP(str(bp), 1400, 920)
        if not bp.exists():
            raise RuntimeError("SaveBMP失败 at frame %d" % i)
        Image.open(bp).convert("RGB").save(png); bp.unlink(); frame_paths.append(png)
    gif = make_gif(frame_paths, OUT / ("AGV_Tote_A04L_Motion_%s.gif" % layer))
    print("GIF", gif.stat().st_size, flush=True)

    # 保存并重开读马达
    study.SetTime(0.0); asm.ShowNamedView2("*Isometric", 7); asm.ViewZoomtofit2(); time.sleep(0.3)
    asm.ClearSelection2(True)
    save_rc = asm.SaveAs3(str(t.ASM_FILE), 0, 1)
    sw = b.connect(True); sw.CloseAllDocuments(True)
    errs = VARIANT(pythoncom.VT_BYREF | pythoncom.VT_I4, 0); warns = VARIANT(pythoncom.VT_BYREF | pythoncom.VT_I4, 0)
    asm2 = b.call(sw, "OpenDoc6", str(t.ASM_FILE), 2, 0, "", errs, warns)
    if asm2 is None:
        raise RuntimeError("重开A04-L总装失败")
    mgr2 = asm2.Extension.GetMotionStudyManager; names2 = list(mgr2.GetMotionStudyNames)
    try:
        mgr2.ActivateMotionStudy(names2[0]); time.sleep(0.8)
    except Exception:
        pass
    study2 = mgr2.GetMotionStudy(names2[0])
    feats2 = list(study2.GetMotionFeatures or [])
    reopen = {"reopened": True, "study_names": names2,
              "feature_types": [f.GetTypeName2 for f in feats2],
              "feature_names": [f.Name for f in feats2],
              "duration_s": float(study2.GetDuration),
              "motor_count": len(feats2)}

    report = {
        "robot": d.ROBOT_ID, "design_schema": d.SCHEMA, "layer": layer, "layer_height_mm": h,
        "motion_study": "01_A04L_分层放箱_%s_顺序" % layer,
        "duration_s": DURATION, "fps": FPS, "frame_count": len(frame_paths),
        "solve_count": 1, "reopen_check": reopen,
        "calculations": {"profile": "5条位移样条：Lift_Y、Stage1_X、Stage2_X、Tote_X、Tote_Y；Parcel由Lock随Tote",
                         "contact_or_gravity": False, "qr_algorithm": False, "force_control": False},
        "motors": motors, "initial": initial, "checkpoints": checkpoints, "checks": checks,
        "camera": {
            "layer_camera_at_scan_mm": [round(v * 1000.0, 2) for v in cam_scan],
            "top_camera_at_scan_mm": [round(v * 1000.0, 2) for v in top_scan],
            "qr_target_mm": [round(v * 1000.0, 2) for v in qr_target],
            "lower_axis_down_deg": round(lower_axis, 3), "lower_distance_mm": round(lower_dist, 2),
            "top_axis_down_deg": round(top_axis, 3), "top_distance_mm": round(top_dist, 2),
            "top_camera_reads_layer_qr": False,
            "top_camera_note": "顶部相机仍+X、无俯仰/FOV；对本层码只作几何距离/对轴记录，不能宣称可读。",
            "cargo_camera_lens_initial_mm": [round(v * 1000.0, 2) for v in cargo_lens_initial],
            "cargo_camera_lens_extended_mm": [round(v * 1000.0, 2) for v in cargo_lens_now],
            "cargo_camera_to_tote_rear_face_mm": round(d.TOTE_REAR_FACE_X_MM - d.FORK_CARGO_CAMERA_LENS_MM[0], 1),
            "ground_camera_center_mm": [round(v * 1000.0, 2) for v in ground_center],
            "ground_camera_axis": "-Y", "ground_camera_working_distance_m": 0.300,
            "qr_and_camera_calibration": "安装坐标是A侧几何接口；FOV/景深/俯仰/识别率由B标定。",
        },
        "notes": [
            "本Motion是顺序运动学：升→保持/校验窗口→伸叉→降34（20落箱+14让位）→空叉退→托台复位，14 s / 141帧。",
            "料箱已拆成独立Tote，Parcel锁定在Tote内；料箱不锁定在货叉。料箱随动由独立X/Y曲线重放，"
            "用于验证脱叉后的几何状态，不是接触/重力落箱求解。",
            "没有QR识别算法、力控、摩擦、碰撞求解、防坠制动或结构强度；没有第二次独立复算。",
            "默认只求一个指定层L3；用 --layer L1..L6 可切换，几何/行程表和XML/CSV由设计模块统一生成。",
        ],
        "asserts_passed": True, "save_rc": save_rc,
        "solve_wall_time_s": round(time.time() - t0, 2), "calculate_return": str(calc),
    }
    (OUT / "motion_report.json").write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
    print(json.dumps(report, ensure_ascii=False, indent=2)[:7000], flush=True)
    sys.stdout.flush(); os._exit(0)


if __name__ == "__main__":
    main()
