# -*- coding: utf-8 -*-
"""成员A｜AGV-A04 高料箱存取车的升降托台+伸缩货叉 Motion 证据。

2个真实 AEMLinearMotor：
- 升降托台相对 MastFrame 沿Y上升1322 mm（货叉下表面从478到1800 mm）；
- 伸缩货叉相对 LiftCarriage 沿X前伸300 mm。
相机集成在升降托台上，随托台移动到约1.82 m后再识别层位二维码；识别后才允许货叉前伸。
本脚本只证明两个直线轴的运动学可达，不实现二维码识别、状态机或真实承载。
"""
from __future__ import annotations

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
import build_solidworks_model as b
import build_tote_agv as t

OUT = t.OUT
FRAMES = OUT / "motion_frames"
PREVIEWS = OUT / "previews"
FPS = 10.0
DURATION = t.DURATION_S


def box(comp):
    return [round(float(v) * 1000.0, 2) for v in comp.GetBox(False, False)]


def get_comps(asm):
    return {c.Name2: c for c in asm.GetComponents(False)}


def xform(comp):
    return [float(v) for v in comp.Transform2.ArrayData]


def transform_point(arr, p):
    r, tt = arr[:9], arr[9:12]
    return [p[0] * r[0] + p[1] * r[3] + p[2] * r[6] + tt[0],
            p[0] * r[1] + p[1] * r[4] + p[2] * r[7] + tt[1],
            p[0] * r[2] + p[1] * r[5] + p[2] * r[8] + tt[2]]


def add_linear_motor(study, name, dir_face, load_face, relative_comp, speed_m_s, reverse=False):
    data = study.CreateDefinition(77)
    if data is None:
        raise RuntimeError("CreateDefinition(linear) 返回空")
    data.DirectionReference = dir_face
    data.ReverseDirection = bool(reverse)
    data.RelativeComponent = relative_comp
    try:
        data.Location = load_face
    except Exception:
        pass
    data.ConstantSpeedMotor(float(abs(speed_m_s)))
    ok = False; last = None
    for refs in ([load_face], tuple([load_face]),
                 VARIANT(pythoncom.VT_ARRAY | pythoncom.VT_VARIANT, [load_face]),
                 VARIANT(pythoncom.VT_ARRAY | pythoncom.VT_DISPATCH, [load_face])):
        try:
            data.LoadReferences = refs; ok = True; break
        except Exception as exc:
            last = exc
    if not ok:
        raise RuntimeError("LoadReferences 失败: " + repr(last))
    feat = study.CreateFeature(data)
    if feat is None:
        raise RuntimeError("CreateFeature 返回空: " + name)
    try: feat.Name = name
    except Exception: pass
    return {"name": name, "type": "AEMLinearMotor", "speed_m_s_input": abs(speed_m_s),
            "speed_input_unit": "m/s（SW2022 AEMLinearMotor实测）", "reverse_input": bool(reverse),
            "motor_type_readback": int(data.MotorType), "motion_type_readback": int(data.MotionType)}


def wait_calculated(study, timeout=60.0):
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
    frames[0].save(gif, save_all=True, append_images=frames[1:], duration=int(1000 / FPS), loop=0, optimize=True, disposal=2)
    return gif


def overall(comps):
    vals = [box(c) for c in comps.values()]
    return [min(v[i] for v in vals) for i in range(3)] + [max(v[i] for v in vals) for i in range(3, 6)]


def main():
    FRAMES.mkdir(parents=True, exist_ok=True); PREVIEWS.mkdir(parents=True, exist_ok=True)
    sw = b.connect(True); errs = VARIANT(pythoncom.VT_BYREF | pythoncom.VT_I4, 0); warns = VARIANT(pythoncom.VT_BYREF | pythoncom.VT_I4, 0)
    asm = b.call(sw, "OpenDoc6", str(t.ASM_FILE), 2, 0, "", errs, warns)
    if asm is None:
        raise RuntimeError("无法打开A04总装: %s/%s" % (errs.value, warns.value))
    comps = get_comps(asm)
    tracked = ["MastFrame", "LiftCarriage", "TransferFork"]
    initial = {k: box(comps[k + "-1"]) for k in tracked}
    initial_x = {k: xform(comps[k + "-1"]) for k in tracked}
    print("initial boxes:", initial, flush=True)
    mgr = asm.Extension.GetMotionStudyManager
    names = list(mgr.GetMotionStudyNames)
    study = mgr.GetMotionStudy(names[0])
    existing = list(study.GetMotionFeatures or [])
    if existing:
        raise RuntimeError("算例已有 %d 个运动特征；请先恢复干净A04总装" % len(existing))
    try: study.Name = "01_高料箱升降与伸叉递送"
    except Exception as e: print("rename warning", e, flush=True)
    try: study.Activate = True
    except Exception: pass
    study.SetDuration(DURATION)

    # 托台升降
    lift_parent = comps["MastFrame-1"]; lift_child = comps["LiftCarriage-1"]
    dir_lift = b.pick_plane_face(sw, lift_parent, "MastFrame.SLDPRT", 1, +1, t.MAST_TOP_Y)
    load_lift = b.pick_plane_face(sw, lift_child, "LiftCarriage.SLDPRT", 1, +1, t.CARRIAGE_DECK_TOP_Y)
    m_lift = add_linear_motor(study, "升降托台_线性_330点5mm每秒", dir_lift, load_lift, lift_parent,
                              t.LIFT_STROKE_MM / 1000.0 / DURATION)
    m_lift.update({"joint": "Lift_Y", "label": "升降托台", "stroke_mm": t.LIFT_STROKE_MM,
                   "parent": "MastFrame", "child": "LiftCarriage"})
    print("motor:", m_lift, flush=True)
    # 货叉前伸
    fork_parent = comps["LiftCarriage-1"]; fork_child = comps["TransferFork-1"]
    dir_fork = b.pick_plane_face(sw, fork_parent, "LiftCarriage.SLDPRT", 0, +1, 220.0)
    load_fork = b.pick_plane_face(sw, fork_child, "TransferFork.SLDPRT", 0, +1, -120.0)
    m_fork = add_linear_motor(study, "伸缩货叉_线性_75mm每秒", dir_fork, load_fork, fork_parent,
                              t.FORK_STROKE_MM / 1000.0 / DURATION)
    m_fork.update({"joint": "Fork_X", "label": "伸缩货叉", "stroke_mm": t.FORK_STROKE_MM,
                   "parent": "LiftCarriage", "child": "TransferFork"})
    print("motor:", m_fork, flush=True)

    study.SetTime(0.0); asm.ClearSelection2(True)
    t0 = time.time(); calc = study.Calculate; print("Calculate ->", calc, flush=True)
    if not wait_calculated(study):
        raise RuntimeError("Motion 求解未到4.0 s")
    final = {k: box(comps[k + "-1"]) for k in tracked}
    final_x = {k: xform(comps[k + "-1"]) for k in tracked}
    print("final boxes:", final, flush=True)
    lift_dy_min = final["LiftCarriage"][1] - initial["LiftCarriage"][1]
    lift_dy_max = final["LiftCarriage"][4] - initial["LiftCarriage"][4]
    fork_dx_min = final["TransferFork"][0] - initial["TransferFork"][0]
    fork_dx_max = final["TransferFork"][3] - initial["TransferFork"][3]
    fork_dy_max = final["TransferFork"][4] - initial["TransferFork"][4]
    if abs(lift_dy_max - t.LIFT_STROKE_MM) > 1.5 or abs(lift_dy_min - t.LIFT_STROKE_MM) > 1.5:
        raise RuntimeError("升降位移异常: %.2f/%.2f" % (lift_dy_min, lift_dy_max))
    if abs(fork_dx_max - t.FORK_STROKE_MM) > 1.5 or abs(fork_dx_min - t.FORK_STROKE_MM) > 1.5:
        raise RuntimeError("货叉位移异常: %.2f/%.2f" % (fork_dx_min, fork_dx_max))
    if abs(fork_dy_max - t.LIFT_STROKE_MM) > 1.5:
        raise RuntimeError("货叉未随托台上升: %.2f" % fork_dy_max)
    # 托台上集成的相机镜头点（初始局部坐标）随托台升到高位
    cam_local = [0.210, 0.486, -0.147]
    cam_initial = transform_point(initial_x["LiftCarriage"], cam_local)
    cam_final = transform_point(final_x["LiftCarriage"], cam_local)
    topcam_local = [0.210, 0.776, -0.147]
    topcam_initial = transform_point(initial_x["LiftCarriage"], topcam_local)
    topcam_final = transform_point(final_x["LiftCarriage"], topcam_local)
    qr_target = [0.480, 1.800, -0.147]
    qr_distance = math.sqrt(sum((cam_final[i] - qr_target[i]) ** 2 for i in range(3))) * 1000.0
    topcam_distance = math.sqrt(sum((topcam_final[i] - qr_target[i]) ** 2 for i in range(3))) * 1000.0
    # 镜头轴沿+X；向下偏角 = atan(镜头比目标高出的Y / 目标在前方的水平距离)
    lower_axis_offset_deg = math.degrees(math.atan2(cam_final[1] - qr_target[1], qr_target[0] - cam_final[0]))
    top_axis_offset_deg = math.degrees(math.atan2(topcam_final[1] - qr_target[1], qr_target[0] - topcam_final[0]))
    print("camera mm:", [round(v * 1000, 2) for v in cam_initial], "->", [round(v * 1000, 2) for v in cam_final],
          "QR target", qr_target, "distance_mm", round(qr_distance, 2), flush=True)
    print("top camera mm:", [round(v * 1000, 2) for v in topcam_initial], "->", [round(v * 1000, 2) for v in topcam_final],
          "QR target distance_mm", round(topcam_distance, 2), flush=True)
    if not (0.15 <= qr_distance / 1000.0 <= 0.5):
        raise RuntimeError("示例QR识别距离不在团队0.15–0.5 m口径内: %.3f m" % (qr_distance / 1000.0))

    study.SetTime(0.0); overall0 = overall(comps)
    study.SetTime(DURATION); overall1 = overall(comps)
    def as_dict(v):
        return {"min_x": round(v[0], 1), "min_y": round(v[1], 1), "min_z": round(v[2], 1),
                "max_x": round(v[3], 1), "max_y": round(v[4], 1), "max_z": round(v[5], 1)}
    print("stowed overall", as_dict(overall0), "lifted overall", as_dict(overall1), flush=True)

    # 保存关键姿态预览
    for tval, view, fname in ((DURATION, "*Isometric", "agv_tote_lifted"), (0.0, "*Isometric", "agv_tote_stowed")):
        study.SetTime(tval); asm.ShowNamedView2(view, 7); asm.ViewZoomtofit2(); time.sleep(0.4)
        bp = PREVIEWS / (fname + ".bmp"); asm.SaveBMP(str(bp), 1600, 1040)
        if bp.exists():
            Image.open(bp).convert("RGB").save(PREVIEWS / (fname + ".png")); bp.unlink()
    # 报告图使用的高清预览也由本脚本生成，避免输出目录清空后 build_tote_figures 断链。
    for tval, view, fname in ((DURATION, "*Isometric", "agv_tote_lifted_hi"), (0.0, "*Isometric", "agv_tote_stowed_hi")):
        study.SetTime(tval); asm.ShowNamedView2(view, 7); asm.ViewZoomtofit2(); time.sleep(0.4)
        bp = PREVIEWS / (fname + ".bmp"); asm.SaveBMP(str(bp), 2600, 1700)
        if bp.exists():
            Image.open(bp).convert("RGB").save(PREVIEWS / (fname + ".png")); bp.unlink()
    # 41帧
    frame_paths = []; nframes = int(round(DURATION * FPS)) + 1
    for i in range(nframes):
        tv = min(DURATION, i / FPS)
        study.SetTime(tv); asm.ShowNamedView2("*Isometric", 7); asm.ViewZoomtofit2(); time.sleep(0.12)
        bp = FRAMES / ("frame_%03d.bmp" % i); png = FRAMES / ("frame_%03d.png" % i)
        asm.SaveBMP(str(bp), 1400, 920)
        if not bp.exists():
            raise RuntimeError("SaveBMP失败 at frame %d" % i)
        Image.open(bp).convert("RGB").save(png); bp.unlink(); frame_paths.append(png)
        if i in (0, 10, 20, 30, 40) and png.exists():
            pass
    gif = make_gif(frame_paths, OUT / "AGV_Tote_Motion_Demo.gif")
    print("GIF", gif.stat().st_size, flush=True)

    # 保存回收拢姿态、重开核验两个线性马达
    study.SetTime(0.0); asm.ShowNamedView2("*Isometric", 7); asm.ViewZoomtofit2(); time.sleep(0.3)
    asm.ClearSelection2(True)
    save_rc = asm.SaveAs3(str(t.ASM_FILE), 0, 1)
    sw = b.connect(True); sw.CloseAllDocuments(True)
    errs = VARIANT(pythoncom.VT_BYREF | pythoncom.VT_I4, 0); warns = VARIANT(pythoncom.VT_BYREF | pythoncom.VT_I4, 0)
    asm2 = b.call(sw, "OpenDoc6", str(t.ASM_FILE), 2, 0, "", errs, warns)
    if asm2 is None:
        raise RuntimeError("重开A04总装失败")
    mgr2 = asm2.Extension.GetMotionStudyManager; names2 = list(mgr2.GetMotionStudyNames)
    # SW2022 重开后必须显式激活算例，GetMotionFeatures 才会返回持久化马达。
    try:
        mgr2.ActivateMotionStudy(names2[0])
        time.sleep(0.8)
    except Exception:
        pass
    study2 = mgr2.GetMotionStudy(names2[0])
    feats2 = list(study2.GetMotionFeatures or [])
    comps2 = get_comps(asm2)
    reopen = {"reopened": True, "study_names": names2,
              "feature_types": [f.GetTypeName2 for f in feats2],
              "feature_names": [f.Name for f in feats2],
              "duration_s": float(study2.GetDuration),
              "stowed_boxes_mm": {k: box(comps2[k + "-1"]) for k in tracked}}
    Image.open(PREVIEWS / "agv_tote_stowed.png").convert("RGB").save(FRAMES / "frame_000.png")
    report = {
        "robot": "AGV-A04", "motion_study": "01_高料箱升降与伸叉递送",
        "duration_s": DURATION, "fps": FPS, "frame_count": len(frame_paths),
        "solve_count": 1,
        "repeatability_note": "只记录一次Motion求解；保存并重开后仍能读到2个线性马达，但未做第二次独立复算，不能据此宣称可重复求解。",
        "solve_wall_time_s": round(time.time() - t0, 2), "calculate_return": str(calc),
        "motors": [m_lift, m_fork],
        "initial_boxes_mm": initial, "final_boxes_mm": final,
        "initial_transforms": {k: [round(v, 8) for v in initial_x[k]] for k in tracked},
        "final_transforms": {k: [round(v, 8) for v in final_x[k]] for k in tracked},
        "lift_check": {"dy_min_mm": round(lift_dy_min, 3), "dy_max_mm": round(lift_dy_max, 3),
                       "expected_mm": t.LIFT_STROKE_MM},
        "fork_check": {"dx_min_mm": round(fork_dx_min, 3), "dx_max_mm": round(fork_dx_max, 3),
                       "dy_follow_mm": round(fork_dy_max, 3), "expected_dx_mm": t.FORK_STROKE_MM},
        "camera_following_lift": {"camera_marker_initial_mm": [round(v * 1000, 2) for v in cam_initial],
                                  "camera_marker_final_mm": [round(v * 1000, 2) for v in cam_final],
                                  "top_camera_marker_initial_mm": [round(v * 1000, 2) for v in topcam_initial],
                                  "top_camera_marker_final_mm": [round(v * 1000, 2) for v in topcam_final],
                                  "lower_camera_axis_to_qr_example_deg_down": round(lower_axis_offset_deg, 2),
                                  "top_camera_to_qr_example_mm": round(topcam_distance, 2),
                                  "top_camera_axis_to_qr_example_deg_down": round(top_axis_offset_deg, 2),
                                  "top_camera_reads_1p8_target": False},
        "qr_example": {"target_point_mm": [round(v * 1000, 2) for v in qr_target],
                       "distance_m": round(qr_distance / 1000.0, 3),
                       "team_spec_distance_m": [0.15, 0.5]},
        "stowed_overall_box_mm": as_dict(overall0), "lifted_overall_box_mm": as_dict(overall1),
        "asserts_passed": True, "saved_rc": save_rc, "reopen_check": reopen,
        "note": "2个真实AEMLinearMotor同步驱动；升降1322mm与货叉300mm同时开始，仅证明两直线自由度运动学。实际作业必须由C/D先完成托台升到扫码位→相机识别QR成功→货叉前伸的顺序逻辑；本Motion不含识别算法、载荷、动力学、防坠制动或真实结构强度。相机集成在LiftCarriage内，随托台运动；除下层前视相机外，托台顶部新增一台外露双目扫码相机。",
    }
    (OUT / "motion_report.json").write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
    print(json.dumps(report, ensure_ascii=False, indent=2)[:5000], flush=True)
    sys.stdout.flush(); os._exit(0)


if __name__ == "__main__":
    main()
