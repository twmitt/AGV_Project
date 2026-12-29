# -*- coding: utf-8 -*-
"""AGV-A03-R 重载关节臂：5马达（肩/肘/腕旋转 + 左右长指）+ 4.0 s Motion。

0.10–0.85 s 长指各向中心闭合80 mm，开口380→220 mm，贴住220 mm宽大货；
0.95–3.70 s 肩/肘/腕三个旋转马达把腕轴从收拢位送到(600,2250) mm，工具保持朝下；
3.70–4.00 s 高位保持。
大货箱从t=0起Lock在WristCameraHead上，表示已可靠夹持；不是接触/摩擦/重力求解。
底盘/车轮/传感器/回转台固定；没有行驶/转向/轮转。
"""
from __future__ import annotations
import json, math, os, sys, time
from pathlib import Path
import pythoncom
from win32com.client import VARIANT
from PIL import Image

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))
import build_solidworks_model as a
import build_ref_agv as R

OUT = ROOT / "outputs" / "solidworks_ref"
FRAMES = OUT / "motion_frames"; PREVIEWS = OUT / "previews"
ASM_FILE = OUT / "AGV_Cainiao_A03R.SLDASM"
DURATION = 4.0; FPS = 10.0
JAW_START = 0.10; JAW_DURATION = 0.75; JAW_STROKE = 0.080
ARM_START = 0.95; ARM_DURATION = 2.75
DEPLOY_TARGET = (600.0, 2250.0)


def wrap(a_):
    while a_ > 180: a_ -= 360
    while a_ <= -180: a_ += 360
    return a_


def deploy_ik(tx, ty):
    dx, dy = tx - R.S[0], ty - R.S[1]; r = math.hypot(dx, dy)
    c = (r*r - R.L1*R.L1 - R.L2*R.L2) / (2*R.L1*R.L2)
    if abs(c) > 1: raise RuntimeError("目标不可达")
    th2 = -math.acos(c); alpha = math.atan2(dy, dx)
    th1 = alpha - math.atan2(R.L2*math.sin(th2), R.L1 + R.L2*math.cos(th2))
    return (math.degrees(th1), math.degrees(th1 + th2), -90.0)


DEPLOY = deploy_ik(*DEPLOY_TARGET)
J2_DELTA = DEPLOY[0] - R.STOW[0]
J3_DELTA = DEPLOY[1] - DEPLOY[0] - (R.STOW[1] - R.STOW[0])
J4_DELTA = wrap(DEPLOY[2] - DEPLOY[1] - (R.STOW[2] - R.STOW[1]))
JOINTS = [
    ("J2", "肩关节_高位展开", "TurretBase", "UpperArm", 0.070, 0.150, J2_DELTA, J2_DELTA > 0),
    ("J3", "肘关节_高位伸展", "UpperArm", "Forearm", 0.055, 0.130, J3_DELTA, J3_DELTA > 0),
    ("J4", "腕关节_保持工具朝下", "Forearm", "WristCameraHead", 0.050, 0.095, J4_DELTA, J4_DELTA > 0),
]
TRACKED = ["UpperArm", "Forearm", "WristCameraHead", "LongFinger_R", "LongFinger_L", "BigParcel"]


def box(c): return [round(float(v)*1000.0, 2) for v in c.GetBox(False, False)]
def get_comps(asm): return {c.Name2: c for c in asm.GetComponents(False)}
def xform(c): return [float(v) for v in c.Transform2.ArrayData]
def rot_z(arr): return math.degrees(math.atan2(arr[1], arr[0]))
def center(b): return [round((b[0]+b[3])/2,2), round((b[1]+b[4])/2,2), round((b[2]+b[5])/2,2)]


def transform_point(arr, p):
    r = arr[:9]; t = arr[9:12]
    return [p[0]*r[0]+p[1]*r[3]+p[2]*r[6]+t[0],
            p[0]*r[1]+p[1]*r[4]+p[2]*r[7]+t[1],
            p[0]*r[2]+p[1]*r[5]+p[2]*r[8]+t[2]]


def set_refs(data, direction_face, load_face, relative_comp, reverse):
    data.DirectionReference = direction_face; data.ReverseDirection = bool(reverse); data.RelativeComponent = relative_comp
    try: data.Location = load_face
    except Exception: pass
    for refs in (tuple([load_face]), [load_face], VARIANT(pythoncom.VT_ARRAY|pythoncom.VT_VARIANT,[load_face]), VARIANT(pythoncom.VT_ARRAY|pythoncom.VT_DISPATCH,[load_face])):
        try: data.LoadReferences = refs; return
        except Exception: pass
    raise RuntimeError("LoadReferences失败")


def add_distance_motor(study, name, kind, direction_face, load_face, rel, disp, start, dur, reverse):
    data = study.CreateDefinition(77 if kind == "linear" else 78)
    set_refs(data, direction_face, load_face, rel, reverse)
    data.DistanceMotor(float(disp), float(start), float(dur))
    feat = study.CreateFeature(data)
    if feat is None: raise RuntimeError("CreateFeature返回空: " + name)
    rec = {"name": name, "type": "AEMLinearMotor" if kind == "linear" else "AEMRotationalMotor",
           "profile": "DistanceMotor", "displacement_input": float(disp), "displacement_unit": "m" if kind == "linear" else "rad",
           "start_time_s": float(start), "duration_s": float(dur), "reverse_input": bool(reverse),
           "motor_type_readback": int(data.MotorType), "motion_type_readback": int(data.MotionType)}
    return rec


def normalize_names(study):
    feats = list(study.GetMotionFeatures or [])
    for i, f in enumerate(feats):
        try: f.Name = "tmp_ref_motor_%02d" % i
        except Exception: pass
    for f in feats:
        d = a.call(f, "GetDefinition"); rel = d.RelativeComponent.Name2; tn = f.GetTypeName2
        target = None
        if rel == "TurretBase-1" and tn == "AEMRotationalMotor": target = "肩关节_高位展开"
        elif rel == "UpperArm-1" and tn == "AEMRotationalMotor": target = "肘关节_高位伸展"
        elif rel == "Forearm-1" and tn == "AEMRotationalMotor": target = "腕关节_保持工具朝下"
        elif rel == "WristCameraHead-1" and tn == "AEMLinearMotor": target = "长指_右_闭合80mm_贴紧大货" if bool(d.ReverseDirection) else "长指_左_闭合80mm_贴紧大货"
        if target:
            try: f.Name = target
            except Exception as exc: print("rename warning", target, exc, flush=True)
    return [f.Name for f in feats]


def wait_calc(study, timeout=90.0):
    t0 = time.time()
    while time.time()-t0 < timeout:
        try: t = float(study.GetTime); p = bool(study.IsPlaying)
        except Exception: t, p = DURATION, False
        if t >= DURATION-0.02 and not p: return True
        time.sleep(0.15)
    return False


def make_gif(paths, gif_path, scale=0.78):
    imgs = []
    for p in paths:
        im = Image.open(p).convert("RGB"); imgs.append(im.resize((int(im.width*scale), int(im.height*scale)), Image.LANCZOS))
    pal = imgs[len(imgs)//2].quantize(colors=128, method=Image.Quantize.MEDIANCUT)
    frames = [im.quantize(palette=pal, dither=Image.Dither.NONE) for im in imgs]
    frames[0].save(gif_path, save_all=True, append_images=frames[1:], duration=int(1000/FPS), loop=0, optimize=True, disposal=2)
    return gif_path


def assembly_box(comps, exclude=()):
    bs = []
    for n, c in comps.items():
        if any(n.startswith(p+"-") for p in exclude): continue
        bs.append(box(c))
    return [min(v[0] for v in bs), min(v[1] for v in bs), min(v[2] for v in bs), max(v[3] for v in bs), max(v[4] for v in bs), max(v[5] for v in bs)]


def box_dict(b): return {"min_x":round(b[0],1),"min_y":round(b[1],1),"min_z":round(b[2],1),"max_x":round(b[3],1),"max_y":round(b[4],1),"max_z":round(b[5],1)}


def main():
    FRAMES.mkdir(parents=True, exist_ok=True); PREVIEWS.mkdir(parents=True, exist_ok=True)
    for old in list(FRAMES.glob("frame_*")) + list(PREVIEWS.glob("*.bmp")):
        try: old.unlink()
        except Exception: pass
    sw = a.connect(True); errs = VARIANT(pythoncom.VT_BYREF|pythoncom.VT_I4,0); warns = VARIANT(pythoncom.VT_BYREF|pythoncom.VT_I4,0)
    asm = a.call(sw, "OpenDoc6", str(ASM_FILE), 2, 0, "", errs, warns)
    if asm is None: raise RuntimeError("打开A03-R总装失败 %s/%s" % (errs.value, warns.value))
    comps = get_comps(asm)
    initial = {k: box(comps[k+"-1"]) for k in TRACKED}; init_x = {k: xform(comps[k+"-1"]) for k in TRACKED}
    init_angle = {k: wrap(rot_z(init_x[k])) for k in TRACKED}
    print("initial boxes", initial, flush=True)
    mgr = asm.Extension.GetMotionStudyManager; names = list(mgr.GetMotionStudyNames); study = mgr.GetMotionStudy(names[0])
    if list(study.GetMotionFeatures or []): raise RuntimeError("算例已有马达；请恢复干净总装")
    mgr.ActivateMotionStudy(names[0]); time.sleep(0.8); study = mgr.GetMotionStudy(names[0]); study.SetDuration(DURATION)
    try: study.Name = "01_重载臂高位展开与长指抓取"
    except Exception: pass
    motors = []
    # 长指闭合
    head = comps["WristCameraHead-1"]
    for tag, jaw, rev in (("R", "LongFinger_R", True), ("L", "LongFinger_L", False)):
        child = comps[jaw+"-1"]
        dir_face = a.pick_plane_face(sw, head, "WristCameraHead.SLDPRT", 2, +1, 90.0)
        load_face = a.pick_plane_face(sw, child, jaw+".SLDPRT", 2, +1 if tag == "R" else -1,
                                      219.0 if tag == "R" else -219.0)
        rec = add_distance_motor(study, "长指_%s_闭合80mm_贴紧大货" % ("右" if tag == "R" else "左"), "linear", dir_face, load_face, head, JAW_STROKE, JAW_START, JAW_DURATION, rev)
        rec.update({"joint": jaw, "label": "右长指" if tag == "R" else "左长指", "stroke_mm": 80.0, "parent": "WristCameraHead"}); motors.append(rec); print("motor", rec, flush=True)
    # 肩/肘/腕
    for key, name, parent, child, rp, rc, delta_deg, rev in JOINTS:
        pcomp = comps[parent+"-1"]; ccomp = comps[child+"-1"]
        dir_face = a.pick_cyl_face(sw, pcomp, parent+".SLDPRT", rp, 2)
        load_face = a.pick_cyl_face(sw, ccomp, child+".SLDPRT", rc, 2)
        disp = abs(math.radians(delta_deg))
        rec = add_distance_motor(study, name, "rotary", dir_face, load_face, pcomp, disp, ARM_START, ARM_DURATION, rev)
        rec.update({"joint": key, "label": name, "delta_deg": round(delta_deg, 6), "delta_rad_input": round(disp, 8), "parent": parent, "child": child}); motors.append(rec); print("motor", rec, flush=True)
    print("normalized", normalize_names(study), flush=True)
    study.SetTime(0.0); asm.ClearSelection2(True); t0 = time.time(); calc = study.Calculate; print("Calculate ->", calc, flush=True)
    if not wait_calc(study): raise RuntimeError("Motion未在限时内到%.1fs" % DURATION)
    final = {k: box(comps[k+"-1"]) for k in TRACKED}; final_x = {k: xform(comps[k+"-1"]) for k in TRACKED}
    final_angle = {k: wrap(rot_z(final_x[k])) for k in TRACKED}
    print("final boxes", final, flush=True)
    # 夹爪
    parcel = final["BigParcel"]; jr = final["LongFinger_R"]; jl = final["LongFinger_L"]
    grip = {"jaw_open_pad_inner_span_mm": round(initial["LongFinger_R"][2] - initial["LongFinger_L"][5], 3),
            "jaw_closed_pad_inner_span_mm": round(jr[2] - jl[5], 3), "parcel_width_z_mm": round(parcel[5]-parcel[2], 3),
            "right_pad_to_parcel_gap_mm": round(jr[2]-parcel[5], 3), "left_pad_to_parcel_gap_mm": round(parcel[2]-jl[5], 3),
            "jaw_R_dz_mm": round(jr[2]-initial["LongFinger_R"][2], 3), "jaw_L_dz_mm": round(jl[5]-initial["LongFinger_L"][5], 3),
            "expected_jaw_R_dz_mm": -80.0, "expected_jaw_L_dz_mm": 80.0,
            "parcel_dimensions_xyz_mm": [round(parcel[3]-parcel[0],1), round(parcel[4]-parcel[1],1), round(parcel[5]-parcel[2],1)],
            "parcel_body_dimensions_xyz_mm": [260.0,160.0,220.0]}
    print("grip", grip, flush=True)
    if abs(grip["right_pad_to_parcel_gap_mm"]) > 0.2 or abs(grip["left_pad_to_parcel_gap_mm"]) > 0.2: raise RuntimeError("长指未贴住大货: %s" % grip)
    if abs(grip["jaw_R_dz_mm"]+80.0) > 0.5 or abs(grip["jaw_L_dz_mm"]-80.0) > 0.5: raise RuntimeError("长指行程错误: %s" % grip)
    # 姿态
    exp = {"UpperArm": wrap(DEPLOY[0]-R.STOW[0]), "Forearm": wrap(DEPLOY[1]-R.STOW[1]), "WristCameraHead": wrap(DEPLOY[2]-R.STOW[2])}
    angle_checks = {}
    for k in ("UpperArm", "Forearm", "WristCameraHead"):
        got = wrap(final_angle[k]-init_angle[k]); diff = wrap(got-exp[k])
        angle_checks[k] = {"initial_deg":round(init_angle[k],3),"final_deg":round(final_angle[k],3),"delta_deg":round(got,3),"expected_delta_deg":round(exp[k],3),"diff_deg":round(diff,3)}
        if abs(diff) > 1.5: raise RuntimeError("%s 角度错误: got %.2f exp %.2f" % (k, got, exp[k]))
    print("angles", angle_checks, flush=True)
    # 腕轴与相机位置
    wrist_final = [v*1000.0 for v in transform_point(final_x["WristCameraHead"], [R.WX/1000.0, R.WY/1000.0, 0.0])]
    wrist_err = math.sqrt(sum((wrist_final[i]-[600.0,2250.0,0.0][i])**2 for i in range(3)))
    if wrist_err > 2.0: raise RuntimeError("腕轴终点不对: %s" % wrist_final)
    cam_local = [(R.WX+157.0)/1000.0, (R.WY-145.0)/1000.0, 48.0/1000.0]
    cam_final = [v*1000.0 for v in transform_point(final_x["WristCameraHead"], cam_local)]
    # 高度/大货
    study.SetTime(0.0); robot_stow = assembly_box(comps, exclude=("BigParcel",)); carried_stow = assembly_box(comps)
    study.SetTime(DURATION); robot_final = assembly_box(comps, exclude=("BigParcel",)); carried_final = assembly_box(comps)
    height = {"stowed_robot_box_mm":box_dict(robot_stow),"stowed_robot_top_y_mm":round(robot_stow[4],1),
              "deployed_robot_box_mm":box_dict(robot_final),"deployed_robot_top_y_mm":round(robot_final[4],1),
              "wrist_axis_final_mm":[round(v,2) for v in wrist_final],"wrist_axis_above_1p8m_mm":round(wrist_final[1]-1800.0,1),
              "carried_box_final_mm":box_dict(carried_final),"cargo_bottom_final_y_mm":round(final["BigParcel"][1],2),
              "cargo_top_final_y_mm":round(final["BigParcel"][4],2),"cargo_bottom_above_1p8m_mm":round(final["BigParcel"][1]-1800.0,2)}
    print("height", height, flush=True)
    if robot_final[4] <= 1800.0: raise RuntimeError("整机高度未超过1.8m: %s" % height)
    if wrist_final[1] <= 1800.0: raise RuntimeError("腕轴没有到1.8m以上: %s" % wrist_final)
    if final["BigParcel"][1] <= 1800.0: raise RuntimeError("大货箱底没有到1.8m以上: %s" % final["BigParcel"])
    # 预览
    for t, name in ((0.0,"a03r_stowed"),(0.90,"a03r_closed"),(2.30,"a03r_mid"),(DURATION,"a03r_deployed")):
        study.SetTime(float(t)); asm.ShowNamedView2("*Isometric", 7); asm.ViewZoomtofit2(); time.sleep(0.35)
        bp = PREVIEWS/(name+".bmp"); asm.SaveBMP(str(bp),1400,1100)
        if bp.exists(): Image.open(bp).convert("RGB").save(PREVIEWS/(name+".png")); bp.unlink(); print("saved", name, flush=True)
    # 帧/GIF
    samples = []; n = int(round(DURATION*FPS))+1
    for i in range(n):
        t = min(DURATION, i/FPS); study.SetTime(t); asm.ShowNamedView2("*Isometric", 7); asm.ViewZoomtofit2(); time.sleep(0.10)
        bp = FRAMES/("frame_%03d.bmp" % i); asm.SaveBMP(str(bp),1400,1100)
        if not bp.exists(): raise RuntimeError("SaveBMP失败 %d" % i)
        png = FRAMES/("frame_%03d.png" % i); Image.open(bp).convert("RGB").save(png); bp.unlink()
        if i in (0,9,15,23,30,37,40):
            samples.append({"t_s":round(t,2),"parcel_center_mm":center(box(comps["BigParcel-1"])),
                            "wrist_axis_mm":[round(v*1000,2) for v in transform_point(xform(comps["WristCameraHead-1"]),[R.WX/1000,R.WY/1000,0])],
                            "jaw_R_box_mm":box(comps["LongFinger_R-1"]),"jaw_L_box_mm":box(comps["LongFinger_L-1"]),
                            "arm_z_deg":{k:round(wrap(rot_z(xform(comps[k+"-1"]))),2) for k in ("UpperArm","Forearm","WristCameraHead")}})
    paths = sorted(FRAMES.glob("frame_*.png")); gif = make_gif(paths, OUT/"AGV_A03R_Motion_Demo.gif"); print("GIF", gif.stat().st_size, len(paths), flush=True)
    # 保存回收拢姿态并重开
    study.SetTime(0.0); asm.ShowNamedView2("*Isometric",7); asm.ViewZoomtofit2(); time.sleep(0.3); asm.ClearSelection2(True)
    save_rc = asm.SaveAs3(str(ASM_FILE), 0, 1); print("save", save_rc, flush=True)
    sw.CloseAllDocuments(True); time.sleep(0.5)
    errs = VARIANT(pythoncom.VT_BYREF|pythoncom.VT_I4,0); warns = VARIANT(pythoncom.VT_BYREF|pythoncom.VT_I4,0)
    asm2 = a.call(sw, "OpenDoc6", str(ASM_FILE), 2, 0, "", errs, warns); mgr2 = asm2.Extension.GetMotionStudyManager; sn = list(mgr2.GetMotionStudyNames); mgr2.ActivateMotionStudy(sn[0]); time.sleep(0.9); st2 = mgr2.GetMotionStudy(sn[0]); feats = list(st2.GetMotionFeatures or [])
    reopen = {"reopened": asm2 is not None, "study_names": sn, "feature_names": [f.Name for f in feats], "feature_types": [f.GetTypeName2 for f in feats], "motor_count": len(feats), "duration_s": float(st2.GetDuration),
              "initial_boxes_mm": {k: box(get_comps(asm2)[k+"-1"]) for k in TRACKED}}
    print("reopen", reopen["feature_names"], reopen["feature_types"], reopen["duration_s"], flush=True)
    report = {"solidworks_revision": str(a.call(sw,"RevisionNumber")), "robot":"AGV-A03-R",
              "motion_study":"01_重载臂高位展开与长指抓取",
              "study_type":"5个真实马达：3个AEMRotationalMotor（肩J2/肘J3/腕J4）+2个AEMLinearMotor（长指R/L）；底盘/车轮/回转台固定",
              "duration_s":DURATION,"fps":FPS,"frame_count":len(paths),"solve_count":1,"solve_wall_time_s":round(time.time()-t0,2),
              "calculate_return":str(calc),"asserts_passed":True,"saved_rc":save_rc,
              "arm":{"shoulder_pivot_xy_mm":list(R.S), "upper_arm_mm":R.L1,"forearm_mm":R.L2,"arm_link_sum_mm":R.L1+R.L2,
                     "stow_angles_deg":list(R.STOW),"deployed_angles_deg":[round(v,6) for v in DEPLOY],
                     "deploy_target_wrist_mm":list(DEPLOY_TARGET),"final_wrist_axis_measured_mm":[round(v,2) for v in wrist_final],"wrist_error_mm":round(wrist_err,3)},
              "timeline":[{"phase":"长指闭合","start_s":JAW_START,"end_s":JAW_START+JAW_DURATION,"motion":"每指80 mm，开口380→220 mm"},
                          {"phase":"关节臂高位展开","start_s":ARM_START,"end_s":ARM_START+ARM_DURATION,"motion":"J2/J3/J4旋转，腕轴到(600,2250)，工具保持朝下"},
                          {"phase":"高位保持","start_s":ARM_START+ARM_DURATION,"end_s":DURATION}],
              "motors":motors,"grip_checks":grip,"angle_checks":angle_checks,"height_checks":height,
              "wrist_camera":{"lens_center_final_mm":[round(v,2) for v in cam_final],"nominal_axis":"腕部朝下时镜头名义朝前+X；FOV/俯仰/标定/识别未验证"},
              "front_sensor_pack":{"camera_lens_centers_mm":[[465.0,513.0,95.0],[465.0,513.0,167.0],[465.0,513.0,130.0]],"lidar_center_mm":[380.0,548.0,-230.0],"note":"前向RGB-D体积为示意：2镜头+IR；LiDAR puck"},
              "initial_boxes_mm":initial,"final_boxes_mm":final,"samples":samples,"reopen_check":reopen,
              "note":("A03-R按用户蓝图重做：大直径宽胎四轮、宽低底盘、粗壮大圆筒关节两段臂、腕部相机头+下挂细长两指爪。"
                      "Motion验证关节臂从收拢位展开：腕轴从(%.1f,%.1f) mm到(%.1f,%.1f) mm，整机最高%.1f mm（>1.8 m），大货箱底%.1f mm（>1.8 m）。"
                      "此变体驱动臂的3个旋转关节+长指2个线性马达；底盘/车轮/回转台固定，未验证行驶/转向。"
                      "大货箱从t=0起Lock在WristCameraHead上，代表已可靠夹持；不是接触/摩擦/夹持力/重力求解，没有松爪/放箱/完整取放闭环。"
                      "大货260×220×160 mm的姿态/承载、长指与关节承载、质量质心/稳定性均未校核；相机FOV/俯仰/识别未验证。") % (R.WX,R.WY,wrist_final[0],wrist_final[1],robot_final[4],final["BigParcel"][1])}
    (OUT/"motion_report.json").write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding="utf-8")
    print(json.dumps({k:report[k] for k in ("robot","frame_count","grip_checks","angle_checks","height_checks","wrist_camera","reopen_check")},ensure_ascii=False,indent=2)[:6000],flush=True)


if __name__ == "__main__":
    main()
