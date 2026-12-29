# -*- coding: utf-8 -*-
"""AGV-A03-H 高架长爪抓取式：高架固定姿态 + 4马达 Motion（长指闭合 + 腕部伸缩）。

时间轴（3.6 s @10 fps）：
  0.25–1.05 s  左右长指各向中心闭合60 mm，开口300→180 mm，贴住240×180×160 mm大货箱；
  1.20–2.00 s  两节腕部伸缩各伸出60 mm（合计120 mm），货箱随滑架前移；
  2.00–2.20 s  保持伸出；
  2.20–3.00 s  两节缩回0；
  3.00–3.60 s  高位保持夹持。
说明：高架姿态下三级升降与关节臂为固定件；大货箱由Lock配合从t=0起随LongGripperCarriage，
表示“已经可靠夹持”，不是接触/摩擦/夹持力/重力求解；没有松爪/放箱或完整取放闭环。
"""
from __future__ import annotations

import json
import math
import os
import sys
import time
from pathlib import Path

import pythoncom
from win32com.client import VARIANT
from PIL import Image

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))
import build_solidworks_model as a  # noqa: E402
import build_highreach_agv as h  # noqa: E402

OUT = ROOT / "outputs" / "solidworks_highreach"
FRAMES = OUT / "motion_frames"
PREVIEWS = OUT / "previews"
PROFILES = OUT / "motion_profiles"
ASM_FILE = OUT / "AGV_Cainiao_HighReach.SLDASM"
FPS = 10.0
DURATION = 3.6
JAW_START = 0.25
JAW_DURATION = 0.80
JAW_STROKE = 0.060
TEL_EXT_START = 1.20
TEL_EXT_END = 2.00
TEL_HOLD_UNTIL = 2.20
TEL_RETURN_END = 3.00
TEL_PEAK_TIME = 2.10
SHIFT = h.SHIFT_MM

# 用高架姿态计算腕部局部/世界坐标
a.STOW_ANGLES_DEG = h.TALL_ANGLES
BX, BY = a.arm_joint_points()["W"]
TRACKED = ["LongJaw_R", "LongJaw_L", "LongGripperCarriage", "BigParcel", "TelescopeStage1",
           "TelescopeStage2", "WristBoomBase", "HighShelf"]


def box(comp):
    return [round(float(v) * 1000.0, 2) for v in comp.GetBox(False, False)]


def get_comps(asm):
    return {c.Name2: c for c in asm.GetComponents(False)}


def xform(comp):
    return [float(v) for v in comp.Transform2.ArrayData]


def transform_point(arr, p):
    r = arr[:9]; t = arr[9:12]
    return [p[0]*r[0]+p[1]*r[3]+p[2]*r[6]+t[0],
            p[0]*r[1]+p[1]*r[4]+p[2]*r[7]+t[1],
            p[0]*r[2]+p[1]*r[5]+p[2]*r[8]+t[2]]


def center(bx):
    return [round((bx[0]+bx[3])/2.0, 2), round((bx[1]+bx[4])/2.0, 2), round((bx[2]+bx[5])/2.0, 2)]


def set_refs(data, direction_face, load_face, relative_comp, reverse=False):
    data.DirectionReference = direction_face
    data.ReverseDirection = bool(reverse)
    data.RelativeComponent = relative_comp
    try: data.Location = load_face
    except Exception: pass
    for refs in (tuple([load_face]), [load_face],
                 VARIANT(pythoncom.VT_ARRAY | pythoncom.VT_VARIANT, [load_face]),
                 VARIANT(pythoncom.VT_ARRAY | pythoncom.VT_DISPATCH, [load_face])):
        try:
            data.LoadReferences = refs
            return
        except Exception:
            last = None
    raise RuntimeError("LoadReferences设置失败")


def add_distance_motor(study, name, direction_face, load_face, relative_comp, displacement,
                       start, duration, reverse=False):
    data = study.CreateDefinition(77)  # linear
    set_refs(data, direction_face, load_face, relative_comp, reverse)
    data.DistanceMotor(float(displacement), float(start), float(duration))
    feat = study.CreateFeature(data)
    if feat is None: raise RuntimeError("CreateFeature返回空: " + name)
    try: feat.Name = name
    except Exception: pass
    return {"name": name, "type": "AEMLinearMotor", "profile": "DistanceMotor",
            "displacement_input": float(displacement), "displacement_unit": "m",
            "start_time_s": float(start), "duration_s": float(duration),
            "reverse_input": bool(reverse), "motor_type_readback": int(data.MotorType),
            "motion_type_readback": int(data.MotionType)}


def add_spline_motor(study, name, direction_face, load_face, relative_comp, csv_path):
    data = study.CreateDefinition(77)
    set_refs(data, direction_face, load_face, relative_comp, False)
    data.InterpolatedMotor(0, 0); ok = data.LoadSplineData(str(csv_path))
    if not ok: raise RuntimeError("LoadSplineData失败")
    feat = study.CreateFeature(data)
    if feat is None: raise RuntimeError("CreateFeature返回空: " + name)
    try: feat.Name = name
    except Exception: pass
    return {"name": name, "type": "AEMLinearMotor", "profile": "InterpolatedMotor(displacement spline)",
            "drive_type": int(data.DriveType), "interpolation_scheme": int(data.InterpolationScheme),
            "spline_data_time_value": [float(v) for v in data.SplineData],
            "csv": str(csv_path.relative_to(ROOT)).replace("\\", "/"),
            "motor_type_readback": int(data.MotorType), "motion_type_readback": int(data.MotionType)}


def smoothstep(u):
    u=max(0.0,min(1.0,u)); return u*u*(3.0-2.0*u)


def write_profile(stroke=0.060):
    PROFILES.mkdir(parents=True, exist_ok=True)
    p=PROFILES/"longjaw_telescope_each60_extend_hold_return.csv"
    ts=set(round(i*0.05,3) for i in range(int(round(DURATION/0.05))+1))
    for x in (0.0,DURATION,TEL_EXT_START,TEL_EXT_END,TEL_HOLD_UNTIL,TEL_RETURN_END): ts.add(round(x,3))
    rows=[]
    for t in sorted(ts):
        if t<=TEL_EXT_START: v=0.0
        elif t<TEL_EXT_END: v=stroke*smoothstep((t-TEL_EXT_START)/(TEL_EXT_END-TEL_EXT_START))
        elif t<=TEL_HOLD_UNTIL: v=stroke
        elif t<TEL_RETURN_END: v=stroke*(1-smoothstep((t-TEL_HOLD_UNTIL)/(TEL_RETURN_END-TEL_HOLD_UNTIL)))
        else: v=0.0
        rows.append("%.3f,%.6f"%(t,v))
    p.write_text("\n".join(rows)+"\n",encoding="utf-8",newline="\n")
    return p,rows


def normalize_names(study):
    feats=list(study.GetMotionFeatures or [])
    for i,f in enumerate(feats):
        try: f.Name="tmp_high_motor_%02d"%i
        except Exception: pass
    for f in feats:
        d=a.call(f,"GetDefinition"); rel=d.RelativeComponent.Name2; tn=f.GetTypeName2
        if rel=="LongGripperCarriage-1" and tn=="AEMLinearMotor":
            target="长指_右_闭合60mm_贴紧大货" if bool(d.ReverseDirection) else "长指_左_闭合60mm_贴紧大货"
        elif rel=="WristBoomBase-1" and tn=="AEMLinearMotor": target="一级伸缩_伸出60_保持_缩回"
        elif rel=="TelescopeStage1-1" and tn=="AEMLinearMotor": target="二级伸缩_伸出60_保持_缩回"
        else: target=None
        if target:
            try: f.Name=target
            except Exception as exc: print("rename warning",target,exc,flush=True)
    return [f.Name for f in feats]


def wait_calculated(study, timeout=60.0):
    t0=time.time()
    while time.time()-t0<timeout:
        try: t=float(study.GetTime); playing=bool(study.IsPlaying)
        except Exception: t,playing=DURATION,False
        if t>=DURATION-0.02 and not playing: return True
        time.sleep(0.15)
    return False


def make_gif(paths,gif_path,scale=0.78):
    imgs=[]
    for p in paths:
        im=Image.open(p).convert("RGB"); imgs.append(im.resize((int(im.width*scale),int(im.height*scale)),Image.LANCZOS))
    pal=imgs[len(imgs)//2].quantize(colors=128,method=Image.Quantize.MEDIANCUT)
    frames=[im.quantize(palette=pal,dither=Image.Dither.NONE) for im in imgs]
    frames[0].save(gif_path,save_all=True,append_images=frames[1:],duration=int(1000/FPS),loop=0,optimize=True,disposal=2)
    return gif_path


def assembly_box(comps,exclude=()):
    bs=[]
    for n,c in comps.items():
        if any(n.startswith(p+"-") for p in exclude): continue
        bs.append(box(c))
    return [min(v[0] for v in bs),min(v[1] for v in bs),min(v[2] for v in bs),
            max(v[3] for v in bs),max(v[4] for v in bs),max(v[5] for v in bs)]


def box_dict(b):
    return {"min_x":round(b[0],1),"min_y":round(b[1],1),"min_z":round(b[2],1),
            "max_x":round(b[3],1),"max_y":round(b[4],1),"max_z":round(b[5],1)}


def main():
    FRAMES.mkdir(parents=True,exist_ok=True); PREVIEWS.mkdir(parents=True,exist_ok=True)
    for old in list(FRAMES.glob("frame_*"))+list(PREVIEWS.glob("*.bmp")):
        try: old.unlink()
        except Exception: pass
    sw=a.connect(True)
    errs=VARIANT(pythoncom.VT_BYREF|pythoncom.VT_I4,0); warns=VARIANT(pythoncom.VT_BYREF|pythoncom.VT_I4,0)
    asm=a.call(sw,"OpenDoc6",str(ASM_FILE),2,0,"",errs,warns)
    if asm is None: raise RuntimeError("打开高架总装失败 %s/%s"%(errs.value,warns.value))
    comps=get_comps(asm)
    initial={k:box(comps[k+"-1"]) for k in TRACKED}
    init_x={k:xform(comps[k+"-1"]) for k in TRACKED}
    print("initial boxes",initial,flush=True)
    mgr=asm.Extension.GetMotionStudyManager; names=list(mgr.GetMotionStudyNames); study=mgr.GetMotionStudy(names[0])
    existing=list(study.GetMotionFeatures or [])
    if existing: raise RuntimeError("算例已有%d个运动特征；请恢复干净总装"%len(existing))
    mgr.ActivateMotionStudy(names[0]); time.sleep(0.8); study=mgr.GetMotionStudy(names[0]); study.SetDuration(DURATION)
    try: study.Name="01_高架长爪夹持与大货伸缩"
    except Exception: pass
    motors=[]
    # 长指闭合
    carriage=comps["LongGripperCarriage-1"]
    palm_side_z=190.0
    for tag,jaw,outer_z,rev,label in (("R","LongJaw_R",175.0,True,"长指右"),("L","LongJaw_L",-175.0,False,"长指左")):
        child=comps[jaw+"-1"]
        dir_face=a.pick_plane_face(sw,carriage,"LongGripperCarriage.SLDPRT",2,+1,palm_side_z)
        load_face=a.pick_plane_face(sw,child,jaw+".SLDPRT",2,+1 if tag=="R" else -1,outer_z)
        rec=add_distance_motor(study,"长指_%s_闭合60mm_贴紧大货"%("右" if tag=="R" else "左"),dir_face,load_face,carriage,JAW_STROKE,JAW_START,JAW_DURATION,rev)
        rec.update({"joint":jaw,"label":label,"stroke_mm":JAW_STROKE*1000,"parent":"LongGripperCarriage"}); motors.append(rec); print("motor",rec,flush=True)
    profile,rows=write_profile(0.060)
    for child,parent,pfront,cfront in (("TelescopeStage1","WristBoomBase",BX+82.0,BX+100.0),("TelescopeStage2","TelescopeStage1",BX+100.0,BX+115.0)):
        pcomp=comps[parent+"-1"]; ccomp=comps[child+"-1"]
        dir_face=a.pick_plane_face(sw,pcomp,parent+".SLDPRT",0,+1,pfront)
        load_face=a.pick_plane_face(sw,ccomp,child+".SLDPRT",0,+1,cfront)
        rec=add_spline_motor(study,("一级伸缩_伸出60_保持_缩回" if child=="TelescopeStage1" else "二级伸缩_伸出60_保持_缩回"),dir_face,load_face,pcomp,profile)
        rec.update({"joint":child,"label":("一级伸缩" if child=="TelescopeStage1" else "二级伸缩"),"stroke_mm":60.0,"parent":parent}); motors.append(rec); print("motor",rec,flush=True)
    normalized=normalize_names(study); print("normalized",normalized,flush=True)
    study.SetTime(0.0); asm.ClearSelection2(True); t0=time.time(); calc=study.Calculate; print("Calculate ->",calc,flush=True)
    if not wait_calculated(study): raise RuntimeError("Motion未在限时内到%.1fs"%DURATION)
    final={k:box(comps[k+"-1"]) for k in TRACKED}; final_x={k:xform(comps[k+"-1"]) for k in TRACKED}
    print("final boxes",final,flush=True)
    # 夹爪检查
    parcel=final["BigParcel"]; jr=final["LongJaw_R"]; jl=final["LongJaw_L"]
    grip={"jaw_open_pad_inner_span_mm":round(initial["LongJaw_R"][2]-initial["LongJaw_L"][5],3),
          "jaw_closed_pad_inner_span_mm":round(jr[2]-jl[5],3),
          "parcel_width_z_mm":round(parcel[5]-parcel[2],3),
          "right_pad_to_parcel_gap_mm":round(jr[2]-parcel[5],3),
          "left_pad_to_parcel_gap_mm":round(parcel[2]-jl[5],3),
          "jaw_R_dz_mm":round(jr[2]-initial["LongJaw_R"][2],3),"jaw_L_dz_mm":round(jl[5]-initial["LongJaw_L"][5],3),
          "expected_jaw_R_dz_mm":-60.0,"expected_jaw_L_dz_mm":60.0,
          "parcel_dimensions_xyz_mm":[round(parcel[3]-parcel[0],1),round(parcel[4]-parcel[1],1),round(parcel[5]-parcel[2],1)]}
    print("grip",grip,flush=True)
    if abs(grip["right_pad_to_parcel_gap_mm"])>0.2 or abs(grip["left_pad_to_parcel_gap_mm"])>0.2: raise RuntimeError("长指未贴住大货两侧: %s"%grip)
    if abs(grip["jaw_R_dz_mm"]+60.0)>0.5 or abs(grip["jaw_L_dz_mm"]-60.0)>0.5: raise RuntimeError("长指行程错误: %s"%grip)
    # 伸缩峰值采样
    study.SetTime(TEL_PEAK_TIME); ext={k:box(comps[k+"-1"]) for k in TRACKED}; ext_c={k:center(ext[k]) for k in ("BigParcel","LongGripperCarriage")}
    tel={"peak_sample_time_s":TEL_PEAK_TIME,
         "stage1_dx_mm":round(ext["TelescopeStage1"][0]-initial["TelescopeStage1"][0],3),
         "stage2_dx_mm":round(ext["TelescopeStage2"][0]-initial["TelescopeStage2"][0],3),
         "carriage_dx_mm":round(ext["LongGripperCarriage"][0]-initial["LongGripperCarriage"][0],3),
         "parcel_dx_mm":round(ext_c["BigParcel"][0]-center(initial["BigParcel"])[0],3),
         "parcel_center_at_peak_mm":ext_c["BigParcel"],"parcel_box_at_peak_mm":ext["BigParcel"],
         "expected_stage1_dx_mm":60.0,"expected_stage2_dx_mm":120.0,"expected_parcel_dx_mm":120.0}
    print("telescope",tel,flush=True)
    if abs(tel["stage1_dx_mm"]-60)>1.0 or abs(tel["stage2_dx_mm"]-120)>1.0 or abs(tel["parcel_dx_mm"]-120)>1.2: raise RuntimeError("伸缩/随动错误: %s"%tel)
    # 终点缩回与高度检查
    fin_c=center(final["BigParcel"]); init_c=center(initial["BigParcel"])
    retr={"final_stage1_dx_mm":round(final["TelescopeStage1"][0]-initial["TelescopeStage1"][0],3),
          "final_stage2_dx_mm":round(final["TelescopeStage2"][0]-initial["TelescopeStage2"][0],3),
          "final_parcel_center_mm":fin_c,"initial_parcel_center_mm":init_c,
          "parcel_bottom_initial_mm":round(initial["BigParcel"][1],2),
          "parcel_bottom_final_mm":round(final["BigParcel"][1],2),
          "shelf_support_top_mm":1830.0,
          "parcel_bottom_above_1p8m_mm":round(initial["BigParcel"][1]-1800.0,2)}
    print("retract",retr,flush=True)
    if abs(retr["final_stage1_dx_mm"])>0.6 or abs(retr["final_stage2_dx_mm"])>0.6: raise RuntimeError("未缩回: %s"%retr)
    if abs(retr["parcel_bottom_initial_mm"]-1830.0)>0.5: raise RuntimeError("大货未落在1.83 m高位货架面: %s"%retr)
    # 固定高架机器人本体的最高/最高包围盒（不含大货与货架）
    study.SetTime(0.0); robot0=assembly_box(comps,exclude=("BigParcel","HighShelf"))
    study.SetTime(TEL_PEAK_TIME); robot_ext=assembly_box(comps,exclude=("BigParcel","HighShelf")); carried_ext=assembly_box(comps,exclude=("HighShelf",))
    study.SetTime(DURATION); robot_fin=assembly_box(comps,exclude=("BigParcel","HighShelf")); carried_fin=assembly_box(comps,exclude=("HighShelf",))
    height={"robot_box_mm":box_dict(robot0),"robot_height_mm":round(robot0[4]-robot0[1],1),"robot_max_y_mm":round(robot0[4],1),
            "robot_above_1p8m_mm":round(robot0[4]-1800.0,1),"extended_carried_box_mm":box_dict(carried_ext),"final_carried_box_mm":box_dict(carried_fin)}
    print("height",height,flush=True)
    if robot0[4] <= 1800.0: raise RuntimeError("高架机器人本体高度未超过1.8 m: %s"%height)
    # 相机位置（WristBoomBase固定：局部镜头中心=(BX+93.2,BY+78,0)，世界应+BX900）
    cam_local=[(BX+93.2)/1000.0,(BY+78.0)/1000.0,0.0]; cam_w=[v*1000.0 for v in transform_point(final_x["WristBoomBase"],cam_local)]
    cam_expected=[BX+93.2,BY+78.0+SHIFT,0.0]; cam_err=math.sqrt(sum((cam_w[i]-cam_expected[i])**2 for i in range(3)))
    print("camera world",cam_w,"expected",cam_expected,"err",cam_err,flush=True)
    # 预览
    for t,name in ((0.0,"a03h_initial_open"),(1.10,"a03h_closed"),(TEL_PEAK_TIME,"a03h_extended"),(DURATION,"a03h_retracted")):
        study.SetTime(float(t)); asm.ShowNamedView2("*Isometric",7); asm.ViewZoomtofit2(); time.sleep(0.35)
        bp=PREVIEWS/(name+".bmp"); asm.SaveBMP(str(bp),1400,1100)
        if bp.exists(): Image.open(bp).convert("RGB").save(PREVIEWS/(name+".png")); bp.unlink(); print("saved",name,flush=True)
    # 帧/GIF
    samples=[]; fps=FPS; n=int(round(DURATION*FPS))+1
    for i in range(n):
        t=min(DURATION,i/fps); study.SetTime(t); asm.ShowNamedView2("*Isometric",7); asm.ViewZoomtofit2(); time.sleep(0.10)
        bp=FRAMES/("frame_%03d.bmp"%i); asm.SaveBMP(str(bp),1400,1100)
        if not bp.exists(): raise RuntimeError("SaveBMP失败 %d"%i)
        png=FRAMES/("frame_%03d.png"%i); Image.open(bp).convert("RGB").save(png); bp.unlink()
        if i in (0,10,12,20,21,30,36):
            samples.append({"t_s":round(t,2),"parcel_center_mm":center(box(comps["BigParcel-1"])),
                            "jaw_R_box_mm":box(comps["LongJaw_R-1"]),"jaw_L_box_mm":box(comps["LongJaw_L-1"]),
                            "stage1_box_mm":box(comps["TelescopeStage1-1"]),"stage2_box_mm":box(comps["TelescopeStage2-1"])})
    paths=sorted(FRAMES.glob("frame_*.png")); gif=make_gif(paths,OUT/"AGV_HighReach_Motion_Demo.gif"); print("GIF",gif.stat().st_size,len(paths),flush=True)
    # 保存回初始姿态并重开核对
    study.SetTime(0.0); asm.ShowNamedView2("*Isometric",7); asm.ViewZoomtofit2(); time.sleep(0.3); asm.ClearSelection2(True)
    save_rc=asm.SaveAs3(str(ASM_FILE),0,1); print("save",save_rc,flush=True)
    sw.CloseAllDocuments(True); time.sleep(0.5)
    errs=VARIANT(pythoncom.VT_BYREF|pythoncom.VT_I4,0); warns=VARIANT(pythoncom.VT_BYREF|pythoncom.VT_I4,0)
    asm2=a.call(sw,"OpenDoc6",str(ASM_FILE),2,0,"",errs,warns); mgr=asm2.Extension.GetMotionStudyManager; sn=list(mgr.GetMotionStudyNames); mgr.ActivateMotionStudy(sn[0]); time.sleep(0.9); st2=mgr.GetMotionStudy(sn[0]); feats=list(st2.GetMotionFeatures or [])
    reopen={"reopened":asm2 is not None,"study_names":sn,"feature_names":[f.Name for f in feats],"feature_types":[f.GetTypeName2 for f in feats],"motor_count":len(feats),"duration_s":float(st2.GetDuration),
            "initial_boxes_mm":{k:box(get_comps(asm2)[k+"-1"]) for k in TRACKED}}
    print("reopen",reopen["feature_names"],reopen["feature_types"],reopen["duration_s"],flush=True)
    report={"solidworks_revision":str(a.call(sw,"RevisionNumber")),"robot":"AGV-A03-H",
            "motion_study":"01_高架长爪夹持与大货伸缩","study_type":"高架固定姿态 + 4个AEMLinearMotor（长指2、腕部伸缩2）的运动学算例",
            "duration_s":DURATION,"fps":FPS,"frame_count":len(paths),"solve_count":1,"solve_wall_time_s":round(time.time()-t0,2),
            "calculate_return":str(calc),"asserts_passed":True,"saved_rc":save_rc,
            "timeline":[{"phase":"初始张开/货箱落在1.83m货架","start_s":0.0,"end_s":JAW_START},
                        {"phase":"长指闭合","start_s":JAW_START,"end_s":JAW_START+JAW_DURATION,"motion":"左右各60mm，开口300→180mm"},
                        {"phase":"伸缩伸出","start_s":TEL_EXT_START,"end_s":TEL_EXT_END,"motion":"两节各60mm，合计120mm"},
                        {"phase":"保持伸出","start_s":TEL_EXT_END,"end_s":TEL_HOLD_UNTIL},
                        {"phase":"伸缩缩回","start_s":TEL_HOLD_UNTIL,"end_s":TEL_RETURN_END,"motion":"两节回到0"},
                        {"phase":"高位保持夹持","start_s":TEL_RETURN_END,"end_s":DURATION}],
            "motors":motors,"telescope_profile_csv":str(profile.relative_to(ROOT)).replace("\\","/"),"telescope_profile_rows_time_value":rows,
            "grip_checks":grip,"telescope_checks":tel,"retract_checks":retr,"height_checks":height,
            "shelf":{"support_top_y_mm":1830.0,"above_1p8m_by_mm":30.0,"part":"HighShelf","note":"顶板顶面y=1830，前缘装饰条最高1834但不承托货箱"},
            "wrist_camera_lens_world_mm": [round(v,2) for v in cam_w],"wrist_camera_lens_expected_mm":cam_expected,"wrist_camera_lens_error_mm":round(cam_err,3),
            "wrist_axis_world_mm":[round(BX,2),round(BY+SHIFT,2),0.0],
            "initial_boxes_mm":initial,"final_boxes_mm":final,"samples":samples,"reopen_check":reopen,
            "note":("A03-H由A03衍生，三级升降和关节臂为高架固定件，Motion只驱动长指与伸缩。"
                    "大货箱from t=0用Lock锁定在LongGripperCarriage上，代表已经可靠夹持；不是接触/摩擦/夹持力/重力求解，也没有松爪/放箱/完整取放闭环。"
                    "高架姿态下机器人本体最高约%.1f mm（>1800），货箱底面落在y=1830 mm高位货架台面；升降/关节臂的折叠运输与0.40 m行驶圆未在本变体验证。"
                    "腕部相机结构位置固定随腕，FOV/俯仰/标定/识别算法未验证。") % robot0[4]}
    (OUT/"motion_report.json").write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding="utf-8")
    print(json.dumps({k:report[k] for k in ("robot","frame_count","grip_checks","telescope_checks","retract_checks","height_checks","wrist_camera_lens_world_mm","reopen_check")},ensure_ascii=False,indent=2)[:5000],flush=True)


if __name__=="__main__":
    main()
