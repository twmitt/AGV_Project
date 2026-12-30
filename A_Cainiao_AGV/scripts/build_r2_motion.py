# -*- coding: utf-8 -*-
"""AGV-A03-R2：STOW↔展开 Motion 动作链 + L1–L6 层位关节角表。

- 打开 R2 主总装，另存为同目录的 AGV_Cainiao_A03R2_Motion.SLDASM（零件引用不变），
  将臂/腕/两指放到 STOW 收拢姿态，货箱仍 Lock 在货台上（运输态）。
- 建立 1 个真实 Motion 算例：3 个 AEMRotationalMotor（J2 肩 / J3 肘 / J4 腕），
  0.20–3.60 s 从 STOW 转到概念展开位 (305,2250) mm，工具保持朝下，3.60–4.00 s 保持。
- 导出 41 帧、GIF、motion_report.json 与 r2_layer_angles.json（L1–L6 层位调用表）。
- 主总装 AGV_Cainiao_A03R2.SLDASM 不改动。
"""
from __future__ import annotations
import json
import math
import shutil
import sys
import time
from pathlib import Path

import pythoncom
from PIL import Image
from win32com.client import VARIANT

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))
import build_solidworks_model as a
import build_ref_agv as R
import build_ref_motion as M
import build_r2_agv as B2

OUT = B2.OUT
ASM_FILE = B2.ASM_FILE
MOTION_ASM = OUT / "AGV_Cainiao_A03R2_ActionChain.SLDASM"
FRAMES = OUT / "motion_frames"
PREVIEWS = OUT / "previews"
REPORT = OUT / "motion_report.json"
LAYERS = OUT / "r2_layer_angles.json"

DURATION = 4.0
FPS = 10.0
ARM_START = 0.20
ARM_DURATION = 3.40
TRACKED = ["UpperArm", "Forearm", "WristCameraHead", "CleanFinger_R", "CleanFinger_L",
           "CargoPlatform", "BigParcel", "DownCamera"]

# 层位调用基准：停靠后货架面/工具TCP 距车体坐标 x=700 mm（伸出货台前缘 90 mm），
# 腕工具朝下(-Y)，两指指尖中点(TCP)在腕轴 -Y 方向 FINGER_TIP_DROP = 497 mm、
# +X 方向 TOOL_DX = 50 mm（FINGER_CX = WX + 50，腕头世界旋转为 0）。
LAYER_REACH_X = 700.0
FINGER_TIP_DROP = (B2.WY - B2.FINGER_TOP) + B2.FINGER_LEN  # 242 + 255 = 497 mm
TOOL_DX = B2.FINGER_CX - B2.WX                              # = 50 mm
SHOULDER_W = (B2.S[0] + B2.ARM_SHIFT_X, B2.S[1])            # 世界肩 (10,650)；局部肩(100,650)后移90
LAYER_HEIGHTS = [300.0, 600.0, 900.0, 1200.0, 1500.0, 1800.0]


def wrap(deg):
    while deg > 180.0:
        deg -= 360.0
    while deg <= -180.0:
        deg += 360.0
    return deg


def ik_angles(tx, ty, s=SHOULDER_W, l1=B2.L1, l2=B2.L2):
    """与 A03-R/A03-R2 一致的肘下分支逆解；tx/ty 为世界腕轴坐标，s 为世界肩 (10,650)。
    返回世界绝对角 (J2, J3, J4) 与肩→腕距离 r。早期版本误用局部肩 (100,650)，
    会与后移 90 mm 后的世界肩差 90 mm，本版已统一为世界坐标。"""
    dx, dy = tx - s[0], ty - s[1]
    r = math.hypot(dx, dy)
    c = (r * r - l1 * l1 - l2 * l2) / (2.0 * l1 * l2)
    if abs(c) > 1.0:
        raise RuntimeError("层位目标不可达: (%.1f, %.1f) r=%.1f" % (tx, ty, r))
    th2 = -math.acos(c)
    alpha = math.atan2(dy, dx)
    th1 = alpha - math.atan2(l2 * math.sin(th2), l1 + l2 * math.cos(th2))
    return (math.degrees(th1), math.degrees(th1 + th2), -90.0), r


def relative_deltas(abs_angles, stow=R.STOW):
    """从 STOW 绝对角到目标绝对角的三个关节相对增量（J2 肩、J3 肘、J4 腕）。"""
    return (
        abs_angles[0] - stow[0],
        (abs_angles[1] - abs_angles[0]) - (stow[1] - stow[0]),
        wrap((abs_angles[2] - abs_angles[1]) - (stow[2] - stow[1])),
    )


def build_layer_table():
    """L1–L6 层位关节角表，供 C 按层号调用；附带 STOW 与 R2 概念展开基准。"""
    deploy_abs = tuple(B2.arm_pose_transforms()["deploy_angles_deg"])
    stow_w = (B2.S[0] + B2.L1 * math.cos(math.radians(R.STOW[0]))
              + B2.L2 * math.cos(math.radians(R.STOW[1])) + B2.ARM_SHIFT_X,
              B2.S[1] + B2.L1 * math.sin(math.radians(R.STOW[0]))
              + B2.L2 * math.sin(math.radians(R.STOW[1])))
    rows = []
    for idx, h in enumerate(LAYER_HEIGHTS, start=1):
        tx, ty = LAYER_REACH_X, h                     # 工具TCP（指尖/货箱底接触点）
        wx, wy = tx - TOOL_DX, ty + FINGER_TIP_DROP  # 对应世界腕轴
        abs_ang, r = ik_angles(wx, wy)
        rel = relative_deltas(abs_ang)
        elbow = (SHOULDER_W[0] + B2.L1 * math.cos(math.radians(abs_ang[0])),
                 SHOULDER_W[1] + B2.L1 * math.sin(math.radians(abs_ang[0])))
        fk_w = (elbow[0] + B2.L2 * math.cos(math.radians(abs_ang[1])),
                elbow[1] + B2.L2 * math.sin(math.radians(abs_ang[1])))
        fk_err = math.hypot(fk_w[0] - wx, fk_w[1] - wy)
        if fk_err > 0.01:
            raise RuntimeError("层位 %s IK/FK 不一致: %.3f mm" % ("L%d" % idx, fk_err))
        rows.append({
            "layer": "L%d" % idx,
            "shelf_surface_y_mm": h,
            "tool_tcp_target_mm": [round(tx, 2), round(ty, 2), 0.0],
            "wrist_axis_target_mm": [round(wx, 2), round(wy, 2), 0.0],
            "finger_tip_target_mm": [round(tx, 2), round(h, 2), 0.0],
            "elbow_xy_mm": [round(v, 2) for v in elbow],
            "reach_r_mm": round(r, 2),
            "reach_margin_mm": round(B2.L1 + B2.L2 - r, 2),
            "fk_check_error_mm": round(fk_err, 6),
            "absolute_angles_deg": {
                "J2_shoulder": round(abs_ang[0], 6),
                "J3_forearm": round(abs_ang[1], 6),
                "J4_wrist": round(abs_ang[2], 6),
            },
            "relative_delta_from_stow_deg": {
                "J2_shoulder": round(rel[0], 6),
                "J3_elbow": round(rel[1], 6),
                "J4_wrist": round(rel[2], 6),
            },
        })
    return {
        "robot": "AGV-A03-R2",
        "source": "scripts/build_r2_motion.py（解析FK/IK，与SolidWorks Motion同一臂几何）",
        "revision_note": "本版统一为世界坐标系：世界肩(10,650)、腕轴→工具TCP偏移(+50,−497) mm；"
                         "旧版IK误用局部肩(100,650)且把wrist_x=700当成腕轴，导致角度对应世界腕轴x=610。",
        "arm_geometry_mm": {
            "shoulder_world_xy": list(SHOULDER_W),
            "upper_arm": B2.L1, "forearm": B2.L2, "arm_shift_x": B2.ARM_SHIFT_X,
            "tool_dir": "-Y（朝下）",
            "finger_tip_drop_below_wrist": FINGER_TIP_DROP,
            "tool_tcp_offset_from_wrist_mm": [TOOL_DX, -FINGER_TIP_DROP, 0.0],
        },
        "layer_height_basis": "D6 §2 / A_结构与机构设计说明 §2：L1–L6 层板承载面 0.30/0.60/0.90/1.20/1.50/1.80 m",
        "docking_reference": {
            "tool_tcp_x_mm": LAYER_REACH_X,
            "wrist_x_mm": LAYER_REACH_X - TOOL_DX,
            "note": "以停靠后货架面/工具TCP距车体坐标 x=700 mm（货台前缘 x=610 外 90 mm）为调用基准，"
                    "对应腕轴 x=650 mm；实际站位变化时 C 用同一 IK(腕轴x, 腕轴y) 重算，不要直接套用角度。",
        },
        "stow_reference": {
            "absolute_angles_deg": list(R.STOW),
            "wrist_axis_mm": [round(v, 2) for v in stow_w],
        },
        "r2_concept_deploy_reference": {
            "absolute_angles_deg": [round(v, 6) for v in deploy_abs],
            "relative_delta_from_stow_deg": [round(v, 6) for v in relative_deltas(deploy_abs)],
            "wrist_axis_mm": [B2.TARGET_WRIST[0] + B2.ARM_SHIFT_X, B2.TARGET_WRIST[1], 0.0],
        },
        "layers": rows,
        "boundary": [
            "这些是运动学目标角，不含碰撞/动力学/力控校验；L1–L6 取放实际站位与货架干涉需 C/D 联调复核。",
            "腕部相机与下视相机参数仍是设计标称值，未做实机标定，不能以层位角表代替视觉对准闭环。",
            "货箱在 R2 主模型与 Motion 中均 Lock 在货台上（运输态）；取放闭环的运动学规划层见 "
            "outputs/solidworks_r2/r2_pickplace_plan.json 与 docs/AGV-A03R2_取放闭环动作链.md，"
            "但未在 SolidWorks Motion 中建接触/松爪/重力求解。",
        ],
    }


def set_stow_pose(sw, asm):
    """把臂/腕/两指设到 STOW 收拢态（仅沿 -X 后移 90 mm，姿态角与零件基准一致）。"""
    mo = B2._comgen_module()
    typed_sw = mo.ISldWorks(sw._oleobj_)
    mu = mo.IMathUtility(typed_sw.GetMathUtility()._oleobj_)
    xf = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0,
          B2.ARM_SHIFT_X / 1000.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0]
    comps = M.get_comps(asm)
    for key in ("TurretBase", "UpperArm", "Forearm", "WristCameraHead", "CleanFinger_R", "CleanFinger_L"):
        arr = VARIANT(pythoncom.VT_ARRAY | pythoncom.VT_R8, tuple(float(v) for v in xf))
        tr = mu.CreateTransform(arr)
        ok = mo.IComponent2(comps[key + "-1"]._oleobj_).SetTransformAndSolve2(tr)
        if not ok:
            raise RuntimeError("设置STOW姿态失败: " + key)
    a._activate(sw, asm)
    a._rebuild(asm)
    return comps


def main():
    FRAMES.mkdir(parents=True, exist_ok=True)
    PREVIEWS.mkdir(parents=True, exist_ok=True)
    # 复用单个临时BMP，避免批量删除旧帧
    tmp_bmp = OUT / "_motion_tmp.bmp"

    sw = a.connect(True)
    errs = VARIANT(pythoncom.VT_BYREF | pythoncom.VT_I4, 0)
    warns = VARIANT(pythoncom.VT_BYREF | pythoncom.VT_I4, 0)
    # 从主总装复制一份作为动作链专用装配，主总装的概念展开姿态保持不变
    if MOTION_ASM.exists():
        raise RuntimeError("动作链装配已存在；如需重建请先移走旧文件")
    shutil.copy2(ASM_FILE, MOTION_ASM)
    asm = a.call(sw, "OpenDoc6", str(MOTION_ASM), 2, 0, "", errs, warns)
    if asm is None:
        raise RuntimeError("打开R2动作链装配失败 %s/%s" % (errs.value, warns.value))
    print("motion assembly copy", MOTION_ASM.exists(), MOTION_ASM.stat().st_size, flush=True)
    comps = set_stow_pose(sw, asm)
    initial = {k: M.box(comps[k + "-1"]) for k in TRACKED}
    init_x = {k: M.xform(comps[k + "-1"]) for k in TRACKED}
    init_angle = {k: M.wrap(M.rot_z(init_x[k])) for k in TRACKED}
    print("initial boxes", initial, flush=True)

    deploy_abs = tuple(B2.arm_pose_transforms()["deploy_angles_deg"])
    deltas = relative_deltas(deploy_abs)
    joint_specs = [
        ("J2", "R2_肩关节_STOW至展开", "TurretBase", "UpperArm", 0.070, 0.150, deltas[0]),
        ("J3", "R2_肘关节_STOW至展开", "UpperArm", "Forearm", 0.055, 0.130, deltas[1]),
        ("J4", "R2_腕关节_保持工具朝下", "Forearm", "WristCameraHead", 0.050, 0.095, deltas[2]),
    ]
    mgr = asm.Extension.GetMotionStudyManager
    names = list(mgr.GetMotionStudyNames)
    study = mgr.GetMotionStudy(names[0])
    if list(study.GetMotionFeatures or []):
        raise RuntimeError("动作链算例已有马达；请从干净的总装副本重跑")
    mgr.ActivateMotionStudy(names[0])
    time.sleep(0.8)
    study = mgr.GetMotionStudy(names[0])
    study.SetDuration(DURATION)
    try:
        study.Name = "01_R2_STOW至展开动作链"
    except Exception:
        pass

    motors = []
    for key, name, parent, child, rp, rc, delta_deg in joint_specs:
        pcomp = comps[parent + "-1"]
        ccomp = comps[child + "-1"]
        dir_face = a.pick_cyl_face(sw, pcomp, parent + ".SLDPRT", rp, 2)
        load_face = a.pick_cyl_face(sw, ccomp, child + ".SLDPRT", rc, 2)
        disp = abs(math.radians(delta_deg))
        rec = M.add_distance_motor(study, name, "rotary", dir_face, load_face,
                                   pcomp, disp, ARM_START, ARM_DURATION, delta_deg > 0)
        rec.update({"joint": key, "label": name, "delta_deg": round(delta_deg, 6),
                    "parent": parent, "child": child})
        motors.append(rec)
        print("motor", rec, flush=True)
    print("created features", [f.Name for f in (study.GetMotionFeatures or [])], flush=True)

    study.SetTime(0.0)
    asm.ClearSelection2(True)
    t0 = time.time()
    calc = study.Calculate
    print("Calculate ->", calc, flush=True)
    if not M.wait_calc(study, timeout=120.0):
        raise RuntimeError("Motion未在限时内到%.1fs" % DURATION)

    final = {k: M.box(comps[k + "-1"]) for k in TRACKED}
    final_x = {k: M.xform(comps[k + "-1"]) for k in TRACKED}
    final_angle = {k: M.wrap(M.rot_z(final_x[k])) for k in TRACKED}
    print("final boxes", final, flush=True)

    exp = {"UpperArm": wrap(deploy_abs[0] - R.STOW[0]),
           "Forearm": wrap(deploy_abs[1] - R.STOW[1]),
           "WristCameraHead": wrap(deploy_abs[2] - R.STOW[2])}
    angle_checks = {}
    for k in ("UpperArm", "Forearm", "WristCameraHead"):
        got = M.wrap(final_angle[k] - init_angle[k])
        diff = M.wrap(got - exp[k])
        angle_checks[k] = {"initial_deg": round(init_angle[k], 3),
                           "final_deg": round(final_angle[k], 3),
                           "delta_deg": round(got, 3),
                           "expected_delta_deg": round(exp[k], 3),
                           "diff_deg": round(diff, 3)}
        if abs(diff) > 1.5:
            raise RuntimeError("%s 角度错误: got %.2f exp %.2f" % (k, got, exp[k]))
    wrist_final = [v * 1000.0 for v in B2.transform_point(
        final_x["WristCameraHead"], [B2.WX / 1000.0, B2.WY / 1000.0, 0.0])]
    wrist_err = math.sqrt(sum((wrist_final[i] - [305.0, 2250.0, 0.0][i]) ** 2 for i in range(3)))
    print("wrist_final", wrist_final, "err", wrist_err, flush=True)
    if wrist_err > 2.0:
        raise RuntimeError("腕轴终点不对: %s" % wrist_final)

    study.SetTime(0.0)
    stow_all = M.assembly_box(comps)
    stow_robot = M.assembly_box(comps, exclude=("BigParcel",))
    study.SetTime(DURATION)
    deploy_all = M.assembly_box(comps)
    deploy_robot = M.assembly_box(comps, exclude=("BigParcel",))
    print("stow box", stow_all, "deploy box", deploy_all, flush=True)

    # 预览与帧
    for t, name in ((0.0, "r2_motion_stow"), (1.8, "r2_motion_mid"), (DURATION, "r2_motion_deploy")):
        study.SetTime(float(t))
        asm.ShowNamedView2("*Isometric", 7)
        asm.ViewZoomtofit2()
        time.sleep(0.35)
        asm.SaveBMP(str(tmp_bmp), 1400, 1100)
        if tmp_bmp.exists():
            Image.open(tmp_bmp).convert("RGB").save(PREVIEWS / (name + ".png"))
            print("saved", name, flush=True)

    samples = []
    n = int(round(DURATION * FPS)) + 1
    for i in range(n):
        t = min(DURATION, i / FPS)
        study.SetTime(t)
        asm.ShowNamedView2("*Isometric", 7)
        asm.ViewZoomtofit2()
        time.sleep(0.10)
        asm.SaveBMP(str(tmp_bmp), 1400, 1100)
        if not tmp_bmp.exists():
            raise RuntimeError("SaveBMP失败 %d" % i)
        png = FRAMES / ("frame_%03d.png" % i)
        Image.open(tmp_bmp).convert("RGB").save(png)
        if i in (0, 10, 20, 30, 40):
            samples.append({
                "t_s": round(t, 2),
                "wrist_axis_mm": [round(v * 1000, 2) for v in B2.transform_point(
                    M.xform(comps["WristCameraHead-1"]), [B2.WX / 1000.0, B2.WY / 1000.0, 0.0])],
                "cargo_box_mm": M.box(comps["BigParcel-1"]),
                "arm_z_deg": {k: round(M.wrap(M.rot_z(M.xform(comps[k + "-1"]))), 2)
                              for k in ("UpperArm", "Forearm", "WristCameraHead")},
            })
    paths = sorted(FRAMES.glob("frame_*.png"))
    gif = OUT / "AGV_A03R2_Motion_Demo.gif"
    M.make_gif(paths, gif)
    print("GIF", gif.stat().st_size, len(paths), flush=True)

    # 保存回 STOW 并重开核验
    study.SetTime(0.0)
    asm.ShowNamedView2("*Isometric", 7)
    asm.ViewZoomtofit2()
    time.sleep(0.3)
    asm.ClearSelection2(True)
    save_rc = asm.SaveAs3(str(MOTION_ASM), 0, 1)
    sw.CloseAllDocuments(True)
    time.sleep(0.5)
    errs = VARIANT(pythoncom.VT_BYREF | pythoncom.VT_I4, 0)
    warns = VARIANT(pythoncom.VT_BYREF | pythoncom.VT_I4, 0)
    asm2 = a.call(sw, "OpenDoc6", str(MOTION_ASM), 2, 0, "", errs, warns)
    mgr2 = asm2.Extension.GetMotionStudyManager
    sn = list(mgr2.GetMotionStudyNames)
    mgr2.ActivateMotionStudy(sn[0])
    time.sleep(0.9)
    st2 = mgr2.GetMotionStudy(sn[0])
    feats = list(st2.GetMotionFeatures or [])
    reopen = {"reopened": asm2 is not None, "study_names": sn,
              "feature_names": [f.Name for f in feats],
              "feature_types": [f.GetTypeName2 for f in feats],
              "motor_count": len(feats), "duration_s": float(st2.GetDuration),
              "stow_boxes_mm": {k: M.box(M.get_comps(asm2)[k + "-1"]) for k in TRACKED}}
    print("reopen", reopen["feature_names"], reopen["feature_types"], reopen["duration_s"], flush=True)

    layer_table = build_layer_table()
    LAYERS.write_text(json.dumps(layer_table, ensure_ascii=False, indent=2), encoding="utf-8")

    report = {
        "solidworks_revision": str(a.call(sw, "RevisionNumber")),
        "robot": "AGV-A03-R2",
        "motion_assembly": MOTION_ASM.name,
        "motion_study": "01_R2_STOW至展开动作链",
        "study_type": "3个AEMRotationalMotor（J2肩/J3肘/J4腕）；底盘/货台/货箱/下视相机固定，两指保持开启",
        "duration_s": DURATION, "fps": FPS, "frame_count": len(paths),
        "solve_count": 1, "solve_wall_time_s": round(time.time() - t0, 2),
        "calculate_return": str(calc), "asserts_passed": True, "saved_rc": save_rc,
        "arm": {
            "shoulder_world_xy_mm": [B2.S[0] + B2.ARM_SHIFT_X, B2.S[1]],
            "upper_arm_mm": B2.L1, "forearm_mm": B2.L2,
            "stow_absolute_angles_deg": list(R.STOW),
            "deploy_absolute_angles_deg": [round(v, 6) for v in deploy_abs],
            "wrist_axis_stow_mm": [round(v * 1000, 2) for v in B2.transform_point(
                init_x["WristCameraHead"], [B2.WX / 1000.0, B2.WY / 1000.0, 0.0])],
            "wrist_axis_deploy_measured_mm": [round(v, 2) for v in wrist_final],
            "wrist_error_mm": round(wrist_err, 3),
        },
        "timeline": [
            {"phase": "STOW运输态", "start_s": 0.0, "end_s": ARM_START,
             "motion": "臂收拢至140°/45°/−90°，货箱Lock在货台上，两指保持开启380 mm"},
            {"phase": "STOW→展开", "start_s": ARM_START, "end_s": ARM_START + ARM_DURATION,
             "motion": "J2/J3/J4旋转到(103.415°/52.674°/−90°)，腕轴到(305,2250) mm，工具保持朝下"},
            {"phase": "展开保持", "start_s": ARM_START + ARM_DURATION, "end_s": DURATION,
             "motion": "高位保持；反向STOW按同一组马达反向播放即可"},
        ],
        "motors": motors, "angle_checks": angle_checks,
        "envelope": {
            "stow_all_box_mm": M.box_dict(stow_all), "stow_robot_box_mm": M.box_dict(stow_robot),
            "deploy_all_box_mm": M.box_dict(deploy_all), "deploy_robot_box_mm": M.box_dict(deploy_robot),
            "stow_max_xy_radius_mm": round(0.5 * math.hypot(stow_all[3] - stow_all[0], stow_all[5] - stow_all[2]), 2),
            "deploy_max_xy_radius_mm": round(0.5 * math.hypot(deploy_all[3] - deploy_all[0], deploy_all[5] - deploy_all[2]), 2),
        },
        "cargo_state": {
            "on_deck": True,
            "stow_box_mm": initial["BigParcel"], "deploy_box_mm": final["BigParcel"],
            "note": "货箱在整段Motion中Lock在货台上，未模拟从货台抓取/放箱/取货闭环",
        },
        "layer_angle_table": LAYERS.name,
        "samples": samples, "reopen_check": reopen,
        "reopen_readback_note": "重开后可读到算例名与4.0 s时长；本环境GetMotionFeatures在重开后返回空列表（A03-R原装配复查同样如此），"
                                "3个马达的创建/命名/求解/角度验收以本次求解日志与angle_checks为准。",
        "note": ("R2动作链：STOW(140°/45°/−90°)经3个真实旋转马达到概念展开位(103.415°/52.674°/−90°)，"
                 "腕轴(305,2250) mm。反向播放即STOW回收。L1–L6层位关节角表见r2_layer_angles.json，"
                 "供C按层号调用；均为运动学目标角，不含碰撞/动力学/力控与视觉对准闭环。"),
    }
    REPORT.write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
    print(json.dumps({k: report[k] for k in ("arm", "angle_checks", "envelope", "reopen_check")},
                     ensure_ascii=False, indent=2)[:6000], flush=True)


if __name__ == "__main__":
    main()
