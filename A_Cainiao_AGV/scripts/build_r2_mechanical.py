# -*- coding: utf-8 -*-
"""成员A｜AGV-A03-R2 力学与包络校核（质量/质心、四轮倾覆、关节静矩、掌座与长指强度、STOW 包络）。

质量来自 SolidWorks 实际零件体积 × 分部件材料密度假设（不是称重，也不是 SolidWorks 材料库积分）；
质心由零件质心经装配 Transform2 变换到车体坐标；倾覆/强度为静载手算，不是 FEA 或动力学仿真。
输出：outputs/solidworks_r2/mechanical_check.json
"""
from __future__ import annotations
import json
import math
import sys
from pathlib import Path

import pythoncom
from win32com.client import VARIANT

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))
import build_solidworks_model as a
import build_ref_agv as R
import build_r2_agv as B2

OUT = B2.OUT
ASM_FILE = B2.ASM_FILE
MOTION_ASM = OUT / "AGV_Cainiao_A03R2_ActionChain.SLDASM"
PARTS = B2.PARTS
REPORT = OUT / "mechanical_check.json"
MOTION_REPORT = OUT / "motion_report.json"

G = 9.81
# 材料密度假设（kg/m^3）：铝6061-T6 2700、橡胶 1150、电子组件等效 1200、相机外壳 1500、纸箱 150
DENSITY = {
    "HeavyChassis": 2700.0, "CargoPlatform": 2700.0, "RuggedWheel": 1150.0,
    "SensorPack": 1200.0, "TurretBase": 2700.0, "UpperArm": 2700.0,
    "Forearm": 2700.0, "WristCameraHead": 1800.0, "CleanFinger_R": 2700.0,
    "CleanFinger_L": 2700.0, "DownCamera": 1500.0, "BigParcel": 150.0,
}
# 概念CAD为实心体，按薄壁/空心制造折算有效填充系数；未挖空实心体积另给质量上界
FILL_FACTOR = {
    "HeavyChassis": 0.15, "CargoPlatform": 1.0, "RuggedWheel": 0.30,
    "SensorPack": 1.0, "TurretBase": 0.35, "UpperArm": 0.35,
    "Forearm": 0.35, "WristCameraHead": 0.45, "CleanFinger_R": 1.0,
    "CleanFinger_L": 1.0, "DownCamera": 1.0, "BigParcel": 1.0,
}
YIELD_AL_6061_T6_MPA = 240.0  # 掌座/长指/导轨按6061-T6假设
PAYLOAD_KG = 3.0              # 保守抓取载荷假设（与A03历史额定载荷一致；非实测）
WHEEL_X_MM = 350.0            # 四轮接地点 x=±350 mm
WHEEL_Z_MM = 405.0            # 四轮接地点 z=±405 mm


def transform_point(arr, p):
    """把零件局部点(m)变换到装配坐标(m)。"""
    r, t = arr[:9], arr[9:12]
    return [p[0] * r[0] + p[1] * r[3] + p[2] * r[6] + t[0],
            p[0] * r[1] + p[1] * r[4] + p[2] * r[7] + t[1],
            p[0] * r[2] + p[1] * r[5] + p[2] * r[8] + t[2]]


def doc_title(doc):
    t = doc.GetTitle
    return t if isinstance(t, str) else t()


def part_mass_props(sw, name):
    """读 SolidWorks 零件实际体积与质心（m^3, m），不依赖材料库密度。"""
    p = PARTS / (name + ".SLDPRT")
    errs = VARIANT(pythoncom.VT_BYREF | pythoncom.VT_I4, 0)
    warns = VARIANT(pythoncom.VT_BYREF | pythoncom.VT_I4, 0)
    doc = a.call(sw, "OpenDoc6", str(p), 1, 1, "", errs, warns)
    if doc is None:
        raise RuntimeError("打开零件失败 %s %s/%s" % (name, errs.value, warns.value))
    mo = B2._comgen_module()
    ext = mo.IModelDocExtension(doc.Extension._oleobj_)
    mp = ext.CreateMassProperty()
    mp.UseSystemUnits = True
    vol = float(mp.Volume)
    cog = [float(v) for v in mp.CenterOfMass]
    mass_sw = float(mp.Mass)
    sw.CloseDoc(doc_title(doc))
    return {"volume_m3": vol, "cog_local_m": cog, "sw_default_mass_kg": mass_sw}


def comp_masses(sw, asm):
    """装配中每个组件按体积×密度假设得质量，并用Transform2把质心变到装配坐标。"""
    comps = list(asm.GetComponents(False))
    items = {}
    for c in comps:
        name = c.Name2.split("-")[0]
        if name not in DENSITY:
            continue
        props = part_mass_props(sw, name)
        mass = props["volume_m3"] * DENSITY[name]
        mass_eff = mass * FILL_FACTOR[name]
        cog = transform_point(list(c.Transform2.ArrayData), props["cog_local_m"])
        box = a.read_comp_box(c)
        items[c.Name2] = {
            "part": name, "density_kg_m3": DENSITY[name], "fill_factor": FILL_FACTOR[name],
            "volume_m3": round(props["volume_m3"], 8),
            "solid_mass_upper_kg": round(mass, 4),
            "mass_kg": round(mass_eff, 4),
            "cog_world_mm": [round(v * 1000.0, 2) for v in cog],
            "box_mm": box,
        }
    return items


def aggregate(items):
    tot = sum(v["mass_kg"] for v in items.values())
    cog = [sum(v["mass_kg"] * v["cog_world_mm"][i] for v in items.values()) / tot for i in range(3)]
    return {"mass_kg": round(tot, 3), "cog_world_mm": [round(v, 2) for v in cog]}


def tipping(agg, extra_payload_kg=0.0, extra_payload_xy_mm=None):
    """四轮支撑多边形倾覆校核（接地点 x=±350, z=±405 mm）。"""
    m, c = agg["mass_kg"], agg["cog_world_mm"]
    if extra_payload_kg and extra_payload_xy_mm:
        m2 = m + extra_payload_kg
        c = [(m * c[i] + extra_payload_kg * extra_payload_xy_mm[i]) / m2 for i in range(3)]
        m = m2
    x, y, z = c[0] / 1000.0, c[1] / 1000.0, c[2] / 1000.0
    front_margin = (WHEEL_X_MM - c[0]) / 1000.0
    rear_margin = (WHEEL_X_MM + c[0]) / 1000.0
    lateral_margin = (WHEEL_Z_MM - abs(c[2])) / 1000.0
    N = m * G
    return {
        "total_mass_kg": round(m, 3),
        "cog_world_mm": [round(v, 2) for v in c],
        "support_polygon_mm": {"x": [-WHEEL_X_MM, WHEEL_X_MM], "z": [-WHEEL_Z_MM, WHEEL_Z_MM]},
        "front_margin_m": round(front_margin, 4),
        "rear_margin_m": round(rear_margin, 4),
        "lateral_margin_m": round(lateral_margin, 4),
        "front_axle_normal_N": round(N * (WHEEL_X_MM / 1000.0 + x) / (2 * WHEEL_X_MM / 1000.0), 2),
        "rear_axle_normal_N": round(N * (WHEEL_X_MM / 1000.0 - x) / (2 * WHEEL_X_MM / 1000.0), 2),
        "lateral_tip_accel_m_s2": round(G * lateral_margin / max(y, 1e-6), 3),
        "longitudinal_tip_accel_m_s2": round(G * min(front_margin, rear_margin) / max(y, 1e-6), 3),
        "inside_support_polygon": front_margin > 0 and rear_margin > 0 and lateral_margin > 0,
    }


def joint_torques(items, payload_kg=PAYLOAD_KG):
    """展开位静载关节矩（绕Z，取X-Y平面重力矩）；假想3kg货物挂在指尖作为保守工况。"""
    S = (B2.S[0] + B2.ARM_SHIFT_X, B2.S[1])
    W = (B2.TARGET_WRIST[0] + B2.ARM_SHIFT_X, B2.TARGET_WRIST[1])
    E = (B2.arm_pose_transforms()["elbow_xy_mm"][0], B2.arm_pose_transforms()["elbow_xy_mm"][1])
    arm_points = {
        "UpperArm": S, "Forearm": E, "WristCameraHead": W,
        "CleanFinger_R": W, "CleanFinger_L": W,
    }
    # 各臂段重力（N）对肩/肘/腕的力臂
    seg = {}
    for name in ("UpperArm", "Forearm", "WristCameraHead", "CleanFinger_R", "CleanFinger_L"):
        k = name + "-1"
        if k in items:
            seg[k] = (items[k]["mass_kg"] * G, items[k]["cog_world_mm"][0], items[k]["cog_world_mm"][1])
    T = (W[0], W[1] - 497.0)
    Fp = payload_kg * G
    def moment(pivot, force, x, y):
        return abs(force * (x - pivot[0])) / 1000.0  # N·m，重力沿-y
    wrist_seg = [(f, x, y) for k, (f, x, y) in seg.items()
                 if k.startswith(("WristCameraHead", "CleanFinger"))]
    M_wrist = sum(moment(W, f, x, y) for f, x, y in wrist_seg) + moment(W, Fp, T[0], T[1])
    # 肘关节只承担前臂及腕/指/载荷，上臂自重由肩关节承担
    elbow_seg = [(f, x, y) for k, (f, x, y) in seg.items() if not k.startswith("UpperArm")]
    M_elbow = sum(moment(E, f, x, y) for f, x, y in elbow_seg) + moment(E, Fp, T[0], T[1])
    M_shoulder = sum(moment(S, f, x, y) for f, x, y in seg.values()) + moment(S, Fp, T[0], T[1])
    return {
        "payload_assumption_kg": payload_kg,
        "tool_tip_xy_mm": [round(T[0], 2), round(T[1], 2)],
        "wrist_static_Nm": round(M_wrist, 2),
        "elbow_static_Nm": round(M_elbow, 2),
        "shoulder_static_Nm": round(M_shoulder, 2),
        "with_1p5_safety_factor_Nm": {
            "wrist": round(M_wrist * 1.5, 2),
            "elbow": round(M_elbow * 1.5, 2),
            "shoulder": round(M_shoulder * 1.5, 2),
        },
        "boundary": "仅静载重力矩，未含加减速惯性、偏载、冲击与关节模组选型",
    }


def hand_strength(payload_kg=PAYLOAD_KG):
    """掌座导轨与长指静弯曲手算（矩形/圆截面，6061-T6 σ_y=240 MPa）。"""
    F = payload_kg * G
    F_finger = F / 2.0
    # 长指根部截面：X向宽52 mm × Z向厚24 mm，悬臂长255 mm，夹持力沿Z
    W_finger = 52.0 * 24.0 ** 2 / 6.0  # mm^3
    M_finger = F_finger * 255.0 / 1000.0  # N·m
    sigma_finger = (M_finger * 1000.0) / W_finger  # N/mm^2 = MPa
    # 掌座 Z 向导轨：r6 mm 圆杆，单侧悬臂从吊座边缘 z=45 到受力 z=220，长175 mm
    W_rail = math.pi * 12.0 ** 3 / 32.0  # mm^3
    M_rail = F_finger * 175.0 / 1000.0
    sigma_rail = (M_rail * 1000.0) / W_rail
    return {
        "payload_assumption_kg": payload_kg,
        "material_assumption": "6061-T6 铝合金 σ_y=240 MPa（不是FEA，也不是实测）",
        "finger": {"cross_section_mm": [52.0, 24.0], "cantilever_mm": 255.0,
                   "section_modulus_mm3": round(W_finger, 1), "moment_Nm": round(M_finger, 3),
                   "sigma_MPa": round(sigma_finger, 3),
                   "safety_factor": round(YIELD_AL_6061_T6_MPA / sigma_finger, 1)},
        "palm_guide_rail": {"diameter_mm": 12.0, "cantilever_per_side_mm": 175.0,
                            "section_modulus_mm3": round(W_rail, 2), "moment_Nm": round(M_rail, 3),
                            "sigma_MPa": round(sigma_rail, 3),
                            "safety_factor": round(YIELD_AL_6061_T6_MPA / sigma_rail, 2)},
        "note": "导轨是承载薄弱件；3 kg 下安全系数约15，20 kg 时约2.3。根部圆角、连接焊缝/螺钉、动态冲击与疲劳未校核。",
    }


def main():
    sw = a.connect(True)
    # 1) 展开态主总装质量/质心
    errs = VARIANT(pythoncom.VT_BYREF | pythoncom.VT_I4, 0)
    warns = VARIANT(pythoncom.VT_BYREF | pythoncom.VT_I4, 0)
    asm = a.call(sw, "OpenDoc6", str(ASM_FILE), 2, 1, "", errs, warns)
    if asm is None:
        raise RuntimeError("打开R2主总装失败")
    deploy_items = comp_masses(sw, asm)
    deploy_agg = aggregate(deploy_items)
    sw.CloseDoc(doc_title(asm))

    # 2) STOW 态动作链装配质量/质心（同一批零件，姿态不同）
    asm2 = a.call(sw, "OpenDoc6", str(MOTION_ASM), 2, 1, "", errs, warns)
    if asm2 is None:
        raise RuntimeError("打开R2动作链装配失败")
    stow_items = comp_masses(sw, asm2)
    stow_agg = aggregate(stow_items)
    sw.CloseDoc(doc_title(asm2))

    motion = json.loads(MOTION_REPORT.read_text(encoding="utf-8"))
    stow_box = motion["envelope"]["stow_all_box_mm"]
    stow_r = motion["envelope"]["stow_max_xy_radius_mm"]
    deploy_r = motion["envelope"]["deploy_max_xy_radius_mm"]
    grid_m = 0.20
    r_cells = math.ceil(stow_r / (grid_m * 1000.0))

    out = {
        "robot": "AGV-A03-R2",
        "mass_basis": "SolidWorks 零件真实体积 × 分部件密度假设 × 薄壁/空心折算系数（非称重、非材料库积分、非FEA）；"
                      "概念CAD为实心体，另给未挖空质量上界",
        "density_assumptions_kg_m3": DENSITY,
        "fill_factor_assumptions": FILL_FACTOR,
        "solid_upper_bound_mass_kg": round(sum(v["solid_mass_upper_kg"] for v in deploy_items.values()), 3),
        "deploy_mass_cog": deploy_agg,
        "stow_mass_cog": stow_agg,
        "components": deploy_items,
        "tipping_deploy": tipping(deploy_agg),
        "tipping_stow": tipping(stow_agg),
        "tipping_deploy_with_3kg_at_tool": tipping(deploy_agg, PAYLOAD_KG,
                                                  [B2.TARGET_WRIST[0] + B2.ARM_SHIFT_X,
                                                   B2.TARGET_WRIST[1] - 497.0, 0.0]),
        "joint_static_torques": joint_torques(deploy_items),
        "palm_finger_strength": hand_strength(),
        "envelope_vs_inflation": {
            "stow_box_mm": stow_box,
            "stow_max_xy_radius_mm": stow_r,
            "deploy_max_xy_radius_mm": deploy_r,
            "old_a03_design_radius_mm": 388.3,
            "old_a03_inflation_R_cells_at_0p20m": 2,
            "old_a03_inflation_radius_mm": 400.0,
            "r2_required_R_cells_at_0p20m": r_cells,
            "r2_required_radius_mm_at_0p20m": r_cells * 200.0,
            "r2_required_R_cells_at_0p10m": math.ceil(stow_r / 100.0),
            "conservative_R_0p40m_for_R2": False,
            "conclusion": "R=0.40 m(R=2格@0.20m)仅对旧A03 640×440底盘成立；R2 STOW半对角线894.78 mm，"
                          "需R=5格(1.00m@0.20m)或R=9格(0.90m@0.10m)，或缩短STOW后伸后再复核。",
        },
        "boundary": [
            "本表为静载手算+几何质量估算，不是SolidWorks Simulation FEA，也未做样机称重。",
            "未校核关节模组/减速器/制动器、轴承寿命、焊缝与紧固件、动态冲击与倾覆动力学。",
            "展开姿关节静矩按3kg货物挂在指尖的保守工况估算；R2主模型中货箱实际在货台上（运输态）。",
        ],
    }
    REPORT.write_text(json.dumps(out, ensure_ascii=False, indent=2), encoding="utf-8")
    print(json.dumps({k: out[k] for k in ("deploy_mass_cog", "stow_mass_cog", "tipping_deploy",
                                          "joint_static_torques", "palm_finger_strength",
                                          "envelope_vs_inflation")}, ensure_ascii=False, indent=2), flush=True)


if __name__ == "__main__":
    main()
