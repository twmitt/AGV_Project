# -*- coding: utf-8 -*-
"""成员A｜AGV-A03 伸缩夹爪抓取式移动操作机器人：质量/质心、全向驱动、关节/升降/夹持初算。

质量、质心和摩擦/附着系数为方案阶段假设，不是 SolidWorks 材料密度积分或样机称重。
输出：outputs/mechanical_design.json，outputs/mechanical_design.txt
"""
from __future__ import annotations

import json
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "outputs"
p = json.loads((ROOT / "parameters.json").read_text(encoding="utf-8"))
r = p["robot"]
mb = r["mass_budget_kg"]
arm = r["arm"]
lift = r["lift"]
g = 9.81

# ---- 臂的正运动学与质量预算 ----
P2 = tuple(arm["shoulder_pivot_xy_m"])
L2 = arm["link_lengths_m"]["shoulder_to_elbow"]
L3 = arm["link_lengths_m"]["elbow_to_wrist"]
L4 = arm["link_lengths_m"]["wrist_to_grasp_center_retracted"]
L4_EXT = arm["link_lengths_m"]["wrist_to_grasp_center_extended"]


def fk(angles_deg, shoulder_y):
    """肩轴高度随三级升降改变；角度仍为臂自身相对世界的绝对角。"""
    S = (P2[0], shoulder_y)
    th2, th3, th4 = [math.radians(a) for a in angles_deg]
    E = (S[0] + L2 * math.cos(th2), S[1] + L2 * math.sin(th2))
    W = (E[0] + L3 * math.cos(th3), E[1] + L3 * math.sin(th3))
    T = (W[0] + L4 * math.cos(th4), W[1] + L4 * math.sin(th4))
    return {"shoulder": S, "elbow": E, "wrist": W, "tool": T, "angles_deg": list(angles_deg)}


def arm_points(angles_deg, with_payload, lift_m):
    f = fk(angles_deg, P2[1] + lift_m)
    th4 = math.radians(angles_deg[2])
    items = [
        ("arm_turret", mb["arm_turret"], 0.035, f["shoulder"][1] - 0.024),
        ("upper_arm", mb["upper_arm"], (f["shoulder"][0] + f["elbow"][0]) / 2.0, (f["shoulder"][1] + f["elbow"][1]) / 2.0),
        ("forearm", mb["forearm"], (f["elbow"][0] + f["wrist"][0]) / 2.0, (f["elbow"][1] + f["wrist"][1]) / 2.0),
        # 腕部现在包含根座、两节伸缩与夹爪；质心沿工具方向取0.12 m的预算估计（不是称重）。
        ("wrist_gripper", mb["wrist_gripper"], f["wrist"][0] + 0.12 * math.cos(th4), f["wrist"][1] + 0.12 * math.sin(th4)),
    ]
    if with_payload:
        items.append(("payload", mb["payload"], f["tool"][0], f["tool"][1]))
    return f, items


def state(angles_deg, with_payload, lift_m=0.0):
    f, arm_items = arm_points(angles_deg, with_payload, lift_m)
    items = [
        ("mobility_frame_and_wheels", mb["mobility_frame_and_wheels"], -0.020, 0.170),
        ("power_pack", mb["power_pack"], 0.000, 0.164),
        ("compute_lidar", mb["compute_lidar"], -0.168, 0.280),
        ("vision_camera", mb["vision_camera"], 0.300, 0.337),
        # 升降总成质心位置为方案假设：收拢约0.30 m、全伸约0.75 m（含固定外筒与运动柱）。
        ("lift_system", mb["lift_system"], 0.035, 0.300 + 0.500 * lift_m / lift["total_stroke_m"]),
    ] + arm_items
    mass = sum(m for _, m, _, _ in items)
    x = sum(m * x for _, m, x, _ in items) / mass
    h = sum(m * h for _, m, _, h in items) / mass
    x_rear, x_front, half_track = -0.190, 0.180, r["drive_track_m"] / 2.0
    N = mass * g
    spacing = x_front - x_rear
    rear_total = N * (x_front - x) / spacing
    front_total = N - rear_total
    out = {
        "mass_kg": round(mass, 3), "x_com_m": round(x, 4), "h_com_m": round(h, 4),
        "rear_axle_normal_N": round(rear_total, 2), "front_axle_normal_N": round(front_total, 2),
        "normal_each_rear_wheel_N": round(rear_total / 2.0, 2), "normal_each_front_wheel_N": round(front_total / 2.0, 2),
        "front_margin_m": round(x_front - x, 4), "rear_margin_m": round(x - x_rear, 4),
        "lateral_margin_m": round(half_track, 4),
        "lateral_tip_accel_m_s2": round(g * half_track / h, 3),
        "support_polygon_m": {"x_rear": x_rear, "x_front": x_front, "z_half_track": round(half_track, 4)},
        "payload_kg": mb["payload"] if with_payload else 0.0,
    }
    for k in ("front_margin_m", "rear_margin_m"):
        if out[k] <= 0:
            raise RuntimeError("质心越出四轮支撑多边形: " + k)
    return out, f, items


states = {}
f_stow, items_stow = None, None
f_deploy, items_deploy = None, None
for name, angles, payload, lift_m in (
        ("curb_stowed", arm["stow_angles_deg"], False, 0.0),
        ("gross_stowed", arm["stow_angles_deg"], True, 0.0),
        ("gross_deployed", arm["deployed_arm_angles_deg"], True, lift["total_stroke_m"])):
    s, f, items = state(angles, payload, lift_m)
    states[name] = s
    if name == "curb_stowed":
        f_stow, items_stow = f, items
    if name == "gross_stowed":
        f_stow, items_stow = f, items
    if name == "gross_deployed":
        f_deploy, items_deploy = f, items

# ---- 四轮全向底盘行驶初算 ----
gross = r["gross_mass_kg"]
mu_roll, accel, grade = 0.015, 0.30, 0.05
theta = math.atan(grade)
F_roll = mu_roll * gross * g
F_acc = gross * accel
F_grade = gross * g * math.sin(theta)
F_flat = F_roll + F_acc
F_slope = F_flat + F_grade
rw = r["wheel_radius_m"]
eta_drive = 0.75  # 含麦轮滚子/减速传动损失的概念假设
v_rated = r["mechanical_max_speed_m_s"]
mu_tract = 0.40  # 麦轮滚子有效附着系数假设，低于普通胶轮
N_slope = gross * g * math.cos(theta)
available_traction = mu_tract * N_slope
drive = {
    "drive_type": r["drive_type"], "gross_mass_kg": gross, "wheel_count": r["wheel_count"],
    "F_roll_N": round(F_roll, 3), "F_accel_N": round(F_acc, 3), "F_grade_N": round(F_grade, 3),
    "F_flat_accel_N": round(F_flat, 3), "F_slope_accel_N": round(F_slope, 3),
    "wheel_radius_m": rw, "drive_efficiency_assumed": eta_drive, "rolling_coefficient_assumed": mu_roll,
    "design_accel_m_s2": accel, "design_grade_ratio": grade, "design_grade_deg": round(math.degrees(theta), 2),
    "motor_torque_each_flat_Nm": round(F_flat * rw / (r["wheel_count"] * eta_drive), 3),
    "motor_torque_each_slope_Nm": round(F_slope * rw / (r["wheel_count"] * eta_drive), 3),
    "wheel_rpm_at_rated": round(v_rated / (2 * math.pi * rw) * 60, 1),
    "total_traction_power_slope_W": round(F_slope * v_rated / eta_drive, 2),
    "selected_drive": "概念初选4×24V 50W轮毂电机（每台额定转矩≥0.8N·m），四轮独立驱动；尚未做电机/驱动选型与温升验证",
    "traction_coefficient_assumed": mu_tract, "available_traction_slope_N": round(available_traction, 2),
    "traction_margin_slope": round(available_traction / F_slope, 2),
    "service_speed_m_s": r["service_speed_m_s"],
    "service_power_flat_W": round(F_flat * r["service_speed_m_s"], 2),
    "note": "麦轮四轮全向运动学、滚子滑移、横移/原地转向和地面适应性未建模；附着估算只作量级检查。",
}

# ---- 关节扭矩最不利静载包络（臂完全水平前伸，腕部伸缩全伸0.324 m） ----
forces = {
    "shoulder_static_full_horizontal_Nm": round((mb["upper_arm"] * L2 / 2 + mb["forearm"] * (L2 + L3 / 2) + mb["wrist_gripper"] * (L2 + L3 + 0.12) + mb["payload"] * (L2 + L3 + L4_EXT)) * g, 3),
    "elbow_static_full_horizontal_Nm": round((mb["forearm"] * L3 / 2 + mb["wrist_gripper"] * (L3 + 0.12) + mb["payload"] * (L3 + L4_EXT)) * g, 3),
    "wrist_static_full_horizontal_Nm": round((mb["wrist_gripper"] * 0.12 + mb["payload"] * L4_EXT) * g, 3),
}
sf_joint = 1.5
armcalc = {
    "arm_total_mass_kg": round(sum(mb[k] for k in ("arm_turret", "upper_arm", "forearm", "wrist_gripper")), 3),
    "payload_kg": mb["payload"], "link_lengths_m": [L2, L3, L4], "grasp_center_retracted_radius_m": round(L2 + L3 + L4, 3),
    "grasp_center_extended_radius_m": round(L2 + L3 + L4_EXT, 3),
    "wrist_to_grasp_center_retracted_m": L4, "wrist_to_grasp_center_extended_m": L4_EXT,
    "worst_case_assumption": "肩、肘、腕三段水平、腕部伸缩全伸(0.324 m)；只算重力静载与1.5倍系数，不含加速度、冲击、摩擦、线束和偏载；wrist_gripper质心取腕前0.12 m的预算",
    "joints": forces,
    "design_static_torque_1p5_Nm": {k.replace("_static", "_design_1p5"): round(v * sf_joint, 2) for k, v in forces.items()},
    "gripper": {"opening_m": arm["gripper_opening_m"], "open_span_m": arm["gripper_open_span_m"],
                "closed_span_m": arm["gripper_closed_span_m"], "jaw_stroke_m": arm["jaw_stroke_m"],
                "assumed_friction": 0.5, "holding_sf": 1.5,
                "required_normal_each_jaw_N": round(mb["payload"] * g * 1.5 / (2 * 0.5), 2)},
    "note": "3kg载荷在腕部伸缩全伸时等效半径0.894 m，肩静载约%.1f N·m、1.5倍约%.1f N·m；腕部夹持力和伸缩机构载荷未验证。常见20 kg·cm舵机不能照搬来承载3 kg，关节/夹爪/伸缩驱动器与保持制动尚未选型/校核。" % (
        forces["shoulder_static_full_horizontal_Nm"], forces["shoulder_static_full_horizontal_Nm"] * sf_joint),
}

# ---- 一体式三级升降：行程/速度/轴向载荷量级预算 ----
lift_moving_mass = armcalc["arm_total_mass_kg"] + mb["payload"] + 0.5 * mb["lift_system"]
lift_F = lift_moving_mass * g
lift_speed = lift["stroke_per_stage_m"] / lift["motion_duration_s"]
eta_lift = 0.55
liftcalc = {
    "stage_count": lift["stage_count"],
    "stroke_per_stage_m": lift["stroke_per_stage_m"],
    "total_stroke_m": lift["total_stroke_m"],
    "motion_duration_s": lift["motion_duration_s"],
    "speed_per_stage_m_s": round(lift_speed, 4),
    "absolute_stage_lifts_m": lift["absolute_stage_lifts_m"],
    "equiv_moving_mass_kg": round(lift_moving_mass, 2),
    "equiv_axial_static_load_N": round(lift_F, 2),
    "ideal_mechanical_power_W": round(lift_F * lift_speed, 2),
    "drive_input_power_assumed_W": round(lift_F * lift_speed / eta_lift, 2),
    "assumed_lift_transmission_efficiency": eta_lift,
    "top_shelf_tool_target_xy_m": r["top_shelf_tool_target_xy_m"],
    "top_shelf_layer_m": r["top_shelf_layer_m"],
    "parcel_half_height_assumption_m": r["parcel_half_height_assumption_m"],
    "note": "等效质量按臂+载荷+半套升降总成估计；Stage1实际承载下游更多，3台马达同时动作。功率只作量级预算；直线副传动形式（如电动推杆/丝杠）、保持制动、背隙、冲击、电机温升均未选型验证，不能据此宣称可实机承载。",
}
reach = {
    "shoulder_stowed_xy_m": [P2[0], P2[1]],
    "shoulder_full_lift_xy_m": [P2[0], P2[1] + lift["total_stroke_m"]],
    "tool_stowed_xy_m": [round(f_stow["tool"][0], 4), round(f_stow["tool"][1], 4)],
    "tool_gross_deployed_xy_m": [round(f_deploy["tool"][0], 4), round(f_deploy["tool"][1], 4)],
    "max_tool_tip_radius_m": round(L2 + L3 + L4_EXT, 3),
    "grasp_radius_retracted_m": round(L2 + L3 + L4, 3),
    "grasp_radius_extended_m": round(L2 + L3 + L4_EXT, 3),
    "grasp_center_extended_xy_m": [round(f_deploy["wrist"][0] + L4_EXT * math.cos(math.radians(arm["deployed_arm_angles_deg"][2])), 4),
                                   round(f_deploy["wrist"][1] + L4_EXT * math.sin(math.radians(arm["deployed_arm_angles_deg"][2])), 4)],
    "top_shelf_target_xy_m": r["top_shelf_tool_target_xy_m"],
    "top_shelf_target_reached_in_fk": all(abs(f_deploy["tool"][i] - r["top_shelf_tool_target_xy_m"][i]) < 0.001 for i in (0, 1)),
}

# ---- 能耗/续航粗算 ----
route_m = 10.4
E_travel_mech = F_roll * route_m + 0.5 * gross * r["service_speed_m_s"] ** 2
E_travel_elec = E_travel_mech / eta_drive
# 折叠→展开位姿的臂/负载重力势能变化
hmap_stow = {name: h for name, _, _, h in items_stow}
hmap_deploy = {name: h for name, _, _, h in items_deploy}
E_arm = 0.0
for name, m in ((k, mb[k]) for k in ("arm_turret", "upper_arm", "forearm", "wrist_gripper", "payload", "lift_system")):
    E_arm += m * g * (hmap_deploy.get(name, hmap_stow[name]) - hmap_stow[name])
E_arm = max(E_arm, 0.0)
E_arm_elec = E_arm / eta_drive
energy = {
    "battery": "24V 20Ah LiFePO4（480Wh标称，假设）", "pack_Wh": 24.0 * 20.0,
    "route_one_way_m": route_m, "service_speed_m_s": r["service_speed_m_s"],
    "travel_mechanical_J": round(E_travel_mech, 2), "travel_electrical_J": round(E_travel_elec, 2),
    "arm_pose_change_potential_J": round(E_arm, 2), "arm_pose_change_electrical_J": round(E_arm_elec, 2),
    "one_mission_J": round(E_travel_elec + E_arm_elec, 2),
    "one_mission_Wh": round((E_travel_elec + E_arm_elec) / 3600, 4),
    "electronics_assumed_W": 25.0, "target_shift_h": 8.0, "electronics_shift_Wh": 200.0,
    "note": "行驶按10.4m单程与0.5m/s，展开按静势能粗算；控制/视觉/通信8h×25W是电池主要负载，假设需实测修正。",
}

# ---- 读取SolidWorks Motion实测证据 ----
motion = None
mp = OUT / "solidworks" / "motion_report.json"
if mp.exists():
    mj = json.loads(mp.read_text(encoding="utf-8"))
    def box6(key):
        b = mj.get(key) or {}
        return [b.get(k) for k in ("min_x", "min_y", "min_z", "max_x", "max_y", "max_z")]
    motion = {
        "study": mj.get("motion_study"), "duration_s": mj.get("duration_s"), "frame_count": mj.get("frame_count"),
        "motor_count": len(mj.get("motors", [])), "motor_types": [m.get("type") for m in mj.get("motors", [])],
        "motion_controlled_joints": [m.get("joint") for m in mj.get("motors", [])],
        "unactuated_joints": ["J1_Yaw（回转台自由但不驱动）", "四轮不滚动"],
        "lift_displacements_mm": {k: v.get("dy_max_mm") for k, v in mj.get("lift_checks", {}).items()},
        "jaw_checks": mj.get("grip_checks"),
        "telescope_checks": mj.get("telescope_checks"),
        "retract_checks": mj.get("retract_checks"),
        "wrist_camera_lens_final_mm": mj.get("wrist_camera_lens_final_measured_mm"),
        "initial_robot_box_mm": box6("stowed_robot_box_mm"),
        "final_carried_box_mm": box6("final_carried_box_mm"),
        "extended_carried_box_mm": box6("extended_carried_box_mm"),
        "joint_angle_checks": mj.get("angle_checks"),
        "reopen_feature_types": mj.get("reopen_check", {}).get("feature_types"),
        "assumes_passed": mj.get("asserts_passed"),
    }

report = {
    "robot": r["id"], "model": arm["configuration"],
    "states": states, "drive": drive, "arm": armcalc, "lift": liftcalc, "top_shelf_reach": reach, "energy": energy,
    "solidworks_motion": motion,
    "assumptions": "质量/质心为方案预算；质心取简化部件位置；滚阻/附着/传动效率/摩擦与关节静载系数为工程假设，非实测或材料密度积分。",
}
OUT.mkdir(exist_ok=True)
(OUT / "mechanical_design.json").write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")

lines = ["成员A｜AGV-A03 伸缩夹爪抓取式移动操作机器人 —— 结构与选型手算结果", "=" * 68]
lines += ["一、质量预算与质心（整备%.1f kg + 载荷%.1f kg = 满载%.1f kg；预算，非称重）" % (
    r["curb_mass_kg"], r["payload_kg"], r["gross_mass_kg"])]
for k, v in states.items():
    lines.append("  %-15s m=%5.1fkg xCOG=%+.3f m hCOG=%.3f m 前轮线余量=%.3fm 后轮线余量=%.3fm 侧向余量=%.3fm 侧倾阈值≈%.2fm/s²" % (
        k, v["mass_kg"], v["x_com_m"], v["h_com_m"], v["front_margin_m"], v["rear_margin_m"],
        v["lateral_margin_m"], v["lateral_tip_accel_m_s2"]))
lines.append("  支撑矩形：后轮轴x=-0.190 m、前轮轴x=+0.180 m、半轮距0.175 m；四轮麦轮名义总法向分配：")
for k, v in states.items():
    lines.append("    %-15s 后轴总%6.1fN（每轮%5.1fN） 前轴总%6.1fN（每轮%5.1fN）" % (
        k, v["rear_axle_normal_N"], v["normal_each_rear_wheel_N"], v["front_axle_normal_N"], v["normal_each_front_wheel_N"]))
lines += ["", "二、四轮全向底盘行驶初算", "  四轮独立、差速/全向控制，轮径%0.1fmm；F_roll=%.2f N, F_accel=%.2f N, F_grade(5%%)=%.2f N" % (
    r["drive_wheel_diameter_m"] * 1000, F_roll, F_acc, F_grade),
    "  平地+加速F=%.2f N；5%%坡+加速F=%.2f N；每轮需求转矩：平地%.3f N·m、坡道%.3f N·m（η=%.2f）" % (
        F_flat, F_slope, drive["motor_torque_each_flat_Nm"], drive["motor_torque_each_slope_Nm"], eta_drive),
    "  0.80m/s时轮速约%.1f r/min；坡道总牵引功率约%.1f W；%s" % (
        drive["wheel_rpm_at_rated"], drive["total_traction_power_slope_W"], drive["selected_drive"]),
    "  麦轮附着系数假设%.2f：可用牵引力%.1f N > 需求%.1f N，名义裕度%.2f；滚子滑移/横向动力学未验" % (
        mu_tract, available_traction, F_slope, drive["traction_margin_slope"]),
    "", "三、关节臂静载扭矩最不利包络（臂水平、腕部伸缩全伸0.324 m，仅静载×1.5）",
    "  臂总质量%.1f kg（含转台/上臂/前臂/腕部伸缩夹爪），额定载荷%.1f kg；肩-肘%.2f m、肘-腕%.2f m、腕-夹持中心缩回%.3f m/全伸%.3f m" % (
        armcalc["arm_total_mass_kg"], mb["payload"], L2, L3, L4, L4_EXT),
    "  肩关节：静载%.2f N·m → 设计静载%.2f N·m" % (forces["shoulder_static_full_horizontal_Nm"], forces["shoulder_static_full_horizontal_Nm"] * sf_joint),
    "  肘关节：静载%.2f N·m → 设计静载%.2f N·m" % (forces["elbow_static_full_horizontal_Nm"], forces["elbow_static_full_horizontal_Nm"] * sf_joint),
    "  腕关节：静载%.2f N·m → 设计静载%.2f N·m" % (forces["wrist_static_full_horizontal_Nm"], forces["wrist_static_full_horizontal_Nm"] * sf_joint),
    "  夹爪：开口%.0f→%.0f mm，每指行程%.0f mm；μ=0.5、1.5倍安全系数下每指法向力≈%.1f N；夹爪驱动/接触/滑移未验证" % (
        arm["gripper_open_span_m"] * 1000, arm["gripper_closed_span_m"] * 1000, arm["jaw_stroke_m"] * 1000,
        armcalc["gripper"]["required_normal_each_jaw_N"]),
    "  ！3kg载荷不能照搬20kg·cm级小舵机：肩静载约%.1f N·m，需更大关节模组并进一步做动态/刚度校核" % forces["shoulder_static_full_horizontal_Nm"],
    "", "四、一体式三级升降初算（运动学与功率量级，不是可加工定型）",
    "  3级×%.0f mm=%.0f mm，%.1f s同步完成；每级相对母级%.1f mm/s，绝对位移%.0f/%.0f/%.0f mm" % (
        lift["stroke_per_stage_m"] * 1000, lift["total_stroke_m"] * 1000, lift["motion_duration_s"],
        lift_speed * 1000, *[v * 1000 for v in lift["absolute_stage_lifts_m"]]),
    "  全伸肩轴(%.0f,%.0f)mm；腕部伸缩缩回时夹持中心从(%.1f,%.1f)到(%.1f,%.1f)mm；目标=(%.0f,%.0f)mm；伸缩全伸再前移%.0f mm" % (
        P2[0] * 1000, (P2[1] + lift["total_stroke_m"]) * 1000,
        reach["tool_stowed_xy_m"][0] * 1000, reach["tool_stowed_xy_m"][1] * 1000,
        reach["tool_gross_deployed_xy_m"][0] * 1000, reach["tool_gross_deployed_xy_m"][1] * 1000,
        r["top_shelf_tool_target_xy_m"][0] * 1000, r["top_shelf_tool_target_xy_m"][1] * 1000,
        (L4_EXT - L4) * 1000),
    "  升降等效运动质量%.1f kg，等效静载%.1f N；理想机械功率%.1f W，按η=%.2f估算输入约%.1f W" % (
        lift_moving_mass, lift_F, liftcalc["ideal_mechanical_power_W"], eta_lift, liftcalc["drive_input_power_assumed_W"]),
    "  ！三级串联同时动作；直线副传动形式（如电动推杆/丝杠，待选型）/保持制动/背隙/冲击/温升/自锁未验证，本项只证明运动学可达与功率量级。",
    "", "五、能耗/续航粗算",
    "  单程%.1f m@%.1f m/s：行驶耗电%.1f J，展开静势能变化%.1f J（电耗约%.1f J），合计约%.1f J=%.3f Wh/次" % (
        route_m, r["service_speed_m_s"], E_travel_elec, E_arm, E_arm_elec, E_travel_elec + E_arm_elec,
        (E_travel_elec + E_arm_elec) / 3600),
    "  电池%s；控制/视觉假设%.0fW×%.0fh=%.0fWh，容量主要由值守负载决定，假设需实测。" % (
        energy["battery"], energy["electronics_assumed_W"], energy["target_shift_h"], energy["electronics_shift_Wh"]),
    "", "六、SolidWorks Motion实测",
    ("  算例=%s；%.1f s、%s帧、%d个马达(%s)；升降位移=%s mm" % (
        motion["study"], motion["duration_s"], motion["frame_count"], motion["motor_count"],
        "/".join(motion["motion_types"] if "motion_types" in motion else motion["motor_types"]),
        motion["lift_displacements_mm"]) if motion else "  尚未生成运动报告"),
    ("  夹爪=%s" % motion["jaw_checks"]) if motion else "",
    ("  伸缩=%s" % motion["telescope_checks"]) if motion else "",
    "", "注：质量、摩擦系数、附着、静载系数、升降功率效率与夹爪摩擦为假设；滚子滑移、关节动态/间隙、升降传动/冲击、夹爪夹持、线束和真实驱动器均未验证。Motion中货物由Lock配合随滑架运动，不代表接触/摩擦/夹持力或完整取放闭环。" ]
(OUT / "mechanical_design.txt").write_text("\n".join(lines) + "\n", encoding="utf-8")
print("\n".join(lines))
