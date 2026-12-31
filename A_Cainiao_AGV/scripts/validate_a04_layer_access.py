# -*- coding: utf-8 -*-
"""A04-L 分层存取改造：解析几何门限、层位行程、顺序时间轴与初步结构校核。

运行：
    python scripts/validate_a04_layer_access.py

输出到 A_Cainiao_AGV/outputs/solidworks_tote_v2/：
  - a04_geometry_checks.json
  - a04_layer_table.csv
  - a04_motion_schedule.csv
  - a04_handoff.json
  - a04_mechanical_prelim.json

所有结果均可由标准库复现；不依赖 SolidWorks。结构质量是按方案预算的
假定值，必须用后续 SolidWorks 质量属性和 FEA 替换后才能作为定型结论。
"""
from __future__ import annotations

import copy
import csv
import json
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SCRIPTS = ROOT / "scripts"
if str(SCRIPTS) not in sys.path:
    sys.path.insert(0, str(SCRIPTS))
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

import a04_layer_design as d  # noqa: E402

OUT = ROOT / "outputs" / "solidworks_tote_v2"


def write_json(name: str, obj) -> None:
    (OUT / name).write_text(json.dumps(obj, ensure_ascii=False, indent=2), encoding="utf-8")


def write_csv(name: str, rows, fields) -> None:
    path = OUT / name
    with path.open("w", encoding="utf-8-sig", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(fields), extrasaction="ignore")
        w.writeheader()
        for row in rows:
            w.writerow(row)


def map_sensitivity() -> dict:
    """用 A 包官方地图验证 500 mm 层板的三格障碍占位敏感性。

    官方parameters.json已经同步为Rev.2最终3格占位；本函数只为追溯在内存中重建旧400投影。
    不再写回parameters.json；R仍为2格，3格是货架物理占位而非膨胀半径。
    """
    from modules.map_model import (build_grid, bfs_reachable, bfs_shortest_path,
                                   load_parameters, map_inflate)
    p_final = load_parameters()
    start, goal = tuple(p_final["start"]), tuple(p_final["goal"])
    out = {"scope": "官方A_Cainiao_AGV/parameters.json已同步最终3格占位；旧400只在内存重建用于对照。未改B/C/D接口，R仍为2格。"}
    # 从最终3格官方地图反推旧400投影：A排收回北侧新增格，B排收回南侧新增格。
    p = copy.deepcopy(p_final)
    for o in p["obstacles"]:
        if o.get("type") != "shelf":
            continue
        if o["id"].startswith("RACK_A") and o["y0"] == 9:
            o["y0"] = 10
        elif o["id"].startswith("RACK_B") and o["y1"] == 21:
            o["y1"] = 20
    base = build_grid(p)
    for R in (2, 3, 4, 5):
        g = map_inflate(base, R)
        ok, steps = bfs_reachable(g, start, goal)
        out[f"old_400mm_R{R}"] = {"reachable": bool(ok), "steps": steps}
    out["old_400mm_R2_steps"] = bfs_reachable(map_inflate(base, R=2), start, goal)[1]
    final_grid = build_grid(p_final)
    final_ok, final_steps = bfs_reachable(map_inflate(final_grid, 2), start, goal)
    out["official_final_3cell_R2"] = {"reachable": bool(final_ok), "steps": final_steps}
    out["official_final_shelf_cells"] = sum(
        (o["x1"] - o["x0"] + 1) * (o["y1"] - o["y0"] + 1)
        for o in p_final["obstacles"] if o.get("type") == "shelf")

    rows = []
    for mode in ("south", "north", "split", "center_out"):
        q = copy.deepcopy(p)
        for o in q["obstacles"]:
            if o.get("type") != "shelf":
                continue
            if mode == "south":
                o["y1"] += 1
            elif mode == "north":
                o["y0"] -= 1
            elif mode == "split":
                if o["id"].startswith("RACK_A"):
                    o["y1"] += 1
                else:
                    o["y0"] -= 1
            elif mode == "center_out":
                if o["id"].startswith("RACK_A"):
                    o["y0"] -= 1
                else:
                    o["y1"] += 1
        g = map_inflate(build_grid(q), 2)
        ok, steps = bfs_reachable(g, start, goal)
        path = bfs_shortest_path(g, start, goal) if ok else None
        rows.append({"mode": mode, "final": mode == "center_out", "reachable_R2": bool(ok), "steps": steps,
                     "points": len(path) if path else None})
    out["three_cell_600mm_shelf_sensitivity"] = rows
    out["final_direction"] = "center_out"
    out["final_direction_meaning"] = "A1–A3前立面朝南、层板向北背侧扩；B1–B3前立面朝北、层板向南背侧扩；两排都朝中央主通道。"
    out["conclusion"] = ("官方A_Cainiao_AGV/parameters.json已按Rev.2最终center_out更新为3格/600占位"
                         "（原货架136格+新增68格=204格）；R仍为2、主路径（至B1前对接位）"
                         + str(final_steps) + "步。D的400投影136对接格是旧基线；"
                         "136（400投影）→3格定稿后D回填。仅指定前立面为层口对接面，"
                         "A预检候选60（A1/A2/A3=13/11/6，B1/B2/B3=13/11/6），W/E端面不得混入。")
    return out


def structural_prelim() -> dict:
    """A7 的方案级初步校核。质量与重心为假定预算，不是称重结果。"""
    g = 9.81
    # 质量点：质量kg、(x,y,z)m。假定值必须在有CAD质量属性后替换。
    mass_items = {
        "底盘/电池/四轮/复用件": (55.0, (0.0, 0.22, 0.0)),
        "门架": (15.0, (-0.15, 1.10, 0.0)),
        "升降托台": (8.0, (0.03, 0.58, 0.0)),
        "两级货叉": (6.0, (-0.06, 0.50, 0.0)),
        "料箱+包裹": (8.0, (0.07, 0.595, 0.0)),
    }
    total = sum(m for m, _ in mass_items.values())

    def cg(items):
        mx = sum(m * p[0] for m, p in items.values())
        my = sum(m * p[1] for m, p in items.values())
        mz = sum(m * p[2] for m, p in items.values())
        return (mx / total, my / total, mz / total)

    stowed = dict(mass_items)
    cg_st = cg(stowed)
    # L6 放箱前（叉全伸+670，托台+1330），仍在车上、尚未下降落箱。
    deposit = dict(mass_items)
    deposit["升降托台"] = (8.0, (0.03, 0.58 + 1.330, 0.0))
    deposit["两级货叉"] = (6.0, (-0.06 + 0.670, 0.50 + 1.330, 0.0))
    deposit["料箱+包裹"] = (8.0, (0.07 + 0.670, 0.595 + 1.330, 0.0))
    cg_dp = cg(deposit)
    # 轮地接触点；门架固定在底盘上。
    contacts_x = (-0.190, 0.180)
    contacts_z = (-0.175, 0.175)
    design_accel = 0.5

    def margins(c):
        x, y, z = c
        fwd = (contacts_x[1] - x) * g / y
        rear = (x - contacts_x[0]) * g / y
        side = (0.175 - abs(z)) * g / y
        return {"tip_accel_forward_mps2": round(fwd, 3),
                "tip_accel_rear_mps2": round(rear, 3),
                "tip_accel_side_mps2": round(side, 3),
                "static_cg_inside_support_polygon": bool(contacts_x[0] < x < contacts_x[1] and abs(z) < 0.175),
                "factor_vs_design_accel": round(min(fwd, rear, side) / design_accel, 2)}

    # 门架导向柱：最不利为左柱 r12，L=1884 mm，两端按最保守 K=2 悬臂柱。
    E = 200e9
    L = (d.MAST_GUIDE_TOP_Y_MM - 236.0) / 1000.0
    d_left = 0.024
    I = math.pi * d_left ** 4 / 64.0
    pcr = math.pi ** 2 * E * I / (2.0 * L) ** 2
    carriage_load = (8.0 + 6.0 + 8.0) * g
    # 单根左导柱承担全部竖向工作载荷的保守假设。
    # 货叉：只按后横梁支承、导轨滑块不承载的最不利悬臂模型；到料箱重心 380 mm。
    I_tine = (d.TINE_WIDTH_MM / 1000.0) * (d.TINE_HEIGHT_MM / 1000.0) ** 3 / 12.0
    # 最不利让一根叉齿承担全部8 kg；正常两根分担时除2。
    P_one = 8.0 * g  # 单根全载时的 N；正常双齿分担时每根减半
    L_fork = (0.070 - d.TINE_LOCAL_X_MIN_MM / 1000.0)  # 0.38 m
    defl_one = P_one * L_fork ** 3 / (3.0 * E * I_tine)
    defl_two = (P_one / 2.0) * L_fork ** 3 / (3.0 * E * I_tine)
    sigma_one = (P_one * L_fork) * (d.TINE_HEIGHT_MM / 2000.0) / I_tine
    sigma_two = ((P_one / 2.0) * L_fork) * (d.TINE_HEIGHT_MM / 2000.0) / I_tine
    results = {
        "status": "方案级初算；未完成SolidWorks质量属性、FEA、模态或样机试验，不能作为定型强度结论。",
        "assumptions": {
            "mass_budget_kg": {k: v[0] for k, v in mass_items.items()},
            "gross_mass_kg": total,
            "design_accel_mps2": design_accel,
            "steel_E_GPa": 200.0,
            "fork_support": "最保守：仅后横梁固定，忽略一级/二级导轨滑块承载；单根叉齿承担全部载荷。",
        },
        "transport_stowed": {"cg_m": [round(v, 4) for v in cg_st], **margins(cg_st)},
        "deposit_L6_full_extension_before_lower": {"cg_m": [round(v, 4) for v in cg_dp], **margins(cg_dp)},
        "mast_guide_buckling": {
            "member": "左导向柱 d=24 mm，长度1884 mm，钢，K=2.0（固定-自由，最保守）",
            "E_GPa": 200.0, "I_m4": I, "effective_length_factor": 2.0,
            "Euler_Pcr_N": round(pcr, 1),
            "vertical_work_load_if_one_rod_takes_all_N": round(carriage_load, 1),
            "Euler_FS": round(pcr / carriage_load, 2),
            "note": "右柱d=28mm更强；门架框架、螺栓、初始缺陷和局部屈曲未做FEA。屈曲初算通过不等于结构定型。",
        },
        "fork_tine_bending": {
            "section_mm": [d.TINE_HEIGHT_MM, d.TINE_WIDTH_MM],
            "I_m4": I_tine,
            "cantilever_arm_m": round(L_fork, 4),
            "single_tine_all_load_N": round(P_one, 2),
            "single_tine_all_load_tip_deflection_mm": round(defl_one * 1000.0, 3),
            "single_tine_all_load_stress_MPa": round(sigma_one / 1e6, 2),
            "two_tines_equal_load_tip_deflection_mm": round(defl_two * 1000.0, 3),
            "two_tines_equal_load_stress_MPa": round(sigma_two / 1e6, 2),
            "note": "悬臂长度0.38 m是最保守的后横梁固定模型；实际二级叉由导轨滑块在中部承载，"
                    "须在SolidWorks或样机上复测挠度。静态钢屈服强度按≥235 MPa时，双齿形式名义安全系数已足够，"
                    "但紧固件、冲击/制动、侧向扭转和疲劳均未校核。",
        },
        "anti_fall_and_interlocks": {
            "implemented_in_model": False,
            "required": [
                "Lift_Y 上/下机械硬限位 -210/+1340 mm；Fork Stage1 0/390 mm；Stage2 0/280 mm；均需独立限位和超程停止。",
                "升降驱动采用失电制动或自锁传动；载货悬停不得只依靠电机保持，防坠制动器与安全棘爪须选型复核。",
                "货叉只有在目标层到位、目标码内容匹配、托台停止后才允许伸出；只有叉完全伸出、已下降20 mm落箱并再降14 mm至叉唇让位位（H-504，叉唇顶低于层板顶2 mm）才允许空叉收回。",
                "带叉未复位、料箱未落稳或错码/超时都不得行驶；SAFE_STOP应切动力并保持抱闸。",
            ],
            "not_done": "制动器型号/保持力矩、丝杠自锁、防坠棘轮、限位开关可靠性、控制互锁和气动/电气失效模式未设计或试验。",
        },
        "modal_analysis": {
            "performed": False,
            "reason": "未建立可用的SolidWorks/有限元模型；不可用静态Euler结果代替模态或共振评估。",
        },
    }
    return results


def limits() -> dict:
    return {
        "lift_y_mm": {"min": d.LIFT_MIN_MM, "max": d.LIFT_MAX_MM,
                      "raise_targets": {n: d.raise_lift_mm(h) for n, h in zip(d.LAYER_NAMES, d.LAYER_HEIGHTS_MM)},
                      "lower_targets": {n: d.lower_lift_mm(h) for n, h in zip(d.LAYER_NAMES, d.LAYER_HEIGHTS_MM)},
                      "clear_targets": {n: d.clear_lift_mm(h) for n, h in zip(d.LAYER_NAMES, d.LAYER_HEIGHTS_MM)}},
        "fork_stage1_x_mm": {"min": 0.0, "max": d.FORK_STAGE1_STROKE_MM},
        "fork_stage2_x_mm": {"min": 0.0, "max": d.FORK_STAGE2_STROKE_MM},
        "fork_total_x_mm": {"min": 0.0, "max": d.FORK_TOTAL_STROKE_MM},
    }


def main() -> None:
    OUT.mkdir(parents=True, exist_ok=True)
    geo = {
        "schema": d.SCHEMA, "envelope": d.envelope_checks(), "tolerance": d.tolerance_checks(),
        "layers": d.layer_table(), "camera": d.camera_checks(), "limits": limits(),
        "map_sensitivity": map_sensitivity(),
    }
    write_json("a04_geometry_checks.json", geo)
    write_json("a04_handoff.json", d.as_handoff())
    write_csv("a04_layer_table.csv", d.layer_table(),
              ["layer", "shelf_surface_y_mm", "raise_lift_mm", "lower_lift_mm", "clear_lift_mm",
               "reset_lift_mm", "tote_bottom_raised_y_mm", "tote_bottom_landed_y_mm",
               "lip_top_y_at_release_mm", "lip_top_y_at_clear_mm", "fork_total_stroke_mm",
               "lower_camera_y_at_scan_mm", "top_camera_y_at_scan_mm"])
    sched = d.sample_schedule(d.LIFT_DEFAULT_LAYER, 0.05)
    write_csv("a04_motion_schedule.csv", sched,
              ["t_s", "lift_y", "stage1_x", "stage2_x", "fork_total_mm", "tote_x", "tote_y"])
    write_json("a04_mechanical_prelim.json", structural_prelim())

    tol = geo["tolerance"]
    print("A04-L Rev.2")
    print("tolerance:", json.dumps(tol, ensure_ascii=False))
    print("layers:", json.dumps(d.layer_table(), ensure_ascii=False)[:900])
    print("map sensitivity:", json.dumps(geo["map_sensitivity"], ensure_ascii=False))
    print("outputs:", OUT)


if __name__ == "__main__":
    main()
