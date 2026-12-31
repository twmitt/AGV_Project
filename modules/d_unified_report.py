"""D 侧统一测试报告：路线图、实际轨迹图、逐点障碍掩码与汇总指标。

所有数据来自同一次 run_delivery_task 仿真，供周五汇报直接展示。
范围声明：订单、机构高度范围和视觉阈值仍为教学假设，未连接真实相机或机构。
"""
import csv
import json
import math
from pathlib import Path

from .contracts import cell_to_pose
from .d_body_safety import swept_circle_clear
from .d_visual_gate import height_allowed
from .path_visualization import save_path_image


CELL_PX = 32
LEFT_PX = 64
TOP_PX = 80


def wrap_angle_deg(angle_rad):
    """把角度差归一到 [-180, 180] 度。"""
    return math.degrees((angle_rad + math.pi) % (2 * math.pi) - math.pi)


def _world_to_px(x, y, grid_height, y_down=False):
    """把格索引（整数）换算为格中心像素。"""
    row = y if y_down else grid_height - 1 - y
    return (LEFT_PX + x * CELL_PX + CELL_PX // 2,
            TOP_PX + row * CELL_PX + CELL_PX // 2)


def _meter_to_px(x_m, y_m, res, grid_height, y_down=False):
    """把连续米坐标换算为像素；格中心 (x+0.5)*res 恰好落在格中心像素上。"""
    col = x_m / res
    row = y_m / res if y_down else grid_height - y_m / res
    return (LEFT_PX + col * CELL_PX, TOP_PX + row * CELL_PX)


def cell_mask(inflated, x, y):
    """返回格点障碍掩码；越界返回 None。"""
    if not inflated or not (0 <= y < len(inflated)) or not (0 <= x < len(inflated[0])):
        return None
    return inflated[y][x]


def path_mask_rows(path, inflated, grid, res, radius):
    """逐路径点记录掩码，并核对相邻段扫过的圆形车身包络。"""
    rows = []
    for step, (x, y) in enumerate(path):
        clear = True
        if step > 0:
            a = cell_to_pose(path[step - 1], res)
            b = cell_to_pose((x, y), res)
            clear = swept_circle_clear(grid, res, radius, a, b)
        rows.append({"step": step, "x": x, "y": y,
                     "mask": cell_mask(inflated, x, y),
                     "body_clear": int(clear)})
    return rows


def track_mask_rows(track, inflated, grid, res, radius):
    """逐轨迹采样点记录格坐标、障碍掩码及车身包络。"""
    rows = []
    previous = None
    for sample, row in enumerate(track):
        x, y = int(row["x_m"] // res), int(row["y_m"] // res)
        pose = cell_to_pose((x, y), res)
        clear = swept_circle_clear(grid, res, radius, pose, pose)
        if previous is not None:
            a = type(pose)(previous["x_m"], previous["y_m"], previous["theta_rad"])
            b = type(pose)(row["x_m"], row["y_m"], row["theta_rad"])
            clear = clear and swept_circle_clear(grid, res, radius, a, b)
        rows.append({"sample": sample, "time_s": row["time_s"],
                     "x_m": round(row["x_m"], 6), "y_m": round(row["y_m"], 6),
                     "theta_rad": round(row["theta_rad"], 6),
                     "v_mps": round(row["v_mps"], 6),
                     "omega_radps": round(row["omega_radps"], 6),
                     "left_mps": round(row["left_mps"], 6),
                     "right_mps": round(row["right_mps"], 6),
                     "x_cell": x, "y_cell": y,
                     "mask": cell_mask(inflated, x, y),
                     "collision": int(row["collision"]),
                     "body_clear": int(clear)})
        previous = row
    return rows


def _pickplace_brief(pickplace):
    """把 C 的 arm_pickplace 动作链（约 10 KB）提炼为报告摘要，避免整块写入 summary。"""
    if not pickplace:
        return None
    audit = pickplace.get("audit") or {}
    gates = pickplace.get("gate_checks") or {}
    return {
        "source": audit.get("source"),
        "consistent": bool(audit.get("consistent")),
        "phases": len(pickplace.get("phases") or []),
        "events": len(pickplace.get("events") or []),
        "cargo_states": len(pickplace.get("cargo_state_machine") or []),
        "waypoints": len(pickplace.get("waypoints") or []),
        "layer_variants": len(pickplace.get("layer_variants") or {}),
        "duration_s": audit.get("duration_s"),
        "frame_count": audit.get("frame_count"),
        "min_frame_reach_margin_mm": audit.get("min_frame_reach_margin_mm"),
        "ik_fk_max_error_mm": audit.get("ik_fk_max_error_mm"),
        "gate_checks": dict(gates),
        "gate_all_pass": bool(gates) and all(gates.values()),
        "boundary": audit.get("boundary"),
    }


def build_summary(result, evidence):
    """汇总规划、运动、视觉、机构与放行判定。"""
    path = result.get("path", [])
    track = result.get("track", [])
    grid = evidence["grid"]
    inflated = evidence["inflated"]
    res = evidence["resolution_m"]
    radius = evidence["body_radius_m"]
    goal = evidence.get("goal_world") or evidence["start_world"]
    theta = evidence.get("goal_theta_rad", 0.0)
    plan = evidence.get("plan_info", {})
    visual = result.get("visual_check") or {}
    deploy = result.get("deploy_check") or {}
    a04 = result.get("a04_execution") or {}
    is_a04 = bool(a04)
    # C 的历史联调扩展字段（原 AGV-A03-R2，现仅兼容旧结果）：仅在结果里存在时纳入报告，主线报告不变。
    stow = result.get("cargo_stow_check") or {}
    avoidance = result.get("avoidance") or {}
    av_stats = avoidance.get("stats") or {}
    r2_extra = result.get("a03_r2") or {}
    pickplace_brief = _pickplace_brief(r2_extra.get("arm_pickplace"))
    has_r2 = bool(stow or avoidance or r2_extra)
    path_masks = evidence.get("path_masks", [])
    track_masks = evidence.get("track_masks", [])
    height_ok = height_allowed(evidence.get("height_m"), evidence.get("mechanism_limits"))

    target = cell_to_pose(goal, res, theta)
    pos_err = heading_err = None
    if track:
        last = track[-1]
        pos_err = math.hypot(last["x_m"] - target.x_m, last["y_m"] - target.y_m)
        heading_err = abs(wrap_angle_deg(last["theta_rad"] - theta))

    collisions = sum(1 for row in track if row["collision"])
    path_mask_bad = sum(1 for row in path_masks if row["mask"] != 0)
    track_mask_bad = sum(1 for row in track_masks if row["mask"] != 0)
    body_bad = sum(1 for row in path_masks + track_masks if not row["body_clear"])
    planned_distance_m = max(0, len(path) - 1) * res
    drive_time_s = track[-1]["time_s"] if track else 0.0

    stow_ok = (not stow) or bool(stow.get("ok"))
    if is_a04:
        a04_ok = bool(a04.get("all_gates_pass"))
        allowed = result["state"] == "DONE" and a04_ok and stow_ok
    else:
        allowed = result["state"] == "DONE" and bool(deploy.get("safe", False)) and stow_ok
    if allowed:
        release_reason = ("A04七相位门控全部通过" if is_a04
                          else deploy.get("reason", "机构放行"))
    elif stow and not stow_ok:
        release_reason = stow.get("reason", "载货姿态门控未通过")
    elif is_a04:
        failures = a04.get("failures") or []
        release_reason = (a04.get("reason_code")
                          or (failures[0] if failures else result.get("reason", "A04门控未通过")))
    else:
        release_reason = (deploy.get("reason") if deploy and not deploy.get("safe")
                          else result.get("reason", "任务未放行"))

    checks = {
        "correct_dispatch": bool(evidence.get("cargo_decode", {}).get("success")
                                 and evidence.get("cargo_decode", {}).get("content") == result.get("cargo")
                                 and result.get("cargo") in (evidence.get("config") or {}).get("orders", {})),
        "route_reachable": bool(path) and bool(plan.get("valid", False)),
        "path_mask_clear": path_mask_bad == 0,
        "track_mask_clear": track_mask_bad == 0,
        "body_no_collision": collisions == 0 and body_bad == 0,
        "arrival_accuracy": (pos_err is not None and pos_err <= 0.10
                             and heading_err is not None and heading_err <= 5.0),
        "arrival_qr_ok": bool(visual.get("ok", False))
                         and visual.get("content") == evidence.get("target_qr"),
        "height_compliant": height_ok,
        "mechanism_release": allowed,
    }
    if is_a04:
        # A04 通道没有旧 ARM_DEPLOY 的 deploy_check，门控结论来自七相位执行结果。
        checks["a04_gates_pass"] = a04_ok
    if has_r2:
        checks["cargo_stow_gate"] = stow_ok
        checks["avoidance_no_collision"] = av_stats.get("total_collisions", 0) == 0
        # 取放闭环是 C 本轮新增字段，仅在结果里存在时才补充核对项，旧结果不因此判 FAIL。
        if pickplace_brief:
            checks["pickplace_audit_consistent"] = pickplace_brief["consistent"]
            checks["pickplace_gate_checks"] = pickplace_brief["gate_all_pass"]
    summary = {
        "state": result["state"],
        "reason": result.get("reason"),
        "scope": "simulation_only",
        "cargo": {
            "cargo_qr": result.get("cargo"),
            "cargo_decode": evidence.get("cargo_decode"),
            "target_qr": evidence.get("target_qr"),
            "arrival_decode": evidence.get("arrival_decode"),
            "arrival_verify": evidence.get("arrival_verify"),
        },
        "planning": {
            "parameter_source": "parameters.json（A04-L 口径）",
            "start_world": list(evidence["start_world"]),
            "goal_world": list(goal),
            "goal_cell_in_a03_image": result.get("goal_cell"),
            "resolution_m": res,
            "inflation_radius_cells": evidence["inflation_radius_cells"],
            "body_radius_m": radius,
            "planned_points": len(path),
            "planned_steps": max(0, len(path) - 1),
            "planned_distance_m": round(planned_distance_m, 4),
            "planning_time_ms": round(plan.get("elapsed_ms", 0.0), 4),
            "expanded_nodes": plan.get("expanded", 0),
            "frontier_peak": plan.get("frontier_peak", 0),
            "bfs_steps": plan.get("bfs_steps"),
            "optimal_match": plan.get("optimal_match"),
            "obstacle_cells": sum(map(sum, grid)),
            "blocked_cells": sum(map(sum, inflated)),
            "raw_blocked_cells": sum(map(sum, grid)),
            "free_cells": sum(v == 0 for row in inflated for v in row),
            "safety_band_cells": sum(map(sum, inflated)) - sum(map(sum, grid)),
        },
        "motion": {
            "track_samples": len(track),
            "drive_time_s": round(drive_time_s, 3),
            "collision_count": collisions,
            "path_mask_violations": path_mask_bad,
            "track_mask_violations": track_mask_bad,
            "body_envelope_violations": body_bad,
            "position_error_m": round(pos_err, 6) if pos_err is not None else None,
            "heading_error_deg": round(heading_err, 4) if heading_err is not None else None,
            "position_limit_m": 0.10,
            "heading_limit_deg": 5.0,
        },
        "visual": {
            "alignment": visual or None,
            "max_offset_norm": (evidence.get("config") or {}).get("visual", {}).get("max_offset_norm"),
            "scope": "图像层中心偏差门控，不推算物理距离与方向；待相机安装位置确定后与 C 闭环联调",
        },
        "mechanism": {
            "height_m": evidence.get("height_m"),
            "mechanism_limits": evidence.get("mechanism_limits"),
            "height_allowed": height_ok,
            "deploy_check": deploy or None,
            "release_decision": "ALLOW" if allowed else "DENY",
            "release_reason": release_reason,
            "scope": "软件门控演示；A 的机构展开包络与真实投递能力待验证",
        },
        "checks": checks,
        "passed": all(checks.values()),
        "coordinate_note": ("全链路统一使用世界坐标（左下角原点、+y 向上、grid[y][x]），"
                            "与 contracts.cell_to_pose 一致；A 官方原始栅格（a03_map_raw.json）50x40、0.20 m/格"
                            "（10.0 m x 8.0 m）为 A 交付的输入格式（左上原点 (列,行)），"
                            "仅在 modules/d_a03_planning.py 的 load_world_map / "
                            "a03_image_cell_to_world 处换算一次，代码其余部分不再翻转。"
                            "格中心米坐标 world_x=(x+0.5)*0.20、world_y=(y+0.5)*0.20；"
                            "屏幕绘制时按 +y 向上翻转行，按比例尺放大到现实世界。"),
        "assumptions": [
            "货物订单与目标码为教学假设，正式对应表待组长与 A 确认",
            "机构高度范围与视觉中心偏差阈值为仿真假设，待 A 的机构与相机安装确定后更新",
            "二维码为合成图像输入，未连接真实相机与视觉伺服闭环",
        ],
    }
    if has_r2:
        summary["r2_integration"] = {
            "cargo_stow_check": stow or None,
            "avoidance_stats": ({k: av_stats.get(k) for k in (
                "total_time_s", "total_collisions", "min_pedestrian_distance_m",
                "wait_time_s", "replan_count")} if av_stats else None),
            "goal_theta_rad": r2_extra.get("goal_theta_rad"),
            "map_source": r2_extra.get("map_source"),
            "gripper_clearance": r2_extra.get("gripper_clearance"),
            "compare": r2_extra.get("compare"),
            "arm_pickplace": pickplace_brief,
            "scope": ("历史联调扩展：兼容旧 AGV-A03-R2 载货姿态门控、行人避障与取放闭环动作链结果（A04-L 主线不使用）；"
                      "软件演示层约束，无机械互锁，不得视作安全认证"),
        }
    if is_a04:
        summary["a04_channel"] = {
            "mode": a04.get("mode"),
            "phases": list(a04.get("phases") or []),
            "gates": dict(a04.get("gates") or {}),
            "all_gates_pass": a04_ok,
            "reason_code": a04.get("reason_code"),
            "failures": list(a04.get("failures") or []),
            "fork_stroke_mm": a04.get("fork_stroke_mm"),
            "stage1_mm": a04.get("stage1_mm"),
            "stage2_mm": a04.get("stage2_mm"),
            "fork_speed_mps": a04.get("fork_speed_mps"),
            "docking_distance_tol_mm": a04.get("docking_distance_tol_mm"),
            "docking_heading_tol_deg": a04.get("docking_heading_tol_deg"),
            "lateral_residual_mm": a04.get("lateral_residual_mm"),
            "scope": "A04-L 七相位分层存取软件门控；不代替实机控制与安全认证",
        }
    return summary


def _write_csv(path, rows):
    if not rows:
        return
    with Path(path).open("w", encoding="utf-8-sig", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)


def _draw_route_map(result, evidence, output):
    """在彩色 A* 路线图上叠加实际轨迹（世界坐标，+y 向上）。"""
    import cv2
    import numpy as np

    grid = evidence["grid"]
    inflated = evidence["inflated"]
    res = evidence["resolution_m"]
    path = result.get("path", [])
    track = result.get("track", [])
    height = len(grid)
    start, goal = evidence["start_world"], evidence["goal_world"]
    save_path_image(grid, path, start, goal, output,
                    inflated=inflated, resolution_m=res, y_down=False)
    # Windows下cv2.imread/imwrite不能可靠处理中文路径；用字节流读回再绘制。
    image = cv2.imdecode(np.fromfile(str(output), dtype=np.uint8), cv2.IMREAD_COLOR)
    if image is None:
        return
    if len(track) > 1:
        pts = np.array([_meter_to_px(row["x_m"], row["y_m"], res, height)
                        for row in track], dtype=np.int32)
        cv2.polylines(image, [pts], False, (220, 40, 190), 2, cv2.LINE_AA)
        for p in pts[::max(1, len(pts) // 60)]:
            cv2.circle(image, tuple(p), 2, (220, 40, 190), -1, cv2.LINE_AA)
    legend_y = TOP_PX + height * CELL_PX + 48
    cv2.circle(image, (LEFT_PX + 572, legend_y), 6, (220, 40, 190), -1, cv2.LINE_AA)
    cv2.putText(image, "Actual Track", (LEFT_PX + 583, legend_y + 5),
                cv2.FONT_HERSHEY_SIMPLEX, 0.43, (60, 70, 85), 1, cv2.LINE_AA)
    ok, encoded = cv2.imencode(".png", image)
    if ok:
        encoded.tofile(str(output))


def _draw_trajectory_image(result, evidence, summary, output):
    """绘制规划路线与实际轨迹对照图及关键指标栏。"""
    import cv2
    import numpy as np

    grid = evidence["grid"]
    inflated = evidence["inflated"]
    res = evidence["resolution_m"]
    height, width = len(grid), len(grid[0])
    path = result.get("path", [])
    track = result.get("track", [])
    start, goal = evidence["start_world"], evidence["goal_world"]
    canvas_w = max(760, LEFT_PX + width * CELL_PX + 35)
    canvas_h = TOP_PX + height * CELL_PX + 150
    canvas = np.full((canvas_h, canvas_w, 3), 248, dtype=np.uint8)

    for y, row in enumerate(grid):
        for x, value in enumerate(row):
            px, py = LEFT_PX + x * CELL_PX, TOP_PX + (height - 1 - y) * CELL_PX
            color = ((65, 72, 84) if value else
                     (152, 205, 255) if inflated[y][x] else
                     (255, 255, 255))
            cv2.rectangle(canvas, (px, py), (px + CELL_PX, py + CELL_PX), color, -1)
            cv2.rectangle(canvas, (px, py), (px + CELL_PX, py + CELL_PX), (222, 225, 230), 1)
    if len(path) > 1:
        pts = np.array([_world_to_px(x, y, height) for x, y in path], dtype=np.int32)
        cv2.polylines(canvas, [pts], False, (210, 105, 30), 4, cv2.LINE_AA)
    if len(track) > 1:
        pts = np.array([_meter_to_px(row["x_m"], row["y_m"], res, height)
                        for row in track], dtype=np.int32)
        cv2.polylines(canvas, [pts], False, (220, 40, 190), 2, cv2.LINE_AA)
        for p in pts[::max(1, len(pts) // 80)]:
            cv2.circle(canvas, tuple(p), 2, (220, 40, 190), -1, cv2.LINE_AA)
    for p, color in ((start, (70, 160, 45)), (goal, (55, 65, 220))):
        cv2.circle(canvas, _world_to_px(p[0], p[1], height), 9, color, -1, cv2.LINE_AA)
        cv2.circle(canvas, _world_to_px(p[0], p[1], height), 9, (255, 255, 255), 2, cv2.LINE_AA)

    font = cv2.FONT_HERSHEY_SIMPLEX
    plan, motion, mech = summary["planning"], summary["motion"], summary["mechanism"]
    cv2.putText(canvas, "UNIFIED DELIVERY REPORT - ROUTE & TRACK",
                (LEFT_PX, 30), font, 0.8, (45, 55, 70), 2, cv2.LINE_AA)
    cv2.putText(canvas, f"A* {plan['planned_steps']} steps / {plan['planned_distance_m']:.2f} m | "
                f"plan {plan['planning_time_ms']:.3f} ms | drive {motion['drive_time_s']:.2f} s",
                (LEFT_PX, 54), font, 0.5, (75, 85, 100), 1, cv2.LINE_AA)
    legend_y = TOP_PX + height * CELL_PX + 20
    for x, color, label in ((LEFT_PX, (70, 160, 45), "Start"),
                            (LEFT_PX + 110, (55, 65, 220), "Goal"),
                            (LEFT_PX + 210, (210, 105, 30), "A* Path"),
                            (LEFT_PX + 330, (220, 40, 190), "Actual Track"),
                            (LEFT_PX + 500, (65, 72, 84), "Obstacle"),
                            (LEFT_PX + 620, (152, 205, 255), "Inflated")):
        cv2.circle(canvas, (x + 7, legend_y), 6, color, -1, cv2.LINE_AA)
        cv2.putText(canvas, label, (x + 18, legend_y + 5), font, 0.43,
                    (60, 70, 85), 1, cv2.LINE_AA)
    err_text = ("pos_err={}m head_err={}deg collisions={} masks_bad={}/{}".format(
        motion["position_error_m"], motion["heading_error_deg"], motion["collision_count"],
        motion["path_mask_violations"] + motion["track_mask_violations"],
        motion["body_envelope_violations"]))
    cv2.putText(canvas, err_text, (LEFT_PX, legend_y + 35), font, 0.48,
                (40, 55, 75), 1, cv2.LINE_AA)
    if summary.get("a04_channel"):
        a04 = summary["a04_channel"]
        status_text = (f"State={summary['state']} | Release={mech['release_decision']} | "
                       f"A04_gates={a04.get('all_gates_pass')} | "
                       f"phases={len(a04.get('phases') or [])} | "
                       f"mode={a04.get('mode')} | height_ok={mech['height_allowed']}")
    else:
        deploy = mech.get("deploy_check") or {}
        status_text = (f"State={summary['state']} | Release={mech['release_decision']} | "
                       f"deploy_safe={deploy.get('safe')} | height_ok={mech['height_allowed']}")
    cv2.putText(canvas, status_text,
                (LEFT_PX, legend_y + 60), font, 0.48, (40, 55, 75), 1, cv2.LINE_AA)
    ok, encoded = cv2.imencode(".png", canvas)
    if not ok:
        raise RuntimeError("轨迹图 PNG 编码失败")
    encoded.tofile(str(output))


def _render_markdown(summary, files):
    plan, motion, visual, mech = (summary[k] for k in ("planning", "motion", "visual", "mechanism"))
    checks = summary["checks"]
    lines = [
        "# 统一仿真测试报告",
        "",
        "> 范围：纯 Python + OpenCV 二维栅格仿真；订单、机构高度范围与视觉阈值均为教学假设，未连接真实相机或机构。",
        "",
        f"- 任务状态：**{summary['state']}**（原因：`{summary['reason']}`）",
        f"- 货物码：`{summary['cargo']['cargo_qr']}` → 到站码：`{summary['cargo']['target_qr']}`",
        f"- 综合判定：**{'PASS' if summary['passed'] else 'FAIL'}**",
        "",
        "## 规划与运动指标",
        "",
        "| 指标 | 数值 |",
        "|---|---|",
        f"| 地图与分辨率 | 50×40 格，{plan['resolution_m']:.2f} m/格（10.0 m × 8.0 m） |",
        f"| 车身行驶半径 | {plan['body_radius_m']:.2f} m（膨胀 {plan['inflation_radius_cells']} 格） |",
        f"| 起点（世界格）→ 终点（世界格） | {plan['start_world']} → {plan['goal_world']} |",
        f"| A* 路径点 / 步数 / 规划距离 | {plan['planned_points']} / {plan['planned_steps']} / {plan['planned_distance_m']:.2f} m |",
        f"| BFS 最短步数核对 | {plan['bfs_steps']}（最优一致：{plan['optimal_match']}） |",
        f"| 规划耗时 / 展开节点 / 队列峰值 | {plan['planning_time_ms']:.4f} ms / {plan['expanded_nodes']} / {plan['frontier_peak']} |",
        f"| 原始障碍 / 膨胀后禁行格 | {plan['raw_blocked_cells']} / {plan['blocked_cells']} |",
        f"| 轨迹采样点 / 行驶耗时 | {motion['track_samples']} / {motion['drive_time_s']:.2f} s |",
        f"| 碰撞次数 / 路径掩码异常 / 轨迹掩码异常 / 车身包络异常 | {motion['collision_count']} / {motion['path_mask_violations']} / {motion['track_mask_violations']} / {motion['body_envelope_violations']} |",
        f"| 终点位置误差 / 航向误差 | {motion['position_error_m']} m（≤{motion['position_limit_m']}） / {motion['heading_error_deg']}°（≤{motion['heading_limit_deg']}°） |",
        "",
        "## 视觉与机构放行",
        "",
        f"- 到站码识别：`{visual['alignment'] or '无'}`；阈值 `max_offset_norm={visual['max_offset_norm']}`。",
        f"- 视觉范围：{visual['scope']}。",
        f"- 目标高度 `{mech['height_m']}` m，假设机构范围 `{mech['mechanism_limits']}` → 高度合规 `{mech['height_allowed']}`。",
        f"- 机构判定：**{mech['release_decision']}**，原因：`{mech['release_reason']}`；展开门控详情：`{mech['deploy_check']}`。",
    ]
    if summary.get("a04_channel"):
        a04 = summary["a04_channel"]
        lines.append(
            f"- A04七相位门控：**{'PASS' if a04.get('all_gates_pass') else 'FAIL'}**"
            f"（模式 `{a04.get('mode')}`）；相位 `{a04.get('gates')}`。")
        lines.append(
            f"- A04叉行程 `{a04.get('fork_stroke_mm')}` mm"
            f"（一级 `{a04.get('stage1_mm')}` + 二级 `{a04.get('stage2_mm')}`），"
            f"速度 `{a04.get('fork_speed_mps')}` m/s；"
            f"停靠门控 ±`{a04.get('docking_distance_tol_mm')}` mm、"
            f"航向 ±`{a04.get('docking_heading_tol_deg')}`°。")
    lines += [""]
    if summary.get("r2_integration"):
        r2 = summary["r2_integration"]
        lines += ["## A03-R2 载货姿态与行人避障（联调扩展）", ""]
        if r2.get("cargo_stow_check"):
            st = r2["cargo_stow_check"]
            lines.append(f"- 载货姿态门控：**{'ALLOW' if st.get('ok') else 'DENY'}**，原因：`{st.get('reason')}`；下挂爪净空：`{st.get('clearance')}`。")
        if r2.get("avoidance_stats"):
            s = r2["avoidance_stats"]
            lines.append(f"- 行人避障：总碰撞 {s.get('total_collisions')}，最小行人距 {s.get('min_pedestrian_distance_m')} m，停等 {s.get('wait_time_s')} s，局部重规划 {s.get('replan_count')} 次。")
        if r2.get("goal_theta_rad") is not None:
            lines.append(f"- 终点朝北（世界坐标）：`{r2['goal_theta_rad']}` rad；地图来源：`{r2.get('map_source')}`。")
        if r2.get("arm_pickplace"):
            ap = r2["arm_pickplace"]
            lines += ["### R2 取放闭环（联调扩展）", ""]
            lines.append(
                f"- 动作链一致性：**{'PASS' if ap['consistent'] else 'FAIL'}**"
                f"（来源 `{ap['source']}`）：{ap['phases']} 相位 / {ap['events']} 事件 / "
                f"{ap['cargo_states']} 货箱状态 / {ap['waypoints']} 航点 / "
                f"{ap['layer_variants']} 层变体，{ap['duration_s']} s / {ap['frame_count']} 帧。")
            lines.append(
                f"- 状态切换门控：`{ap['gate_checks']}` → "
                f"**{'ALL PASS' if ap['gate_all_pass'] else 'FAIL'}**；"
                f"最小帧可达裕量 {ap['min_frame_reach_margin_mm']} mm，"
                f"IK/FK 最大误差 {ap['ik_fk_max_error_mm']} mm。")
            lines.append(f"- 边界：{ap['boundary']}。")
            lines.append("")
        lines += [f"- 范围：{r2['scope']}。", ""]
    lines += ["## 逐项核对", ""]
    for name, ok in checks.items():
        lines.append(f"- [{'x' if ok else ' '}] `{name}`: {'PASS' if ok else 'FAIL'}")
    lines += ["", "## 坐标换算说明", "", summary["coordinate_note"], "", "## 产物清单", ""]
    for name in files:
        lines.append(f"- `{name}`")
    lines += ["", "## 假设与边界", ""]
    for item in summary["assumptions"]:
        lines.append(f"- {item}")
    return "\n".join(lines) + "\n"


def save_report(result, evidence, out_dir):
    """写出统一报告的全部产物，返回相对路径列表。"""
    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    summary = build_summary(result, evidence)
    path_masks = evidence.get("path_masks", [])
    track_masks = evidence.get("track_masks", [])
    _write_csv(out / "path.csv", path_masks)
    _write_csv(out / "track.csv", track_masks)
    with (out / "state_log.csv").open("w", encoding="utf-8-sig", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=["time_s", "state", "next"])
        writer.writeheader()
        writer.writerows(result.get("logs", []))
    (out / "mission.json").write_text(
        json.dumps({k: v for k, v in result.items() if k != "summary"},
                   ensure_ascii=False, indent=2), encoding="utf-8")
    (out / "summary.json").write_text(
        json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8")
    _draw_route_map(result, evidence, out / "route_map.png")
    _draw_trajectory_image(result, evidence, summary, out / "trajectory.png")
    files = ["mission.json", "summary.json", "path.csv", "track.csv", "state_log.csv",
             "route_map.png", "trajectory.png", "report.md"]
    (out / "report.md").write_text(_render_markdown(summary, files), encoding="utf-8")
    return files
