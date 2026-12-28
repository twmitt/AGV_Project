"""菜鸟驿站室内三维分层货架 · 多点巡回投递端到端仿真（成员 A 场景编排）。

复用全组冻结链路（C 的 run_mission → map_inflate / astar_plan / track_step /
decode_qr / 状态机），按 config/station_3d.json 的 8 个分层投递点依次巡回：
  起点(入库分拣口) → D01 → D02 → ... → D08
每段到位后执行「二维码识别 → 举升到该层 z_m → 投放 → 复位」，
举升为纯软件仿真的高度维调度抽象（任务书不安排实体机械臂）。

输出（outputs/）：
  delivery_mission.json / delivery_track.csv /
  delivery_state_log.csv / delivery_waypoints.csv / qr_delivery/*.png

运行：PYTHONPATH=_deps python tools/run_delivery_mission.py
"""
import csv
import json
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "_deps"))

from modules import station_map as sm       # noqa: E402  2D 室内地图（冻结接口）
from modules import station_3d as s3d       # noqa: E402  三维分层与投递点
from modules.simulation import run_mission  # noqa: E402  C 的端到端状态机
from modules.contracts import cell_to_pose, Pose  # noqa: E402
from modules.vision_evaluation import standard_image  # noqa: E402  B 的标准二维码
from modules.vision import decode_qr        # noqa: E402  冻结识别接口

OUT = ROOT / "outputs"
QR_DIR = OUT / "qr_delivery"


def _write_csv(path, rows):
    if not rows:
        return
    with path.open("w", encoding="utf-8", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)


def _lift_frames(t0, x_m, y_m, theta_rad, z_m, v, drop_dwell_s, delivery_id, segment):
    """生成一次分层投放的举升/停留/复位事件帧（时间按 lift_speed_mps 物理折算）。"""
    t_up = z_m / v["lift_speed_mps"]
    t_down = t_up
    steps = [0.0, 0.25, 0.50, 0.75, 1.0]  # 上升比例
    frames = []
    t = t0
    for s in steps:
        frames.append({
            "time_s": round(t, 4), "x_m": x_m, "y_m": y_m, "theta_rad": theta_rad,
            "v_mps": 0.0, "omega_radps": 0.0, "left_mps": 0.0, "right_mps": 0.0,
            "collision": False, "segment": segment, "delivery_id": delivery_id,
            "lift_z_m": round(z_m * s, 4), "phase": "LIFT" if s > 0 else "IDENTIFY",
        })
        t += t_up / 4
    frames.append({
        "time_s": round(t, 4), "x_m": x_m, "y_m": y_m, "theta_rad": theta_rad,
        "v_mps": 0.0, "omega_radps": 0.0, "left_mps": 0.0, "right_mps": 0.0,
        "collision": False, "segment": segment, "delivery_id": delivery_id,
        "lift_z_m": round(z_m, 4), "phase": "DROP",
    })
    t += drop_dwell_s
    for s in (0.75, 0.50, 0.25, 0.0):
        frames.append({
            "time_s": round(t, 4), "x_m": x_m, "y_m": y_m, "theta_rad": theta_rad,
            "v_mps": 0.0, "omega_radps": 0.0, "left_mps": 0.0, "right_mps": 0.0,
            "collision": False, "segment": segment, "delivery_id": delivery_id,
            "lift_z_m": round(z_m * s, 4), "phase": "RETRACT" if s > 0 else "DONE",
        })
        t += t_down / 4
    return frames, round(t_up + drop_dwell_s + t_down, 4)


def main():
    import cv2
    import numpy as np

    OUT.mkdir(exist_ok=True)
    QR_DIR.mkdir(exist_ok=True)
    cfg = sm.load_config()
    params = sm.load_parameters()
    v = s3d.vertical_info()
    grid = sm.load_map()
    res = params["resolution_m"]
    check = s3d.check_all()
    if not check["all_pass"]:
        raise RuntimeError("三维投递点自检未通过，终止仿真")

    points = s3d.delivery_points()
    start = tuple(cfg["start"])
    cur = start
    cur_pose = None
    offset_t = 0.0
    all_track, all_logs, waypoints, deliveries = [], [], [], []
    total_collision = 0

    for idx, p in enumerate(points, start=1):
        # 为本投递点生成独立二维码（B 的 standard_image），落盘留证
        img, _ = standard_image(p["qr"])
        qr_path = QR_DIR / f"{p['id']}_{p['qr']}.png"
        cv2.imwrite(str(qr_path), img)
        qr_check = decode_qr(str(qr_path))

        result = run_mission(grid, cur, p["dock_cell"], str(qr_path), params,
                             goal_theta_rad=p["goal_theta_rad"], expected_payload=p["qr"],
                             start_pose=cur_pose)
        seg_track = result["track"]
        seg_logs = result["logs"]
        collisions = sum(bool(r["collision"]) for r in seg_track)
        total_collision += collisions
        if result["state"] != "DONE" or collisions:
            raise RuntimeError(f"段 {idx} {p['id']} 未成功: state={result['state']} collision={collisions}")

        drive_t = seg_track[-1]["time_s"] if seg_track else 0.0
        for r in seg_track:
            row = dict(r)
            row["time_s"] = round(offset_t + r["time_s"], 4)
            row.update(segment=idx, delivery_id=p["id"], lift_z_m=0.0, phase="DRIVE")
            all_track.append(row)
        for r in seg_logs:
            row = dict(r)
            row["time_s"] = round(offset_t + r["time_s"], 4)
            row.update(segment=idx, delivery_id=p["id"])
            all_logs.append(row)
        offset_t += drive_t

        # 到位精度校验（任务书：≤±0.10 m，≤±5°）
        last = seg_track[-1]
        target = cell_to_pose(p["dock_cell"], res, p["goal_theta_rad"])
        pos_err = math.hypot(last["x_m"] - target.x_m, last["y_m"] - target.y_m)
        heading_err = math.degrees(abs((last["theta_rad"] - target.theta_rad + math.pi)
                                       % (2 * math.pi) - math.pi))
        # 举升投递事件帧
        lift_frames, lift_time = _lift_frames(
            offset_t, last["x_m"], last["y_m"], last["theta_rad"],
            p["z_m"], v, v["drop_dwell_s"], p["id"], idx)
        all_track.extend(lift_frames)
        all_logs.append({"time_s": round(offset_t, 4), "state": "DROP",
                         "next": "DONE", "segment": idx, "delivery_id": p["id"]})
        offset_t += lift_time

        pth = result["path"]
        waypoints.append({
            "seq": idx, "id": p["id"], "shelf": p["shelf"], "layer": p["layer"],
            "z_m": p["z_m"], "dock_x": p["dock_cell"][0], "dock_y": p["dock_cell"][1],
            "shelf_x": p["shelf_cell"][0], "shelf_y": p["shelf_cell"][1],
            "face": p["face"], "qr": p["qr"], "goal_theta_rad": round(p["goal_theta_rad"], 4),
            "path_steps": len(pth) - 1, "path_len_m": round((len(pth) - 1) * res, 2),
            "pos_err_m": round(pos_err, 4), "heading_err_deg": round(heading_err, 3),
            "collision": collisions,
            "qr_ok": bool(qr_check["success"] and qr_check["content"] == p["qr"]),
            "lift_time_s": lift_time, "segment_time_s": round(drive_t + lift_time, 4),
        })
        deliveries.append({
            "id": p["id"], "shelf": p["shelf"], "layer": p["layer"], "z_m": p["z_m"],
            "dock_cell": list(p["dock_cell"]), "shelf_cell": list(p["shelf_cell"]),
            "qr": p["qr"], "qr_content_decoded": qr_check["content"],
            "path": [[int(x), int(y)] for x, y in pth],
            "pos_err_m": round(pos_err, 4), "heading_err_deg": round(heading_err, 3),
            "collision": collisions, "drop_ok": True,
            "lift_time_s": lift_time,
        })
        cur = p["dock_cell"]
        cur_pose = Pose(last["x_m"], last["y_m"], last["theta_rad"])
        print(f"{p['id']} {p['shelf']} L{p['layer']} z={p['z_m']:.2f}m "
              f"停靠{p['dock_cell']} 格口{p['shelf_cell']} A*{len(pth)-1}步 "
              f"误差{pos_err:.4f}m/{heading_err:.2f}° 碰撞{collisions}")

    summary = {
        "delivery_count": len(deliveries),
        "success_count": sum(1 for w in waypoints
                             if w["pos_err_m"] <= 0.10 and w["heading_err_deg"] <= 5.0
                             and w["qr_ok"] and not w["collision"]),
        "total_collision": total_collision,
        "total_path_steps": sum(w["path_steps"] for w in waypoints),
        "total_path_len_m": round(sum(w["path_len_m"] for w in waypoints), 2),
        "total_time_s": round(offset_t, 4),
        "max_pos_err_m": round(max(w["pos_err_m"] for w in waypoints), 4),
        "max_heading_err_deg": round(max(w["heading_err_deg"] for w in waypoints), 3),
        "layers": v["layers"],
        "layer_distribution": check["layer_distribution"],
    }
    mission = {
        "state": "DONE" if summary["success_count"] == len(deliveries) else "SAFE_STOP",
        "scene": "菜鸟驿站室内三维分层多点巡回投递",
        "start": list(start), "vertical": v,
        "summary": summary, "deliveries": deliveries, "track": all_track, "logs": all_logs,
    }
    (OUT / "delivery_mission.json").write_text(
        json.dumps(mission, ensure_ascii=False, indent=2), encoding="utf-8")
    _write_csv(OUT / "delivery_track.csv", all_track)
    _write_csv(OUT / "delivery_state_log.csv", all_logs)
    _write_csv(OUT / "delivery_waypoints.csv", waypoints)
    print("--- 汇总 ---")
    print(json.dumps(summary, ensure_ascii=False, indent=2))
    print("证据：delivery_mission.json / delivery_track.csv / delivery_state_log.csv / delivery_waypoints.csv")


if __name__ == "__main__":
    main()
