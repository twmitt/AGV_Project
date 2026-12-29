"""把成员A的菜鸟驿站室内三维分层地图 + 8个多投递点巡回轨迹导出为前端 js/campus-data.js。

数据来源（均为仓库真实成果）：
- config/station_map.json / config/station_3d.json / config/station_params.json
- modules/station_map.py / modules/station_3d.py
- outputs/path.csv、outputs/track.csv、outputs/mission.json（单终点基线）
- outputs/delivery_mission.json、outputs/delivery_track.csv、outputs/delivery_waypoints.csv（多点分层巡回）

运行：python web/gen_campus_data.py
"""
import csv
import json
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]   # 仓库根目录，任意机器clone后可直接运行
sys.path.insert(0, str(REPO))

from modules import station_map as cm  # noqa: E402
from modules import station_3d as s3d  # noqa: E402

OUT = Path(__file__).resolve().parent / "js" / "campus-data.js"


def read_csv(path):
    with open(path, encoding="utf-8-sig", newline="") as f:
        return list(csv.DictReader(f))


def main():
    cfg = cm.load_config()
    params = cm.load_parameters()
    surf = cm.build_surface(cfg)
    raw = cm.load_map()
    inf = cm.inflate_map()
    delivery_mission = json.loads((REPO / "outputs" / "delivery_mission.json").read_text(encoding="utf-8-sig"))
    delivery_track_rows = read_csv(REPO / "outputs" / "delivery_track.csv")
    delivery_log_rows = read_csv(REPO / "outputs" / "delivery_state_log.csv")
    # 单段兼容视图由巡回首段派生，项目无需额外生成旧版根目录文件。
    path = delivery_mission["deliveries"][0]["path"]
    track_rows = [r for r in delivery_track_rows if int(r["segment"]) == 1 and r["phase"] == "DRIVE"]
    mission = {"state": delivery_mission["state"],
               "logs": [r for r in delivery_log_rows if int(r["segment"]) == 1]}
    track = [[float(r["time_s"]), float(r["x_m"]), float(r["y_m"]),
              float(r["theta_rad"]), float(r["v_mps"]), float(r["omega_radps"]),
              float(r["left_mps"]), float(r["right_mps"]),
              r["collision"].lower() == "true"] for r in track_rows]
    # 多点巡回帧：[time, x_m, y_m, theta, v, omega, left, right, segment, delivery_id, lift_z_m, phase]
    dtrack = [[float(r["time_s"]), float(r["x_m"]), float(r["y_m"]),
               float(r["theta_rad"]), float(r["v_mps"]), float(r["omega_radps"]),
               float(r["left_mps"]), float(r["right_mps"]), int(r["segment"]),
               r["delivery_id"], float(r["lift_z_m"]), r["phase"]]
              for r in delivery_track_rows]
    vertical = s3d.vertical_info()
    deliveries = []
    for d in delivery_mission["deliveries"]:
        deliveries.append({
            "id": d["id"], "shelf": d["shelf"], "layer": d["layer"], "z_m": d["z_m"],
            "dock_cell": d["dock_cell"], "shelf_cell": d["shelf_cell"],
            "qr": d["qr"], "path": d["path"], "pos_err_m": d["pos_err_m"],
            "heading_err_deg": d["heading_err_deg"], "drop_ok": d["drop_ok"],
        })

    data = {
        "cfg": {
            "size": cfg["size"],
            "resolution_m": params["resolution_m"],
            "inflation_radius_cells": params["inflation_radius_cells"],
            "wheel_base_m": params["wheel_base_m"],
            "max_linear_speed_mps": params["max_linear_speed_mps"],
            "max_angular_speed_radps": params["max_angular_speed_radps"],
            "dt_s": params["dt_s"],
            "start": cfg["start"],
            "goal": cfg["goal"],
            "start_label": cfg["start_label"],
            "goal_label": cfg["goal_label"],
            "scene": cfg["scene"],
            "room_rect": cfg["room_rect"],
            "features": cfg["features"],
            "ellipses": cfg.get("ellipses", []),
            "gates": cfg["gates"],
            "station_meta": cfg.get("station_meta", {}),
        },
        "surface": surf,
        "raw": raw,
        "inflated": inf,
        "path": path,
        "track": track,
        "mission_state": mission["state"],
        "logs": mission["logs"],
        "vertical": vertical,
        "deliveries": deliveries,
        "delivery_track": dtrack,
        "delivery_logs": delivery_log_rows,
        "delivery_summary": delivery_mission["summary"],
    }

    text = ("/* 自动导出自 D:/zuoye/agv_-project（成员A菜鸟驿站室内三维分层多点巡回投递）\n"
            " * 由 gen_campus_data.py 生成，勿手改。20x20 室内, 4层货架, 8个分层投递点, R=1, 轨迹 "
            + str(len(dtrack)) + " 帧 */\n"
            "window.CAMPUS_DATA = " + json.dumps(data, ensure_ascii=False, separators=(",", ":")) + ";\n")
    OUT.write_text(text, encoding="utf-8")
    print(f"已生成 {OUT}：{len(dtrack)} 帧多点巡回轨迹，{len(deliveries)} 个分层投递点，{len(text)} 字节")


if __name__ == "__main__":
    main()
