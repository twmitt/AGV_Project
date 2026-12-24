"""把成员A的最终校园地图 + A*路径 + 真实仿真轨迹导出为前端可用的 js/campus-data.js。

数据来源（均为仓库 origin/main 的真实成果）：
- D:/zuoye/agv_-project/config/campus_map.json
- D:/zuoye/agv_-project/parameters.json
- modules/campus_map.py 的 build_surface / load_map / inflate_map
- outputs/path.csv、outputs/track.csv、outputs/mission.json

运行：python gen_campus_data.py
"""
import csv
import json
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]   # 仓库根目录，任意机器clone后可直接运行
sys.path.insert(0, str(REPO))

from modules import campus_map as cm  # noqa: E402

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
    path_rows = read_csv(REPO / "outputs" / "path.csv")
    track_rows = read_csv(REPO / "outputs" / "track.csv")
    mission = json.loads((REPO / "outputs" / "mission.json").read_text(encoding="utf-8-sig"))

    path = [[int(r["x"]), int(r["y"])] for r in path_rows]
    track = [[float(r["time_s"]), float(r["x_m"]), float(r["y_m"]),
              float(r["theta_rad"]), float(r["v_mps"]), float(r["omega_radps"]),
              float(r["left_mps"]), float(r["right_mps"]),
              r["collision"].lower() == "true"] for r in track_rows]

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
            "campus_rect": cfg["campus_rect"],
            "resident_rects": cfg["resident_rects"],
            "features": cfg["features"],
            "ellipses": cfg["ellipses"],
            "gates": cfg["gates"],
            "campus_meta": cfg.get("campus_meta", {}),
        },
        "surface": surf,
        "raw": raw,
        "inflated": inf,
        "path": path,
        "track": track,
        "mission_state": mission["state"],
        "logs": mission["logs"],
    }

    text = ("/* 自动导出自 D:/zuoye/agv_-project（成员A最终校园地图与真实仿真轨迹）\n"
            " * 由 gen_campus_data.py 生成，勿手改。30x30, R=1, A* 18点, 轨迹 "
            + str(len(track)) + " 帧 */\n"
            "window.CAMPUS_DATA = " + json.dumps(data, ensure_ascii=False, separators=(",", ":")) + ";\n")
    OUT.write_text(text, encoding="utf-8")
    print(f"已生成 {OUT}：{len(track)} 帧轨迹，{len(path)} 个A*路径点，{len(text)} 字节")


if __name__ == "__main__":
    main()
