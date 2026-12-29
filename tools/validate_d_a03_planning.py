"""验证 A03 折叠行驶地图。运行 python tools/validate_d_a03_planning.py。"""
import csv
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from modules.d_a03_planning import START, GOAL, plan_a03
from modules.path_visualization import save_path_image


def main():
    out = ROOT / "outputs" / "d_a03_planning"
    out.mkdir(parents=True, exist_ok=True)
    plan = plan_a03()
    path = plan["path"]
    with (out / "path_mask.csv").open("w", newline="", encoding="utf-8-sig") as f:
        writer = csv.writer(f)
        writer.writerow(["step", "x", "y", "mask"])
        writer.writerows((i, x, y, plan["inflated"][y][x])
                         for i, (x, y) in enumerate(path))
    sweep = []
    for radius in (0.2, 0.4, 0.6, 0.8):
        p = plan_a03(radius_m=radius)
        sweep.append({"radius_m": p["radius_m"], "radius_cells": p["radius_cells"],
                      "passable_cells": sum(v == 0 for row in p["inflated"] for v in row),
                      "bfs_steps": p["bfs_steps"], "astar_steps": p["steps"]})
    summary = {"source": "A03 PDF §4 / config/a03_map_raw.json",
               "coordinate": "世界坐标（左下原点、+y 向上），与 contracts.cell_to_pose 一致",
               "start_world": list(START), "goal_world": list(GOAL),
               "resolution_m": plan["resolution_m"],
               "radius_m": plan["radius_m"], "radius_cells": plan["radius_cells"],
               "astar_steps": plan["steps"], "bfs_steps": plan["bfs_steps"],
               "optimal_match": plan["optimal_match"], "analysis": plan["analysis"],
               "search": plan["search"], "radius_sweep": sweep,
               "scope": "折叠行驶的静态栅格规划，未验证机械臂展开、视觉闭环或实车动力学。"}
    (out / "summary.json").write_text(json.dumps(summary, ensure_ascii=False, indent=2),
                                      encoding="utf-8")
    # grid/path 均为世界坐标，出图时按 +y 向上翻转行（y_down=False）。
    save_path_image(plan["grid"], path, START, GOAL, out / "path.png",
                    inflated=plan["inflated"], resolution_m=plan["resolution_m"], y_down=False)
    print(json.dumps(summary, ensure_ascii=False, indent=2))
    return 0 if plan["analysis"]["valid"] and plan["optimal_match"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
