"""运行规划基线或完整任务。"""
import argparse
import csv
import importlib.util
import json
from pathlib import Path

from modules.astar import astar_plan
from modules.path_visualization import save_path_image
from modules.simulation import run_mission
from demo_astar import example_grid, START, GOAL


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--mission", action="store_true", help="运行完整任务")
    parser.add_argument("--image", help="任务二维码图片路径")
    parser.add_argument("--map", choices=("auto", "campus", "baseline"), default="auto",
                        help="auto 优先使用校园地图，baseline 使用基线地图")
    args = parser.parse_args()
    root = Path(__file__).resolve().parent
    params = json.loads((root / "parameters.json").read_text(encoding="utf-8-sig"))
    params["sensor_spec"] = json.loads(
        (root / params["sensor_spec_file"]).read_text(encoding="utf-8"))
    params["sensor_spec"]["virtual_laser"] = params["virtual_laser"]
    out = root / "outputs"
    out.mkdir(exist_ok=True)
    campus_available = importlib.util.find_spec("modules.campus_map") is not None
    use_campus = args.map == "campus" or (args.map == "auto" and campus_available)
    if use_campus and not campus_available:
        parser.error("校园地图尚未合入，请先合并 A 的地图模块")
    if use_campus:
        from modules import campus_map
        from modules.campus_visualization import save_campus_path_image
        grid = campus_map.load_map()
        start, goal = campus_map.start_goal()
        planning_grid = campus_map.inflate_map(params["inflation_radius_cells"])
    else:
        grid = planning_grid = example_grid()
        start, goal = START, GOAL
    if not args.mission:
        path = astar_plan(planning_grid, start, goal, out / "path.csv")
        if use_campus:
            save_campus_path_image(path, out / "astar_path.png")
        else:
            save_path_image(grid, path, start, goal, out / "astar_path.png",
                            resolution_m=params["resolution_m"])
        print(f"规划基线完成，路径点 {len(path)}，输出 {out / 'path.csv'}")
        return
    if not args.image:
        parser.error("--mission 需要 --image 图片路径")
    try:
        result = run_mission(grid, start, goal, args.image, params)
    except NotImplementedError as exc:
        parser.exit(2, f"模块尚未完成：{exc}\n")
    (out / "mission.json").write_text(json.dumps(result, ensure_ascii=False, indent=2),
                                      encoding="utf-8")
    for filename, rows in (("track.csv", result["track"]), ("state_log.csv", result["logs"])):
        if rows:
            with (out / filename).open("w", encoding="utf-8", newline="") as f:
                writer = csv.DictWriter(f, fieldnames=rows[0].keys())
                writer.writeheader()
                writer.writerows(rows)
    print(result["state"])


if __name__ == "__main__":
    main()
