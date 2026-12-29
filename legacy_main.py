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
    parser.add_argument("--delivery", help="分层投递点编号，例如 D03")
    parser.add_argument("--map", choices=("auto", "station", "baseline"), default="auto",
                        help="auto/station 使用菜鸟驿站室内地图；baseline 使用基线示例地图")
    args = parser.parse_args()
    root = Path(__file__).resolve().parent
    params = json.loads((root / "config" / "station_params.json").read_text(encoding="utf-8-sig"))
    params["sensor_spec"] = json.loads(
        (root / params["sensor_spec_file"]).read_text(encoding="utf-8"))
    params["sensor_spec"]["virtual_laser"] = params["virtual_laser"]
    out = root / "outputs"
    out.mkdir(exist_ok=True)
    station_available = importlib.util.find_spec("modules.station_map") is not None
    use_station = args.map == "station" or (args.map == "auto" and station_available)
    if use_station:
        from modules import station_map
        from modules.station_visualization import save_station_path_image
        grid = station_map.load_map()
        start, goal = station_map.start_goal()
        planning_grid = station_map.inflate_map(params["inflation_radius_cells"])
        delivery = None
        if args.delivery:
            from modules.station_3d import delivery_points
            delivery = next((p for p in delivery_points() if p['id'] == args.delivery), None)
            if delivery is None:
                parser.error('未知投递点编号')
            goal = delivery['dock_cell']
    else:
        if args.delivery:
            parser.error('--delivery 需要驿站地图')
        delivery = None
        grid = planning_grid = example_grid()
        start, goal = START, GOAL
    if not args.mission:
        path = astar_plan(planning_grid, start, goal, out / "path.csv")
        if use_station:
            save_station_path_image(path, out / "astar_path.png")
        else:
            save_path_image(grid, path, start, goal, out / "astar_path.png",
                            resolution_m=params["resolution_m"])
        print(f"规划基线完成，路径点 {len(path)}，输出 {out / 'path.csv'}")
        return
    if not args.image and not delivery:
        parser.error("--mission 需要 --image 图片路径")
    image = args.image
    if not image and delivery:
        from modules.vision_evaluation import standard_image
        image, _ = standard_image(delivery['qr'])
    try:
        result = run_mission(grid, start, goal, image, params,
                             goal_theta_rad=delivery['goal_theta_rad'] if delivery else 0.0,
                             expected_payload=delivery['qr'] if delivery else None)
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
