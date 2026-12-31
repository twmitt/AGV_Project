"""验证 A04 六组六层货架地图、A*、控制和二维码识别的完整任务。"""
import argparse
import json
import math
import random
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from modules.astar import astar_plan
from modules.contracts import cell_to_pose
from modules.d_a03_planning import GOAL, START, load_world_map
from modules.map_model import map_inflate
from modules.params import active_params
from modules.simulation import run_mission
from modules.vision_evaluation import standard_image


def evaluate(grid, inflated, start, goal, image, params):
    path = astar_plan(inflated, start, goal)
    result = run_mission(grid, start, goal, image, params)
    track = result["track"]
    position_error = heading_error = time_s = None
    collisions = sum(bool(row["collision"]) for row in track)
    if track:
        last = track[-1]
        target = cell_to_pose(goal, params["resolution_m"])
        position_error = math.hypot(last["x_m"] - target.x_m, last["y_m"] - target.y_m)
        heading_error = abs(math.degrees((last["theta_rad"] + math.pi) % (2*math.pi) - math.pi))
        time_s = last["time_s"]
    if path:
        passed = (result["state"] == "DONE" and position_error is not None
                  and position_error <= 0.10 and heading_error <= 5
                  and collisions == 0 and time_s <= 180)
    else:
        passed = result["state"] == "SAFE_STOP" and not track
    return {"goal": goal, "reachable": bool(path), "state": result["state"],
            "path_points": len(path), "position_error_m": position_error,
            "heading_error_deg": heading_error, "time_s": time_s,
            "collision_samples": collisions, "passed": bool(passed)}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--samples", type=int, default=30)
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--output", type=Path, default=ROOT / "outputs" / "integration_review.json")
    args = parser.parse_args()
    if args.samples < 1:
        parser.error("样本数必须为正")
    params = active_params()
    grid = load_world_map()[0]
    inflated = map_inflate(grid, params["inflation_radius_cells"])
    start, goal = START, GOAL
    image, _ = standard_image("AGV-BIN-001")
    formal = evaluate(grid, inflated, start, goal, image, params)
    points = [(x, y) for y, row in enumerate(inflated) for x, value in enumerate(row)
              if value == 0 and (x, y) != start]
    random.Random(args.seed).shuffle(points)
    samples = [evaluate(grid, inflated, start, p, image, params) for p in points[:args.samples]]
    blank = run_mission(grid, start, goal, np.zeros((300, 300, 3), dtype=np.uint8), params)
    blank_attempts = sum(row["state"] == "IDENTIFY" for row in blank["logs"])
    blank_passed = blank["state"] == "SAFE_STOP" and blank_attempts == params["qr_max_retries"]
    report = {"start": start, "goal": goal, "seed": args.seed, "formal": formal,
              "samples": samples, "blank_qr_state": blank["state"],
              "blank_qr_attempts": blank_attempts, "blank_qr_passed": blank_passed}
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
    print(f"formal={formal['state']}, samples={len(samples)}, "
          f"passed={sum(p['passed'] for p in samples)}, blank={blank['state']}")
    if not formal["passed"] or not blank_passed or not all(p["passed"] for p in samples):
        raise SystemExit(1)


if __name__ == "__main__":
    main()
