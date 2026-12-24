"""成员A：30x30 雁塔校区地图的全链路仿真基线（不改动 B/C/D 负责文件）。

背景：modules/controller.py（C 负责）的 track_step 仍是 NotImplementedError 桩，
直接调用 main.py --mission 会中断。本工具自带一个「参考路点跟踪器」，
与 run_mission 同构地复用 B 的限幅/轮速/虚拟激光、C 的状态机与运动学、
D 的二维码识别，用于提前验证校园地图与 A* 路径在全链路中的可行性，
并给 C 提供可对照的轨迹基线；C 完成后可用 --full 切换到正式 run_mission。

用法：
    python tools/run_campus_mission.py            # A 参考跟踪器基线
    python tools/run_campus_mission.py --full     # 调用正式 run_mission（需 C 已实现）
    python tools/run_campus_mission.py --image path/to/qr.png
"""
import argparse
import csv
import json
import math
from pathlib import Path

import cv2
import numpy as np

from modules import campus_map as cm
from modules.actuator import limit_velocity, velocity_to_wheels
from modules.astar import astar_plan
from modules.contracts import Velocity, cell_to_pose
from modules.kinematics import integrate_pose
from modules.map_model import map_inflate
from modules.sensor_model import detect_obstacles
from modules.simulation import run_mission
from modules.state_machine import State, next_state
from modules.vision import decode_qr
from modules.vision_evaluation import standard_image

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "outputs"

COLORS = {
    "FREE": (232, 245, 233),
    "OBSTACLE": (88, 88, 88),
    "INFLATED": (247, 202, 201),
    "START": (54, 110, 226),
    "GOAL": (46, 178, 74),
    "PATH": (255, 165, 0),
    "TRACK": (210, 40, 180),
}


def load_params():
    params = json.loads((ROOT / "parameters.json").read_text(encoding="utf-8-sig"))
    params["sensor_spec"] = json.loads(
        (ROOT / params["sensor_spec_file"]).read_text(encoding="utf-8"))
    params["sensor_spec"]["virtual_laser"] = params["virtual_laser"]
    return params


def reference_track_step(pose, path, index, res, dt, max_v, max_omega,
                         goal_theta_rad=0.0):
    """A 侧参考路点跟踪器：仅用于基线验证，不覆盖 C 的 controller.py。"""
    if not path:
        return {"velocity": Velocity(), "waypoint_index": 0, "arrived": False}
    idx = min(index, len(path) - 1)
    tx, ty = path[idx]
    dx, dy = (tx + 0.5) * res - pose.x_m, (ty + 0.5) * res - pose.y_m
    dist = math.hypot(dx, dy)
    arrived = idx == len(path) - 1 and dist <= 0.35 * res
    if arrived:
        return {"velocity": Velocity(), "waypoint_index": idx, "arrived": True}

    alpha = (math.atan2(dy, dx) - pose.theta_rad + math.pi) % (2 * math.pi) - math.pi
    omega = max(-max_omega, min(max_omega, 2.0 * alpha))
    # 转向优先：航向偏差超过 20° 时原地转向，避免 1.0 rad/s 限角速度下斜切进膨胀带
    if abs(alpha) > 0.35:
        return {"velocity": Velocity(0.0, omega),
                "waypoint_index": idx, "arrived": False}
    v = min(max_v * max(0.5, math.cos(alpha)), dist / dt * 0.85)
    if dist <= 0.35 * res and idx < len(path) - 1:
        idx += 1
        v = 0.0  # 到达格中心后先对准下一段，再前进
    return {"velocity": Velocity(v, omega), "waypoint_index": idx, "arrived": False}


def run_campus_baseline(grid, start, goal, image, params):
    """与 modules/simulation.run_mission 同构，只把跟踪器换为参考实现。"""
    res, dt = params["resolution_m"], params["dt_s"]
    inflated = map_inflate(grid, params["inflation_radius_cells"])
    pose = cell_to_pose(start, res)
    state = State.START
    path, index, retries, elapsed = [], 0, 0, 0.0
    logs, track, laser_danger_steps = [], [], 0
    while state not in (State.DONE, State.SAFE_STOP):
        events = {}
        if state == State.PLAN:
            path = astar_plan(inflated, start, goal)
            events["path_found"] = bool(path)
        elif state == State.DRIVE:
            r = reference_track_step(pose, path, index, res, dt,
                                     params["max_linear_speed_mps"],
                                     params["max_angular_speed_radps"])
            index = r["waypoint_index"]
            events["arrived"] = r["arrived"]
            cmd = limit_velocity(r["velocity"], params["max_linear_speed_mps"],
                                 params["max_angular_speed_radps"])
            if r["arrived"]:
                cmd = Velocity()
            left, right = velocity_to_wheels(cmd, params["wheel_base_m"])
            pose = integrate_pose(pose, cmd.v_mps, cmd.omega_radps, dt)
            x, y = int(pose.x_m // res), int(pose.y_m // res)
            collision = (x < 0 or y < 0 or y >= len(inflated)
                         or x >= len(inflated[0]) or inflated[y][x] != 0)
            laser = detect_obstacles(grid, pose, pose.theta_rad,
                                     params["virtual_laser"]["max_range_m"], res)
            if laser["danger"]:
                laser_danger_steps += 1
            events["timeout"] = collision or elapsed >= 180
            track.append({"time_s": elapsed, "x_m": pose.x_m, "y_m": pose.y_m,
                          "theta_rad": pose.theta_rad, "v_mps": cmd.v_mps,
                          "omega_radps": cmd.omega_radps, "left_mps": left,
                          "right_mps": right, "collision": collision,
                          "laser_min_dist_m": laser["min_dist_m"],
                          "laser_danger": laser["danger"]})
            elapsed += dt
        elif state == State.IDENTIFY:
            qr = decode_qr(image)
            if not qr["success"]:
                retries += 1
            events.update(qr_success=qr["success"], retries=retries,
                          max_retries=params["qr_max_retries"])
        nxt = next_state(state, **events)
        logs.append({"time_s": elapsed, "state": state.value, "next": nxt.value})
        state = nxt
    return {"state": state.value, "logs": logs, "track": track, "path": path,
            "elapsed_s": elapsed, "laser_danger_steps": laser_danger_steps}


def draw_track(raw_grid, inflated, path, track, start, goal, out_png):
    """把 A* 规划路径与闭环实际轨迹叠加到膨胀地图上。"""
    n = len(raw_grid)
    cell, margin = 20, 26
    size = margin * 2 + n * cell
    img = np.full((size, size, 3), 255, np.uint8)
    for y in range(n):
        for x in range(n):
            color = (COLORS["OBSTACLE"] if raw_grid[y][x]
                     else COLORS["INFLATED"] if inflated[y][x]
                     else COLORS["FREE"])
            p0 = (margin + x * cell, margin + y * cell)
            cv2.rectangle(img, p0, (p0[0] + cell - 1, p0[1] + cell - 1), color, -1)
    for i in range(n + 1):
        cv2.line(img, (margin, margin + i * cell),
                 (margin + n * cell, margin + i * cell), (215, 215, 215), 1)
        cv2.line(img, (margin + i * cell, margin),
                 (margin + i * cell, margin + n * cell), (215, 215, 215), 1)

    def center(pt):
        return (margin + int(pt[0] * cell + cell / 2),
                margin + int(pt[1] * cell + cell / 2))

    if len(path) > 1:
        pts = np.array([center(p) for p in path], np.int32)
        cv2.polylines(img, [pts], False, COLORS["PATH"], 2, cv2.LINE_AA)
    if track:
        res = 0.10
        pts = np.array([(margin + int(row["x_m"] / res * cell),
                         margin + int(row["y_m"] / res * cell))
                        for row in track], np.int32)
        cv2.polylines(img, [pts], False, COLORS["TRACK"], 2, cv2.LINE_AA)
    for pt, color in ((start, COLORS["START"]), (goal, COLORS["GOAL"])):
        x, y = pt
        cv2.rectangle(img, (margin + x * cell + 2, margin + y * cell + 2),
                      (margin + (x + 1) * cell - 3, margin + (y + 1) * cell - 3),
                      color, -1)
    cv2.putText(img, "campus_mission: blue=start(10,28) green=goal(17,18) "
                     "orange=A* path magenta=actual track",
                (margin, 16), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (30, 30, 30), 1)
    cv2.imwrite(str(out_png), img)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--full", action="store_true",
                        help="调用正式 run_mission（需 C 的 track_step 已实现）")
    parser.add_argument("--image", help="终点二维码图片；缺省用模块内标准二维码图")
    args = parser.parse_args()

    OUT.mkdir(exist_ok=True)
    params = load_params()
    grid = cm.load_map()
    start, goal = cm.start_goal()

    if args.image:
        image = args.image
    else:
        base, _ = standard_image()
        image = OUT / "campus_qr.png"
        cv2.imwrite(str(image), base)

    if args.full:
        result = run_mission(grid, start, goal, image, params)
        driver = "official_run_mission"
    else:
        result = run_campus_baseline(grid, start, goal, image, params)
        driver = "member_A_reference_tracker"

    result["driver"] = driver
    result["start"] = list(start)
    result["goal"] = list(goal)
    result["map_size"] = len(grid)
    result["collision_count"] = sum(1 for row in result["track"] if row["collision"])
    result["track_points"] = len(result["track"])
    result["log_steps"] = len(result["logs"])
    (OUT / "campus_mission.json").write_text(
        json.dumps(result, ensure_ascii=False, indent=2), encoding="utf-8")

    for filename, rows in (("campus_track.csv", result["track"]),
                           ("campus_state_log.csv", result["logs"])):
        if rows:
            with (OUT / filename).open("w", encoding="utf-8", newline="") as f:
                writer = csv.DictWriter(f, fieldnames=rows[0].keys())
                writer.writeheader()
                writer.writerows(rows)

    draw_track(grid, cm.inflate_map(), result["path"], result["track"], start, goal,
               OUT / "campus_mission_path.png")
    extra = "" if "elapsed_s" not in result else " elapsed=%.2fs danger=%d" % (
        result["elapsed_s"], result["laser_danger_steps"])
    print("driver=%s state=%s path=%d track=%d collision=%d logs=%s%s"
          % (driver, result["state"], len(result["path"]), result["track_points"],
             result["collision_count"], result["log_steps"], extra))
    print("start=%s goal=%s" % (start, goal))
    if result["state"] != "DONE":
        print("注意：未到达 DONE，见 outputs/campus_state_log.csv")


if __name__ == "__main__":
    main()
