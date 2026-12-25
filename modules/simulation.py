"""单次任务编排（C 负责）。A/C 完成各自接口后即可调用。

D4 接口冻结口径（见 docs/D4_接口冻结公示.md）：
- 状态流：START→PLAN→DRIVE→IDENTIFY→DROP→DONE，异常统一入 SAFE_STOP；
- 规划失败、碰撞/超时、二维码连续识别失败均触发 SAFE_STOP；
- 输出 mission.json 字段 state/path/track/logs，track.csv 与 state_log.csv 由 main.py 写出；
  PyCharm 直接运行本文件时也会自动写出这三份证据。
"""
import csv
import json
import math
import sys
from pathlib import Path as _FsPath

try:
    from .contracts import cell_to_pose, Velocity
    from .map_model import map_inflate
    from .astar import astar_plan
    from .controller import track_step, integrate_pose
    from .sensor_model import limit_velocity
    from .actuator import velocity_to_wheels
    from .state_machine import State, next_state
    from .vision import decode_qr
except ImportError:  # 在 PyCharm 中直接右键运行本文件时无父包，回退为绝对导入
    sys.path.insert(0, str(_FsPath(__file__).resolve().parent.parent))
    from modules.contracts import cell_to_pose, Velocity
    from modules.map_model import map_inflate
    from modules.astar import astar_plan
    from modules.controller import track_step, integrate_pose
    from modules.sensor_model import limit_velocity
    from modules.actuator import velocity_to_wheels
    from modules.state_machine import State, next_state
    from modules.vision import decode_qr


def run_mission(grid, start, goal, image, params, goal_theta_rad=0.0):
    """返回状态日志和轨迹。时间为仿真秒数，异常由调用者记录。"""
    res = params["resolution_m"]
    dt = params["dt_s"]
    if res <= 0 or dt <= 0:
        raise ValueError("分辨率与时间步长必须为正")
    pose = cell_to_pose(start, res)
    state = State.START
    path = []
    index = retries = 0
    elapsed = 0.0
    logs, track = [], []
    while state not in (State.DONE, State.SAFE_STOP):
        events = {}
        if state == State.PLAN:
            inflated = map_inflate(grid, params["inflation_radius_cells"])
            path = astar_plan(inflated, start, goal)
            events["path_found"] = bool(path)
        elif state == State.DRIVE:
            result = track_step(pose, path, index, res, dt,
                                params["max_linear_speed_mps"],
                                params["max_angular_speed_radps"], goal_theta_rad)
            index = result.waypoint_index
            events["arrived"] = result.arrived
            cmd = limit_velocity(result.velocity, params["max_linear_speed_mps"],
                                 params["max_angular_speed_radps"])
            if result.arrived:
                cmd = Velocity()
            left, right = velocity_to_wheels(cmd, params["wheel_base_m"])
            pose = integrate_pose(pose, cmd.v_mps, cmd.omega_radps, dt)
            x, y = int(pose.x_m // res), int(pose.y_m // res)
            collision = (x < 0 or y < 0 or y >= len(inflated)
                         or x >= len(inflated[0]) or inflated[y][x] != 0)
            events["timeout"] = collision or elapsed >= 180
            track.append({"time_s": elapsed, "x_m": pose.x_m, "y_m": pose.y_m,
                          "theta_rad": pose.theta_rad, "v_mps": cmd.v_mps,
                          "omega_radps": cmd.omega_radps, "left_mps": left,
                          "right_mps": right, "collision": collision})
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
    return {"state": state.value, "logs": logs, "track": track, "path": path}


def _write_evidence(result, out_dir):
    """把单次任务结果写为 mission.json / track.csv / state_log.csv。"""
    out_dir.mkdir(exist_ok=True)
    (out_dir / "mission.json").write_text(
        json.dumps(result, ensure_ascii=False, indent=2), encoding="utf-8")
    for filename, rows in (("track.csv", result["track"]),
                           ("state_log.csv", result["logs"])):
        if rows:
            with (out_dir / filename).open("w", encoding="utf-8", newline="") as f:
                writer = csv.DictWriter(f, fieldnames=rows[0].keys())
                writer.writeheader()
                writer.writerows(rows)


if __name__ == "__main__":
    """PyCharm 直接运行：用 A 的室内地图、B 的冻结参数、D 的标准二维码跑通端到端基线。"""
    import numpy as np
    from modules import station_map
    from modules.vision_evaluation import standard_image

    root = _FsPath(__file__).resolve().parent.parent
    params = json.loads((root / "parameters.json").read_text(encoding="utf-8-sig"))
    out = root / "outputs"
    grid = station_map.load_map()
    start, goal = station_map.start_goal()
    qr = root / "data" / "qr_dataset" / "base.png"
    if not qr.is_file():
        out.mkdir(exist_ok=True)
        qr = out / "campus_qr.png"
        img, _ = standard_image("AGV-BIN-001")
        cv2_ok = False
        try:
            import cv2
            cv2_ok = bool(cv2.imwrite(str(qr), img))
        except ImportError:
            cv2_ok = False
        if not cv2_ok:
            raise RuntimeError("未找到标准二维码图片，且无法生成 outputs/campus_qr.png")

    result = run_mission(grid, start, goal, str(qr), params)
    _write_evidence(result, out)
    track = result["track"]
    collisions = sum(bool(row["collision"]) for row in track)
    last = track[-1]
    target = cell_to_pose(goal, params["resolution_m"])
    pos_err = math.hypot(last["x_m"] - target.x_m, last["y_m"] - target.y_m)
    heading_err = math.degrees(abs((last["theta_rad"] + math.pi) % (2 * math.pi) - math.pi))
    print(f"状态={result['state']} 路径点={len(result['path'])} 轨迹步数={len(track)} "
          f"碰撞={collisions} 耗时={last['time_s']:.2f}s")
    print(f"位置误差={pos_err:.4f}m(≤0.10) 航向误差={heading_err:.3f}°(≤5)")
    print(f"证据已写出：{out / 'mission.json'}、{out / 'track.csv'}、{out / 'state_log.csv'}")

    # 控制结果可视化：与 run_mission 使用同一膨胀地图，自动输出中文仪表盘
    from modules.controller_visualization import render_dashboard
    dash = render_dashboard(result, out / "controller_result_dashboard.png",
                            grid=grid,
                            inflated=map_inflate(grid, params["inflation_radius_cells"]),
                            params=params, start=start, goal=goal)
    print(f"可视化已写出：{dash['image']}（对接精度={'PASS' if dash['pass'] else 'FAIL'}）")

    # 异常分支自检：空白二维码重试达上限后进入 SAFE_STOP
    blank = run_mission(grid, start, goal,
                        np.zeros((300, 300, 3), dtype=np.uint8), params)
    blank_attempts = sum(row["state"] == State.IDENTIFY for row in blank["logs"])
    print(f"异常分支：空白二维码 -> {blank['state']}，识别重试 {blank_attempts} 次")
    assert result["state"] == "DONE" and collisions == 0
    assert pos_err <= 0.10 and heading_err <= 5.0
    assert blank["state"] == "SAFE_STOP" and blank_attempts == params["qr_max_retries"]
