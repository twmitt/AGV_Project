"""C 控制模块：AGV-A03 结构与机构改型端到端验证入口（PyCharm 右键直接运行）。

在 A 的 50×40 / 0.20 m/格 / R=2 场景口径、B 的冻结接口、D 的 A* 与二维码识别基础上，
落实 A 说明中点名由 C 承担的两项要求：
1. 四轮麦克纳姆全向底盘适配（轮距 0.35 m / 轴距 0.37 m）与满载 33 kg 加速度限幅
   0.30 m/s²（§5.2、§7.5）；
2. 折叠行驶 / 展开作业双包络安全门控：停稳且作业区前方无人才能展开关节臂，
   否则状态机进入 SAFE_STOP（§3.2、§4.4、§7.6）。
并保留移动行人动态避障（安全停等 + 局部重规划，行驶半径 0.40 m）。

输出证据与可视化：
- outputs/a03_mission.json                任务结果 + 行人轨迹 + 避障统计 + 展开门控结果
- outputs/controller_a03_result.png       A03 综合可视化（地图/行人/展开区/速度/状态机）
"""
import csv
import json
import math
import sys
from functools import partial
from pathlib import Path as _FsPath

try:
    from .map_model import map_inflate
    from .astar import astar_plan
    from .contracts import cell_to_pose, Pose
    from .controller_a03 import (
        A03_SPEC, A03_GOAL_THETA_RAD, a03_params, a03_validation_grid,
        a03_avoidance_config, a03_default_pedestrians, check_deploy_safety,
        track_result_to_mecanum,
    )
    from .simulation import run_mission
    from .controller_visualization import render_a03_result
except ImportError:  # PyCharm 直接右键运行时无父包，回退为绝对导入
    sys.path.insert(0, str(_FsPath(__file__).resolve().parent.parent))
    from modules.map_model import map_inflate
    from modules.astar import astar_plan
    from modules.contracts import cell_to_pose, Pose
    from modules.controller_a03 import (
        A03_SPEC, A03_GOAL_THETA_RAD, a03_params, a03_validation_grid,
        a03_avoidance_config, a03_default_pedestrians, check_deploy_safety,
        track_result_to_mecanum,
    )
    from modules.simulation import run_mission
    from modules.controller_visualization import render_a03_result


def run_a03_mission(pedestrians=None, config=None, out_dir=None,
                    spec=A03_SPEC, draw=True):
    """运行 AGV-A03 端到端任务，写出证据与可视化，返回 (result, metrics)。"""
    root = _FsPath(__file__).resolve().parent.parent
    out = _FsPath(out_dir) if out_dir else root / "outputs"
    out.mkdir(parents=True, exist_ok=True)
    params = a03_params(spec)
    grid = a03_validation_grid(spec)
    inflated = map_inflate(grid, spec.inflation_radius_cells)
    start, goal = spec.start_cell, spec.goal_cell
    qr = root / "data" / "qr_dataset" / "base.png"
    if not qr.is_file():
        raise FileNotFoundError(f"未找到标准二维码：{qr}")

    peds = pedestrians if pedestrians is not None else a03_default_pedestrians(spec)
    cfg = config or a03_avoidance_config(spec)
    checker = partial(check_deploy_safety, spec=spec, goal_theta_rad=A03_GOAL_THETA_RAD)
    result = run_mission(
        grid, start, goal, str(qr), params,
        goal_theta_rad=A03_GOAL_THETA_RAD,
        pedestrians=peds, avoidance_config=cfg,
        arm_enabled=True, deploy_checker=checker,
        accel_limit_mps2=spec.design_accel_mps2,
    )
    # 补记麦轮四轮轮速与 A03 结构口径，便于答辩核对
    result["a03"] = {
        "spec": {
            "resolution_m": spec.resolution_m,
            "inflation_radius_cells": spec.inflation_radius_cells,
            "design_radius_m": spec.design_radius_m,
            "folded_envelope_m": [spec.folded_length_m, spec.folded_width_m, spec.folded_height_m],
            "deploy_forward_ext_m": spec.deploy_forward_ext_m,
            "wheel_base_m": spec.wheel_base_m,
            "track_width_m": spec.track_width_m,
            "wheel_radius_m": spec.wheel_radius_m,
            "mass_full_kg": spec.mass_full_kg,
            "design_accel_mps2": spec.design_accel_mps2,
        },
        "wheels_sample": [
            {"time_s": round(row["time_s"], 2),
             **{k: round(v, 4) for k, v in track_result_to_mecanum(
                 row["v_mps"], row["omega_radps"], spec).items()}}
            for row in result["track"][::20]
        ],
    }
    (out / "a03_mission.json").write_text(
        json.dumps(result, ensure_ascii=False, indent=2), encoding="utf-8")
    if result.get("avoidance", {}).get("steps"):
        with (out / "a03_avoidance_log.csv").open("w", encoding="utf-8", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=list(result["avoidance"]["steps"][0]))
            writer.writeheader()
            writer.writerows(result["avoidance"]["steps"])

    metrics = None
    if draw:
        metrics = render_a03_result(
            result, out / "controller_a03_result.png",
            grid=grid, inflated=inflated, params=params,
            start=start, goal=goal, spec=spec, cfg=cfg,
        )
    return result, metrics


if __name__ == "__main__":
    """PyCharm 直接运行：A03 全向底盘 + 展开安全门控 + 动态避障端到端验证。"""
    result, metrics = run_a03_mission()
    stats = result["avoidance"]["stats"]
    deploy = result["deploy_check"]
    last = result["track"][-1]
    goal_pose = cell_to_pose(A03_SPEC.goal_cell, A03_SPEC.resolution_m)
    pos_err = math.hypot(last["x_m"] - goal_pose.x_m, last["y_m"] - goal_pose.y_m)
    head_err = math.degrees(abs((last["theta_rad"] - A03_GOAL_THETA_RAD + math.pi)
                                % (2 * math.pi) - math.pi))
    print(f"任务终态={result['state']}  轨迹步数={len(result['track'])}  "
          f"耗时={stats['total_time_s']:.2f}s  碰撞={stats['total_collisions']}")
    print(f"最小行人距={stats['min_pedestrian_distance_m']} m  "
          f"安全停等={stats['wait_time_s']:.2f}s  局部重规划={stats['replan_count']} 次")
    print(f"展开门控：safe={deploy['safe']}  {deploy['reason']}")
    print(f"终点位置误差={pos_err:.4f} m（≤0.10）  航向误差={head_err:.3f}°（≤5°）")
    if metrics:
        print(f"可视化：{metrics['image']}  判定={'PASS' if metrics['ok'] else 'FAIL'}")
    assert result["state"] == "DONE", "A03 动态场景下未完成任务"
    assert stats["total_collisions"] == 0, "A03 动态避障出现碰撞"
    assert deploy["safe"], "A03 展开作业安全门控未通过"
    assert pos_err <= 0.10 and head_err <= 5.0, "A03 终点对接精度未达标"
