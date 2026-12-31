"""C 控制模块：AGV-A04 端到端验证入口（PyCharm 右键直接运行）。

使用 A 的官方 50×40 世界坐标地图（config/a03_map_raw.json，经 D 的唯一换算入口
modules/d_a03_planning.load_world_map 读取），按 A04 升叉构型落实：
1. R=2 收拢包络覆盖（640×418 mm，半对角线 382.21 mm < 0.40 m，原地图可达）；
2. A04 六相位作业流：RAISE 升到扫码高度 -> IDENTIFY 校验目标码（success &&
   content==expected，沿用 D 的 expected_category="cargo" 类别门控）
   -> ALIGN 麦轮横移精对准叉槽（≤±3 mm）-> FORK 前伸 300 mm 定位
   -> RETRACT 收叉 -> LOWER 回落；
3. 行驶阶段收拢姿态门控、LiDAR 19 射线前向扇区净空、两名巡逻行人动态避障；
4. 如实边界：仅高位前伸定位，未完成放箱/取箱交接，无力学/防坠认证。

输出证据与可视化：
- outputs/a04_mission.json            任务结果 + 收拢姿态 + 避障统计 + A04 六相位审计
- outputs/a04_avoidance_log.csv       动态避障逐拍日志
- outputs/controller_a04_result.png   A04 综合可视化
"""
import csv
import json
import math
import sys
from pathlib import Path as _FsPath

try:
    from .contracts import cell_to_pose
    from .controller_a04 import (
        A04_PHASES, A04_SPEC, A04TaskController, a04_avoidance_config,
        a04_default_pedestrians, a04_params, inflation_audit,
    )
    from .d_a03_planning import GOAL, START, load_world_map
    from .d_visual_gate import make_delivery_validator
    from .map_model import map_inflate
    from .simulation import run_mission
    from .controller_visualization import render_a04_result
except ImportError:  # PyCharm 直接右键运行时无父包，回退为绝对导入
    sys.path.insert(0, str(_FsPath(__file__).resolve().parent.parent))
    from modules.contracts import cell_to_pose
    from modules.controller_a04 import (
        A04_PHASES, A04_SPEC, A04TaskController, a04_avoidance_config,
        a04_default_pedestrians, a04_params, inflation_audit,
    )
    from modules.d_a03_planning import GOAL, START, load_world_map
    from modules.d_visual_gate import make_delivery_validator
    from modules.map_model import map_inflate
    from modules.simulation import run_mission
    from modules.controller_visualization import render_a04_result


def run_a04_mission(pedestrians=None, config=None, out_dir=None,
                    layer="L6", expected_qr="AGV-BIN-001",
                    lateral_error_mm=42.0, spec=A04_SPEC, draw=True):
    """运行 AGV-A04 端到端任务，写出证据与可视化，返回 (result, metrics)。"""
    root = _FsPath(__file__).resolve().parent.parent
    out = _FsPath(out_dir) if out_dir else root / "outputs"
    out.mkdir(parents=True, exist_ok=True)
    params = a04_params(spec)
    grid, _ = load_world_map()  # 官方 A 地图，世界坐标（+y 向上）
    inflated = map_inflate(grid, spec.inflation_radius_cells)
    start, goal = START, GOAL
    qr = root / "data" / "qr_dataset" / "base.png"
    if not qr.is_file():
        raise FileNotFoundError(f"未找到标准二维码：{qr}")

    peds = pedestrians if pedestrians is not None else a04_default_pedestrians()
    cfg = config or a04_avoidance_config(spec)
    ctrl = A04TaskController(layer=layer, expected_qr=expected_qr,
                             lateral_error_mm=lateral_error_mm, spec=spec)
    identify_validator = make_delivery_validator(expected_qr, expected_category="cargo")

    result = run_mission(
        grid, start, goal, str(qr), params,
        goal_theta_rad=0.0,
        expected_payload=expected_qr,
        pedestrians=peds, avoidance_config=cfg,
        identify_validator=identify_validator,
        lidar_feedback=lambda pose, ped_poses: ctrl.lidar_feedback(
            grid, pose, ped_poses, inflated=inflated),
        cargo_stow_checker=ctrl.stow_checker,
        accel_limit_mps2=spec.design_accel_mps2,
        a04_enabled=True,
        a04_controller=ctrl,
    )
    result["a04_mission"] = {
        "goal_theta_rad": 0.0,
        "map_source": "config/a03_map_raw.json（A 官方地图，经 d_a03_planning.load_world_map 翻转）",
        "model_source": "A_Cainiao_AGV/parameters_tote.json（AGV-A04 缩比教学版）",
        "motion_source": "A_Cainiao_AGV/outputs/solidworks_tote/motion_report.json（41 帧 / 2 线性马达）",
        "start_world": list(start), "goal_world": list(goal),
        "cargo_stow": result.get("cargo_stow_check"),
        "deploy_check": result.get("deploy_check"),
        "visual_check": result.get("visual_check"),
        "inflation_audit": inflation_audit(grid, spec, start=start, goal=goal),
        "a04_execution": result.get("a04_execution"),
        "lidar_check": result.get("lidar_check"),
        "qr_category_policy": "success && content==expected_qr（expected_category='cargo'），错码重试 3 次 SAFE_STOP",
        "phases": list(A04_PHASES),
    }
    (out / "a04_mission.json").write_text(
        json.dumps(result, ensure_ascii=False, indent=2), encoding="utf-8")
    if result.get("avoidance", {}).get("steps"):
        with (out / "a04_avoidance_log.csv").open("w", encoding="utf-8", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=list(result["avoidance"]["steps"][0]))
            writer.writeheader()
            writer.writerows(result["avoidance"]["steps"])

    metrics = None
    if draw:
        metrics = render_a04_result(
            result, out / "controller_a04_result.png",
            grid=grid, inflated=inflated, params=params,
            start=start, goal=goal, spec=spec, cfg=cfg,
        )
    return result, metrics


if __name__ == "__main__":
    """PyCharm 直接运行：A04 收拢行驶 + 六相位作业 + 动态避障端到端验证。"""
    result, metrics = run_a04_mission()
    stats = result["avoidance"]["stats"]
    stow = result["cargo_stow_check"]
    lidar = result["lidar_check"]
    exec_audit = result["a04_execution"]
    last = result["track"][-1]
    goal_pose = cell_to_pose(GOAL, A04_SPEC.resolution_m)
    pos_err = math.hypot(last["x_m"] - goal_pose.x_m, last["y_m"] - goal_pose.y_m)
    head_err = math.degrees(abs((last["theta_rad"] + math.pi) % (2 * math.pi) - math.pi))
    print(f"任务终态={result['state']}  轨迹步数={len(result['track'])}  "
          f"耗时={stats['total_time_s']:.2f}s  碰撞={stats['total_collisions']}")
    print(f"最小行人距={stats['min_pedestrian_distance_m']} m  "
          f"安全停等={stats['wait_time_s']:.2f}s  局部重规划={stats['replan_count']} 次")
    print(f"收拢姿态门控：ok={stow['ok']}  {stow['reason']}")
    print(f"LiDAR 扇区：{lidar['ray_count']} 条射线 / FOV {lidar['fov_deg']}°，"
          f"净空={lidar['lidar_clear']}，最小障碍距={lidar['min_obstacle_distance_m']} m")
    print(f"A04 六相位：{exec_audit['all_gates_pass']}，"
          f"举升={exec_audit['target_lift_mm']:.0f} mm，"
          f"伸叉={exec_audit['fork_stroke_mm']:.0f} mm，"
          f"横移余差={exec_audit['lateral_residual_mm']} mm")
    print(f"终点位置误差={pos_err:.4f} m（≤0.10）  航向误差={head_err:.3f}°（≤5°）")
    if metrics:
        print(f"可视化：{metrics['image']}  判定={'PASS' if metrics['ok'] else 'FAIL'}")
    assert result["state"] == "DONE", "A04 动态场景下未完成任务"
    assert stats["total_collisions"] == 0, "A04 动态避障出现碰撞"
    assert stow["ok"], "A04 收拢行驶姿态门控未通过"
    assert lidar["lidar_clear"], "A04 LiDAR 净空门控未通过"
    assert exec_audit["all_gates_pass"], "A04 六相位作业门控未通过"
    assert pos_err <= 0.10 and head_err <= 5.0, "A04 终点对接精度未达标"
