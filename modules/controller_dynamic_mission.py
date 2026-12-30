"""C 控制模块：AGV-A03-R2 动态避障 + LiDAR 扇区感知端到端入口（PyCharm 右键直接运行）。

只使用 A03-R2 最新落地小车数据与官方世界坐标地图，接入车头 LiDAR 前向扇区观测：
- outputs/dynamic_mission.json          任务结果 + 行人轨迹 + 避障与 LiDAR 观测统计
- outputs/dynamic_avoidance_log.csv     每拍避障动作、最小行人距离、停等时长
- outputs/controller_dynamic_avoidance.png  动态避障综合可视化
"""
import csv
import json
import sys
from pathlib import Path as _FsPath

try:
    from .controller_a03 import A03_SPEC, a03_avoidance_config
    from .controller_a03_r2 import A03R2_SPEC, r2_params
    from .controller_r2_perception import make_lidar_feedback_callback
    from .d_a03_planning import GOAL, START, load_world_map
    from .d_visual_gate import make_delivery_validator
    from .map_model import map_inflate
    from .simulation import run_mission
    from .controller_visualization import render_dynamic_avoidance
except ImportError:  # PyCharm 直接右键运行时无父包，回退为绝对导入
    sys.path.insert(0, str(_FsPath(__file__).resolve().parent.parent))
    from modules.controller_a03 import A03_SPEC, a03_avoidance_config
    from modules.controller_a03_r2 import A03R2_SPEC, r2_params
    from modules.controller_r2_perception import make_lidar_feedback_callback
    from modules.d_a03_planning import GOAL, START, load_world_map
    from modules.d_visual_gate import make_delivery_validator
    from modules.map_model import map_inflate
    from modules.simulation import run_mission
    from modules.controller_visualization import render_dynamic_avoidance


def run_dynamic_mission(pedestrians=None, config=None, out_dir=None, params=None):
    """运行 A03-R2 带移动行人与 LiDAR 观测的完整任务，写出证据与可视化。"""
    from modules.controller_a03_r2_mission import r2_default_pedestrians

    root = _FsPath(__file__).resolve().parent.parent
    out = _FsPath(out_dir) if out_dir else root / "outputs"
    out.mkdir(parents=True, exist_ok=True)
    spec = A03R2_SPEC
    params = params if params is not None else r2_params(spec)
    cfg = config or a03_avoidance_config(A03_SPEC)
    peds = pedestrians if pedestrians is not None else r2_default_pedestrians()
    grid, _ = load_world_map()
    inflated = map_inflate(grid, spec.inflation_radius_cells)
    qr = root / "data" / "qr_dataset" / "base.png"
    if not qr.is_file():
        raise FileNotFoundError(f"未找到标准二维码：{qr}")

    qr_content = "AGV-BIN-001"
    lidar_feedback = make_lidar_feedback_callback(
        grid, res=spec.resolution_m, inflated=inflated)
    result = run_mission(
        grid, START, GOAL, str(qr), params,
        goal_theta_rad=spec.goal_theta_rad,
        expected_payload=qr_content,
        identify_validator=make_delivery_validator(qr_content, expected_category="cargo"),
        pedestrians=peds, avoidance_config=cfg,
        lidar_feedback=lidar_feedback,
    )
    (out / "dynamic_mission.json").write_text(
        json.dumps(result, ensure_ascii=False, indent=2), encoding="utf-8")
    steps = result.get("avoidance", {}).get("steps", [])
    if steps:
        with (out / "dynamic_avoidance_log.csv").open("w", encoding="utf-8", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=list(steps[0]))
            writer.writeheader()
            writer.writerows(steps)
    metrics = render_dynamic_avoidance(result, out / "controller_dynamic_avoidance.png",
                                       grid=grid, inflated=inflated, params=params,
                                       start=START, goal=GOAL, config=cfg)
    return result, metrics


if __name__ == "__main__":
    """PyCharm 直接运行：A03-R2 动态避障与 LiDAR 扇区观测自检。"""
    result, metrics = run_dynamic_mission()
    stats = result["avoidance"]["stats"]
    print(f"任务终态={result['state']}  轨迹步数={len(result['track'])}  "
          f"总耗时={stats['total_time_s']:.2f}s")
    print(f"动态碰撞={stats['total_collisions']}（行人 {stats['pedestrian_collisions']} / "
          f"静态 {stats['static_collisions']}）  最小行人距={stats['min_pedestrian_distance_m']} m")
    print(f"安全停等={stats['wait_time_s']:.2f}s（{stats['wait_steps']} 拍）  "
          f"局部重规划={stats['replan_count']} 次  终点位置误差={metrics['position_error_m']:.4f} m")
    print(f"LiDAR 扇区={result['lidar_check']['ray_count']} 射线  "
          f"最小障碍距={result['lidar_check']['min_obstacle_distance_m']} m  "
          f"净空={result['lidar_check']['lidar_clear']}")
    print(f"证据：outputs/dynamic_mission.json、outputs/dynamic_avoidance_log.csv")
    print(f"可视化：{metrics['image']}  判定={'PASS' if metrics['ok'] else 'FAIL'}")
    assert result["state"] == "DONE", "动态场景下未完成任务"
    assert stats["total_collisions"] == 0, "动态避障出现碰撞"
    assert result["lidar_check"]["lidar_clear"], "LiDAR 净空门控未通过"
    assert metrics["position_error_m"] <= 0.10, "终点位置误差超过任务书指标"
    assert metrics["ok"], "动态避障综合判定未通过"
