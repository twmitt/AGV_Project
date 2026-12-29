"""C 控制模块：移动行人动态避障端到端任务入口（PyCharm 右键直接运行）。

在 A 的 20×20 室内地图、B 的冻结差速参数、D 的 A* 与二维码识别基础上，
由 C 控制模块引入移动行人障碍物模型，执行「安全停等 + 局部重规划」，
保证动态避障零碰撞，并输出证据与中文高清可视化：
- outputs/dynamic_mission.json          任务结果 + 行人轨迹 + 避障事件与统计
- outputs/dynamic_avoidance_log.csv     每拍避障动作、最小行人距离、停等时长
- outputs/controller_dynamic_avoidance.png  动态避障综合可视化
"""
import csv
import json
import sys
from pathlib import Path as _FsPath

try:
    from . import station_map
    from .pedestrian_avoidance import AvoidanceConfig, default_pedestrians
    from .simulation import run_mission
    from .controller_visualization import render_dynamic_avoidance
except ImportError:  # PyCharm 直接右键运行时无父包，回退为绝对导入
    sys.path.insert(0, str(_FsPath(__file__).resolve().parent.parent))
    from modules import station_map
    from modules.pedestrian_avoidance import AvoidanceConfig, default_pedestrians
    from modules.simulation import run_mission
    from modules.controller_visualization import render_dynamic_avoidance


def run_dynamic_mission(pedestrians=None, config=None, out_dir=None, params=None):
    """运行带移动行人的完整任务，写出证据与可视化，返回结果与指标。"""
    root = _FsPath(__file__).resolve().parent.parent
    out = _FsPath(out_dir) if out_dir else root / "outputs"
    out.mkdir(parents=True, exist_ok=True)
    if params is None:
        params = json.loads((root / "config" / "station_params.json").read_text(encoding="utf-8-sig"))
    cfg = config or AvoidanceConfig()
    peds = pedestrians if pedestrians is not None else default_pedestrians()
    grid = station_map.load_map()
    inflated = station_map.inflate_map(params["inflation_radius_cells"])
    start, goal = station_map.start_goal()
    qr = root / "data" / "qr_dataset" / "base.png"
    if not qr.is_file():
        raise FileNotFoundError(f"未找到标准二维码：{qr}")

    result = run_mission(grid, start, goal, str(qr), params,
                         pedestrians=peds, avoidance_config=cfg)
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
                                       start=start, goal=goal, config=cfg)
    return result, metrics


if __name__ == "__main__":
    """PyCharm 直接运行：默认两名横穿行人，输出动态避障结果与可视化。"""
    result, metrics = run_dynamic_mission()
    stats = result["avoidance"]["stats"]
    print(f"任务终态={result['state']}  轨迹步数={len(result['track'])}  "
          f"总耗时={stats['total_time_s']:.2f}s")
    print(f"动态碰撞={stats['total_collisions']}（行人 {stats['pedestrian_collisions']} / "
          f"静态 {stats['static_collisions']}）  最小行人距={stats['min_pedestrian_distance_m']} m")
    print(f"安全停等={stats['wait_time_s']:.2f}s（{stats['wait_steps']} 拍）  "
          f"局部重规划={stats['replan_count']} 次  终点位置误差={metrics['position_error_m']:.4f} m")
    print(f"证据：outputs/dynamic_mission.json、outputs/dynamic_avoidance_log.csv")
    print(f"可视化：{metrics['image']}  判定={'PASS' if metrics['ok'] else 'FAIL'}")
    assert result["state"] == "DONE", "动态场景下未完成任务"
    assert stats["total_collisions"] == 0, "动态避障出现碰撞"
    assert metrics["position_error_m"] <= 0.10, "终点位置误差超过任务书指标"
    assert metrics["ok"], "动态避障综合判定未通过"
