"""C 控制模块：AGV-A03-R2 实机落地模型端到端验证入口（PyCharm 右键直接运行）。

使用 A 的官方世界坐标地图 config/a03_map_raw.json（经 D 的唯一换算入口
modules/d_a03_planning.load_world_map 读取），在 A03 主线接口与冻结参数基础上落实：
1. 低重心载货姿态门控（臂 STOW 收拢、双爪张开 380 mm、260×220×160 mm 货箱平放
   400×320 mm 前甲板货台、LiDAR 低于货台 70 mm 无遮挡）；
2. 臂后移 90 mm 布局净空核算与满载 33 kg / 0.30 m/s² 限幅；
3. 双相机读码分工（腕部 AGV-BIN-/RACK-、下视 LMK-，LiDAR 不计入相机）；
   8 点投递码已由 A 统一为 AGV-BIN-001..008，启用 D 的 expected_category="cargo" 类别门控；
4. A03 展开作业安全门控、移动行人动态避障与终点朝北（世界坐标 +π/2 rad）收敛；
5. 接入 A 的 R2 取放闭环动作链（9 相位 / 8.0 s / 81 帧 / 6 事件 / 4 货箱状态 /
   L1–L6 变体）：在 ARM_DEPLOY 阶段逐帧下发 J2/J3/J4 与夹爪开口、校核事件门控与
   180°/s 关节角速率，并复核 A 文档 §6 遗留的车体/货台几何避让风险。

输出证据与可视化：
- outputs/a03_r2_mission.json            任务结果 + 姿态门控 + 行人避障统计 + 取放闭环
- outputs/controller_a03_r2_result.png   R2 载货姿态与收敛曲线综合可视化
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
    from .contracts import cell_to_pose
    from .controller_a03 import (
        A03_SPEC, a03_avoidance_config, check_deploy_safety,
        track_result_to_mecanum,
    )
    from .controller_a03_r2 import (
        A03R2_SPEC, CargoStowState, arm_motion_timeline, camera_roles,
        check_cargo_stow, check_pickplace_gate, execute_pickplace, gripper_clearance,
        inflation_audit, layer_angle_table, layer_clearance_audit, layer_joint_angles,
        pickplace_audit, pickplace_cargo_states, pickplace_clearance_audit,
        pickplace_events, pickplace_phases, pickplace_plan, pickplace_timeline,
        pickplace_waypoints, r2_compare_table, r2_motion_guard, r2_params,
    )
    from .d_a03_planning import START, GOAL, load_world_map
    from .d_visual_gate import make_delivery_validator
    from .pedestrian_avoidance import Pedestrian
    from .controller_r2_perception import (
        LandmarkServo, R2Lidar, make_landmark_servo_callback,
        make_lidar_feedback_callback, perception_audit,
    )
    from .simulation import run_mission
    from .controller_visualization import render_a03_r2_result
except ImportError:  # PyCharm 直接右键运行时无父包，回退为绝对导入
    sys.path.insert(0, str(_FsPath(__file__).resolve().parent.parent))
    from modules.map_model import map_inflate
    from modules.astar import astar_plan
    from modules.contracts import cell_to_pose
    from modules.controller_a03 import (
        A03_SPEC, a03_avoidance_config, check_deploy_safety,
        track_result_to_mecanum,
    )
    from modules.controller_a03_r2 import (
        A03R2_SPEC, CargoStowState, arm_motion_timeline, camera_roles,
        check_cargo_stow, check_pickplace_gate, execute_pickplace, gripper_clearance,
        inflation_audit, layer_angle_table, layer_clearance_audit, layer_joint_angles,
        pickplace_audit, pickplace_cargo_states, pickplace_clearance_audit,
        pickplace_events, pickplace_phases, pickplace_plan, pickplace_timeline,
        pickplace_waypoints, r2_compare_table, r2_motion_guard, r2_params,
    )
    from modules.d_a03_planning import START, GOAL, load_world_map
    from modules.d_visual_gate import make_delivery_validator
    from modules.pedestrian_avoidance import Pedestrian
    from modules.controller_r2_perception import (
        LandmarkServo, R2Lidar, make_landmark_servo_callback,
        make_lidar_feedback_callback, perception_audit,
    )
    from modules.simulation import run_mission
    from modules.controller_visualization import render_a03_r2_result


def r2_default_pedestrians():
    """A03 主通道两名巡逻行人（世界坐标，与 A03 图像坐标 y 翻转后一致）。"""
    return [
        Pedestrian("P1", ((3, 10), (46, 10)), speed_mps=0.22, radius_m=0.12,
                   phase_s=16.0, mode="pingpong", yield_brake_only=True),
        Pedestrian("P2", ((3, 22), (46, 22)), speed_mps=0.18, radius_m=0.12,
                   phase_s=1.0, mode="pingpong"),
    ]


def run_a03_r2_mission(pedestrians=None, config=None, out_dir=None,
                       spec=A03R2_SPEC, draw=True):
    """运行 AGV-A03-R2 端到端任务，写出证据与可视化，返回 (result, metrics)。"""
    root = _FsPath(__file__).resolve().parent.parent
    out = _FsPath(out_dir) if out_dir else root / "outputs"
    out.mkdir(parents=True, exist_ok=True)
    params = r2_params(spec)
    grid, _ = load_world_map()  # 官方 A 地图，世界坐标（+y 向上）
    inflated = map_inflate(grid, spec.inflation_radius_cells)
    start, goal = START, GOAL
    qr = root / "data" / "qr_dataset" / "base.png"
    if not qr.is_file():
        raise FileNotFoundError(f"未找到标准二维码：{qr}")

    peds = pedestrians if pedestrians is not None else r2_default_pedestrians()
    cfg = config or a03_avoidance_config(A03_SPEC)
    deploy_checker = partial(check_deploy_safety, spec=A03_SPEC,
                             goal_theta_rad=spec.goal_theta_rad)

    # A03-R2 感知闭环：下视地标 LMK-* 位姿伺服 + 车头 LiDAR 前向扇区观测
    landmark_img = root / "data" / "qr_dataset_pose" / "frame_013_rotation_0.png"
    if not landmark_img.is_file():
        raise FileNotFoundError(f"未找到 R2 地标帧：{landmark_img}")
    servo = LandmarkServo()
    landmark_servo = make_landmark_servo_callback(str(landmark_img), servo=servo)
    lidar = R2Lidar()
    lidar_state = {"clear": True}

    def lidar_feedback(pose, ped_poses):
        frame = lidar.scan(grid, pose, ped_poses, inflated=inflated, res=spec.resolution_m)
        ok, reason, dist = lidar.clearance_gate(frame)
        lidar_state["clear"] = bool(ok)
        detail = {k: v for k, v in frame.items() if k != "obstacle_grid"}
        detail["min_distance_m"] = dist
        return ok, reason, detail

    def cargo_stow_checker(v_mps, accel_mps2):
        return check_cargo_stow(
            CargoStowState(speed_mps=v_mps, accel_mps2=accel_mps2,
                           lidar_clear=lidar_state["clear"]), spec)

    # ARM_DEPLOY 阶段按 A 的 81 帧逐帧下发关节角与夹爪开口，事件门控通过才放行 DROP
    pickplace_layer = (pickplace_plan().get("default_layer") or "L3").upper()

    def pickplace_executor(pose, last_cmd, ped_poses):
        return execute_pickplace(layer=pickplace_layer, spec=spec)

    # A 已将 8 个投递点 STN- 码统一为 AGV-BIN-001..008，启用 D 的 cargo 类别门控
    qr_content = "AGV-BIN-001"
    identify_validator = make_delivery_validator(qr_content, expected_category="cargo")
    result = run_mission(
        grid, start, goal, str(qr), params,
        goal_theta_rad=spec.goal_theta_rad,
        expected_payload=qr_content,
        pedestrians=peds, avoidance_config=cfg,
        arm_enabled=True, deploy_checker=deploy_checker,
        accel_limit_mps2=spec.design_accel_mps2,
        identify_validator=identify_validator,
        motion_validator=partial(r2_motion_guard, dt_s=spec.dt_s, spec=spec),
        cargo_stow_checker=cargo_stow_checker,
        pickplace_executor=pickplace_executor,
        landmark_servo=landmark_servo,
        lidar_feedback=lidar_feedback,
    )
    pp_audit = pickplace_audit(spec)
    result["a03_r2"] = {
        "goal_theta_rad": spec.goal_theta_rad,
        "map_source": "config/a03_map_raw.json（A 官方地图，经 d_a03_planning.load_world_map 翻转）",
        "model_source": "A_Cainiao_AGV/outputs/solidworks_r2/design_checks.json（A 已建模）",
        "motion_source": "A_Cainiao_AGV/outputs/solidworks_r2/r2_layer_angles.json（4.0 s / 41 帧 STOW↔展开）",
        "pickplace_source": "A_Cainiao_AGV/outputs/solidworks_r2/r2_pickplace_plan.json（8.0 s / 81 帧取放闭环）",
        "mechanical_source": "A_Cainiao_AGV/outputs/solidworks_r2/mechanical_check.json",
        "start_world": list(start), "goal_world": list(goal),
        "cargo_stow": result.get("cargo_stow_check"),
        "deploy_check": result.get("deploy_check"),
        "visual_check": result.get("visual_check"),
        "gripper_clearance": gripper_clearance(spec),
        "camera_roles": camera_roles(spec),
        "inflation_audit": inflation_audit(grid, spec, start=start, goal=goal),
        "arm_layer_table": layer_angle_table(),
        "arm_motion_timeline": arm_motion_timeline(spec),
        "arm_pickplace": {
            "audit": pp_audit,
            "phases": pickplace_phases(),
            "events": pickplace_events(),
            "cargo_state_machine": pickplace_cargo_states(),
            "waypoints": pickplace_waypoints(),
            "layer_variants": pickplace_plan().get("layer_variants", {}),
            "gate_checks": {
                action: check_pickplace_gate([prereq], action, spec)[0]
                for action, prereq in pp_audit["gate_prerequisites"].items()
            },
            "timeline_frame_count": len(pickplace_timeline(spec=spec)),
            "execution": result.get("pickplace_execution"),
            "clearance_audit": pickplace_clearance_audit(spec=spec),
            "layer_clearance_audit": layer_clearance_audit(spec=spec),
        },
        "qr_category_policy": "A 已将 8 点 STN- 统一为 AGV-BIN-001..008，R2 启用 expected_category='cargo'",
        "perception": perception_audit(servo.closed_loop_audit(), result.get("lidar_check")),
        "landmark_check": result.get("landmark_check"),
        "compare": [
            {"item": a, "a03_r": b, "a03_r2": c, "reason": d}
            for a, b, c, d in r2_compare_table(spec)
        ],
        "wheels_sample": [
            {"time_s": round(row["time_s"], 2),
             **{k: round(v, 4) for k, v in track_result_to_mecanum(
                 row["v_mps"], row["omega_radps"], A03_SPEC).items()}}
            for row in result["track"][::20]
        ],
    }
    (out / "a03_r2_mission.json").write_text(
        json.dumps(result, ensure_ascii=False, indent=2), encoding="utf-8")
    if result.get("avoidance", {}).get("steps"):
        with (out / "a03_r2_avoidance_log.csv").open("w", encoding="utf-8", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=list(result["avoidance"]["steps"][0]))
            writer.writeheader()
            writer.writerows(result["avoidance"]["steps"])

    metrics = None
    if draw:
        metrics = render_a03_r2_result(
            result, out / "controller_a03_r2_result.png",
            grid=grid, inflated=inflated, params=params,
            start=start, goal=goal, spec=spec, cfg=cfg,
        )
    return result, metrics


if __name__ == "__main__":
    """PyCharm 直接运行：A03-R2 载货姿态 + 展开门控 + 动态避障端到端验证。"""
    result, metrics = run_a03_r2_mission()
    stats = result["avoidance"]["stats"]
    stow = result["cargo_stow_check"]
    deploy = result["deploy_check"]
    last = result["track"][-1]
    goal_pose = cell_to_pose(GOAL, A03R2_SPEC.resolution_m)
    pos_err = math.hypot(last["x_m"] - goal_pose.x_m, last["y_m"] - goal_pose.y_m)
    head_err = math.degrees(abs((last["theta_rad"] - A03R2_SPEC.goal_theta_rad + math.pi)
                                % (2 * math.pi) - math.pi))
    print(f"任务终态={result['state']}  轨迹步数={len(result['track'])}  "
          f"耗时={stats['total_time_s']:.2f}s  碰撞={stats['total_collisions']}")
    print(f"最小行人距={stats['min_pedestrian_distance_m']} m  "
          f"安全停等={stats['wait_time_s']:.2f}s  局部重规划={stats['replan_count']} 次")
    perc = result["a03_r2"]["perception"]["landmark_closed_loop"]
    print(f"地标闭环：{perc['decode_ok']}/{perc['frames']} 解码，{perc['pose_valid']} 帧位姿有效，"
          f"伺服前/后最大位置误差 {perc['max_pos_err_m']} / {perc['max_pos_err_after_m']} m")
    print(f"LiDAR 扇区：{result['a03_r2']['perception']['lidar_scan']['ray_count']} 条射线，"
          f"净空={result['a03_r2']['perception']['lidar_scan']['lidar_clear']}，"
          f"最小障碍距={result['a03_r2']['perception']['lidar_scan']['min_obstacle_distance_m']} m")
    print(f"载货姿态门控：ok={stow['ok']}  {stow['reason']}")
    print(f"展开门控：safe={deploy['safe']}  {deploy['reason']}")
    print(f"终点位置误差={pos_err:.4f} m（≤0.10）  航向误差={head_err:.3f}°（≤5°）")
    if metrics:
        print(f"可视化：{metrics['image']}  判定={'PASS' if metrics['ok'] else 'FAIL'}")
    assert result["state"] == "DONE", "A03-R2 动态场景下未完成任务"
    assert stats["total_collisions"] == 0, "A03-R2 动态避障出现碰撞"
    assert stow["ok"], "A03-R2 载货姿态门控未通过"
    assert deploy["safe"], "A03-R2 展开作业安全门控未通过"
    assert result["landmark_check"]["ok"], "A03-R2 地标位姿闭环未通过"
    assert deploy["lidar_clear"], "A03-R2 LiDAR 净空门控未通过"
    assert perc["convergence_pass"], "A03-R2 地标伺服未收敛"
    pp_exec = result.get("pickplace_execution") or {}
    assert deploy.get("pickplace_ok") and pp_exec.get("executed_frames") == A03R2_SPEC.pickplace_frame_count, \
        "A03-R2 取放闭环逐帧执行或门控未通过"
    pp_clr = result["a03_r2"]["arm_pickplace"]["clearance_audit"]
    assert pp_clr["ok"], "A03-R2 取放轨迹穿透车体/货台实体"
    assert result["a03_r2"]["arm_pickplace"]["layer_clearance_audit"]["all_layers_clear"], \
        "A03-R2 存在层位取放轨迹未通过避让复核"
    assert pos_err <= 0.10 and head_err <= 5.0, "A03-R2 终点对接精度未达标"
