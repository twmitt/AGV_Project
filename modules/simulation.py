"""单次任务编排（C 负责）。A/C 完成各自接口后即可调用。

四项冻结接口与状态流口径（contracts.py；旧 D4 公示文档已删除）：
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
    from .vision import decode_qr, verify_qr
    from .pedestrian_avoidance import PedestrianFleet, DynamicAvoidance, AvoidanceConfig
    from .controller_a03 import limit_acceleration, check_deploy_safety
except ImportError:  # 在 PyCharm 中直接右键运行本文件时无父包，回退为绝对导入
    sys.path.insert(0, str(_FsPath(__file__).resolve().parent.parent))
    from modules.contracts import cell_to_pose, Velocity
    from modules.map_model import map_inflate
    from modules.astar import astar_plan
    from modules.controller import track_step, integrate_pose
    from modules.sensor_model import limit_velocity
    from modules.actuator import velocity_to_wheels
    from modules.state_machine import State, next_state
    from modules.vision import decode_qr, verify_qr
    from modules.pedestrian_avoidance import PedestrianFleet, DynamicAvoidance, AvoidanceConfig
    from modules.controller_a03 import limit_acceleration, check_deploy_safety


def run_mission(grid, start, goal, image, params, goal_theta_rad=0.0,
                pedestrians=None, avoidance_config=None, expected_payload=None,
                start_pose=None, arm_enabled=False, deploy_checker=None,
                accel_limit_mps2=None, identify_validator=None, motion_validator=None,
                cargo_stow_checker=None, pickplace_executor=None,
                landmark_servo=None,                 lidar_feedback=None,
                a04_enabled=False, a04_controller=None,
                fault_recovery=False):
    """返回状态日志和轨迹。时间为仿真秒数，异常由调用者记录。

    pedestrians 可选：传入 Pedestrian 列表后启用移动行人动态避障（安全停等 +
    局部重规划），并在返回结果中附加 avoidance 字段；不传时与 D4 冻结口径完全一致。
    expected_payload / start_pose 可选：按 D6 三类二维码编码规范校验货物编号，以及
    指定初始位姿（默认取起点格中心），不传时保持既有行为。
    arm_enabled / deploy_checker / accel_limit_mps2 为历史可选扩展（原 AGV-A03，A04-L 主流程用 a04_controller）：
    - accel_limit_mps2 限幅加速度（A04-L 沿用 0.30 m/s² 设计加速度）；
    - arm_enabled=True 时增加 ARM_DEPLOY 展开作业安全门控，并在结果中附加 deploy_check；
    三者均默认关闭，不改变 D4 冻结流与既有测试结果。
    cargo_stow_checker 可选：历史 AGV-A03-R2 低重心载货行驶姿态门控（回调返回
    (ok, reason, clearance)），不满足时安全停车并在结果中附加 cargo_stow_check。
    pickplace_executor 可选：ARM_DEPLOY 阶段执行取放闭环逐帧指令与事件门控（回调签名
    (pose, last_cmd, ped_poses) -> (ok, reason[, detail])），只有展开安全与取放闭环同时
    通过才放行 DROP，否则 SAFE_STOP；结果中附加 pickplace_execution。默认 None 保持既有流。
    landmark_servo 可选：IDENTIFY 阶段下视地标位姿闭环回调，签名
    (image, pose) -> (ok, reason, detail)；不合格触发识别重试/SAFE_STOP，结果附加 landmark_check。
    lidar_feedback 可选：DRIVE 每拍与 ARM_DEPLOY 的 LiDAR 扇区观测回调，签名
    (pose, ped_poses) -> (ok, reason, detail)；近距行人触发停等、遮挡触发安全停车，
    结果附加 lidar_check 与 lidar_steps。两者均默认 None，不改变冻结流。
    a04_enabled / a04_controller 为 AGV-A04 可选扩展：
    - a04_enabled=True 时状态流按《A04货架分层存取_分工改动清单》§0.4 走：
      放箱 DRIVE→RAISE→IDENTIFY→ALIGN→FORK(670=390+280)→LOWER(降20落箱)→RETRACT(空叉收叉)
           →RESET(回行驶位)→DONE；取箱为逆过程（RAISE 停扫码位 H−470、FORK 降 20 mm
           入槽后伸叉、LOWER 替换为 PICKUP 升 20 mm 托起）；
    - a04_controller 需实现 step(phase, pose, ped_poses) -> (ok, reason, detail)，
      逐相位执行举升、内容校验、横移精对准、伸叉、落箱/托起、收叉与复位门控；
      结果附加 a04_execution 与 a04_check。
    二者均默认关闭，不改变 D4 冻结流。
    fault_recovery 可选（默认 False）：True 时在进入 SAFE_STOP 前调用
    ``a04_controller.recover()`` 执行 C5 分级应急处置（重扫/重对准/停等清障/
    受控退叉回 STOW/人工介入），对可恢复瞬时故障按上限重试当前相位；
    默认 False 仅保留处置规划证据，状态流与既有回归完全一致。
    """
    res = params["resolution_m"]
    dt = params["dt_s"]
    if res <= 0 or dt <= 0:
        raise ValueError("分辨率与时间步长必须为正")
    pose = start_pose if start_pose is not None else cell_to_pose(start, res)
    state = State.START
    path = []
    index = retries = 0
    elapsed = 0.0
    logs, track = [], []
    dynamic = None
    ped_history = []
    avoidance_steps = []
    min_ped_dist = float("inf")
    ped_collisions = 0
    wait_steps = 0
    prev_v = 0.0
    last_cmd = Velocity()
    braking = False
    deploy_check = None
    visual_check = None
    cargo_stow_check = None
    pickplace_execution = None
    landmark_check = None
    recovery_records = []
    drive_reason_code = None
    lidar_check = None
    lidar_steps = []
    a04_check = None
    if pedestrians:
        cfg = avoidance_config or AvoidanceConfig()
        fleet = PedestrianFleet(pedestrians, res, dt, cfg)
        ped_history = [[] for _ in pedestrians]
    while state not in (State.DONE, State.SAFE_STOP):
        events = {}
        if state == State.PLAN:
            inflated = map_inflate(grid, params["inflation_radius_cells"])
            path = astar_plan(inflated, start, goal)
            events["path_found"] = bool(path)
            if pedestrians and path:
                dynamic = DynamicAvoidance(fleet, inflated, goal, cfg)
        elif state == State.DRIVE:
            ped_poses = []
            # 移动行人先按弧长推进（遇静止 AGV 礼让），再记录位置与碰撞
            if dynamic is not None:
                ped_poses = fleet.step(pose)
                for i, (ped, p) in enumerate(zip(fleet.pedestrians, ped_poses)):
                    ped_history[i].append({"time_s": elapsed, "pid": ped.pid,
                                           "x_m": p.x_m, "y_m": p.y_m})
                    min_ped_dist = min(min_ped_dist, fleet.distance(pose, p))
                    if fleet.distance(pose, p) <= fleet.collision_distance(ped, pose):
                        ped_collisions += 1
            avoid_action, avoid_reason = "DRIVE", ""
            if braking:
                # A03 加速度限幅下：到位后先按 0.30 m/s² 制动至速度归零，再进入识别/展开门控
                cmd = Velocity()
                stopped = abs(prev_v) <= 1e-9
                goal_pose = cell_to_pose(goal, res)
                pos_ok = math.hypot(pose.x_m - goal_pose.x_m,
                                    pose.y_m - goal_pose.y_m) <= 0.10
                head_err = abs((pose.theta_rad - goal_theta_rad + math.pi) % (2 * math.pi) - math.pi)
                if stopped and pos_ok and head_err <= math.radians(5.0):
                    braking = False
                    events["arrived"] = True
                elif stopped:
                    braking = False  # 制动滑行偏离终点，重新跟踪
                avoid_action, avoid_reason = "BRAKE", "到位后减速停稳"
            else:
                result = track_step(pose, path, index, res, dt,
                                    params["max_linear_speed_mps"],
                                    params["max_angular_speed_radps"], goal_theta_rad)
                index = result.waypoint_index
                events["arrived"] = result.arrived
                cmd = limit_velocity(result.velocity, params["max_linear_speed_mps"],
                                     params["max_angular_speed_radps"])
                if result.arrived:
                    cmd = Velocity()
                    if accel_limit_mps2 is not None and abs(prev_v) > 1e-9:
                        braking = True
                        events["arrived"] = False
            if dynamic is not None and not events.get("arrived") and not braking:
                decision, safe_stop = dynamic.decide(pose, cmd, elapsed, path, index)
                cmd = limit_velocity(decision.velocity, params["max_linear_speed_mps"],
                                     params["max_angular_speed_radps"])
                avoid_action, avoid_reason = decision.action, decision.reason
                if decision.replanned_path:
                    path = list(decision.replanned_path)
                    index = 0
                if decision.action == "WAIT":
                    wait_steps += 1
                if safe_stop:
                    events["timeout"] = True
                    drive_reason_code = "E_OBSTACLE_TIMEOUT"
            if lidar_feedback is not None:
                ld_ok, ld_reason, ld_detail = lidar_feedback(pose, ped_poses)
                lidar_check = ld_detail
                # LiDAR 承担紧急近距制动与净空门控；常规停等/重规划仍由 DynamicAvoidance
                # 负责，二者协同而非互相取代，保证既有动态避障回归口径不变。
                emergency_m = (0.5 * cfg.wait_trigger_m if dynamic is not None else 0.30)
                ped_d = ld_detail.get("min_pedestrian_distance_m")
                if not ld_ok:
                    events["timeout"] = True
                    drive_reason_code = "E_LIDAR"
                    avoid_action, avoid_reason = "LIDAR_BLOCKED", ld_reason
                elif (not events.get("arrived") and not braking and ped_d is not None
                      and ped_d <= emergency_m):
                    cmd = Velocity()
                    avoid_action, avoid_reason = "LIDAR_EMERGENCY", "LiDAR 前向行人紧急制动"
                lidar_steps.append({
                    "time_s": round(elapsed, 3), "action": avoid_action,
                    "lidar_clear": bool(ld_ok),
                    "min_obstacle_distance_m": ld_detail.get("min_obstacle_distance_m"),
                    "min_pedestrian_distance_m": ped_d,
                    "reason": avoid_reason,
                })
            if accel_limit_mps2 is not None:
                limited_v = limit_acceleration(prev_v, cmd.v_mps, dt, accel_limit_mps2)
                cmd = Velocity(limited_v, cmd.omega_radps)
            accel_now = (cmd.v_mps - prev_v) / dt
            prev_v = cmd.v_mps
            last_cmd = cmd
            left, right = velocity_to_wheels(cmd, params["wheel_base_m"])
            previous_pose = pose
            pose = integrate_pose(pose, cmd.v_mps, cmd.omega_radps, dt)
            x, y = int(pose.x_m // res), int(pose.y_m // res)
            collision = (x < 0 or y < 0 or y >= len(inflated)
                         or x >= len(inflated[0]) or inflated[y][x] != 0 or ped_collisions > 0)
            if motion_validator is not None:
                collision = collision or not motion_validator(previous_pose, pose)
            events["timeout"] = collision or events.get("timeout", False) or elapsed >= 180
            if collision and drive_reason_code is None:
                drive_reason_code = "E_COLLISION"
            if elapsed >= 180 and drive_reason_code is None:
                drive_reason_code = "E_DRIVE_FAULT"
            if cargo_stow_checker is not None:
                stow_ok, stow_reason, stow_detail = cargo_stow_checker(cmd.v_mps, accel_now)
                cargo_stow_check = {"ok": bool(stow_ok), "reason": stow_reason,
                                    "clearance": stow_detail}
                if not stow_ok:
                    events["timeout"] = True
                    drive_reason_code = "E_STOW"
            track.append({"time_s": elapsed, "x_m": pose.x_m, "y_m": pose.y_m,
                          "theta_rad": pose.theta_rad, "v_mps": cmd.v_mps,
                          "omega_radps": cmd.omega_radps, "left_mps": left,
                          "right_mps": right, "collision": collision})
            if dynamic is not None:
                avoidance_steps.append({
                    "time_s": round(elapsed, 3), "action": avoid_action,
                    "min_ped_distance_m": round(min_ped_dist, 4) if math.isfinite(min_ped_dist) else "",
                    "wait_s": round(dynamic.wait_s, 3),
                    "replan_count": dynamic.replan_count, "reason": avoid_reason,
                })
            elapsed += dt
        elif state == State.IDENTIFY:
            qr = (verify_qr(image, expected_payload) if expected_payload is not None
                  else decode_qr(image))
            qr_ok = qr["success"] and (expected_payload is None or qr["content"] == expected_payload)
            if identify_validator is not None:
                visual_check = identify_validator(image, expected_payload)
                qr_ok = qr_ok and bool(visual_check.get("ok", False))
            if landmark_servo is not None:
                lm_ok, lm_reason, lm_detail = landmark_servo(image, pose)
                landmark_check = {"ok": bool(lm_ok), "reason": lm_reason,
                                  **(lm_detail or {})}
                qr_ok = qr_ok and bool(lm_ok)
            if a04_controller is not None and qr_ok:
                ident_ok, ident_reason, ident_detail = a04_controller.step("IDENTIFY", pose, [])
                events["a04_step_ok"] = bool(ident_ok)
                a04_check = {"phase": "IDENTIFY", "ok": bool(ident_ok),
                             "reason": ident_reason, "detail": ident_detail,
                             "reason_code": (ident_detail.get("docking", {}).get("reason_code")
                                             if not ident_ok else None)}
                if not ident_ok:
                    events["timeout"] = True  # C3 门控不通过立即 SAFE_STOP 并输出原因码
            if not qr_ok:
                retries += 1
            events.update(qr_success=qr_ok, retries=retries,
                          max_retries=params["qr_max_retries"])
            if arm_enabled:
                events["arm_enabled"] = True
        elif state in (State.RAISE, State.ALIGN, State.FORK, State.LOWER,
                       State.PICKUP, State.RETRACT, State.RESET):
            ped_poses = fleet.poses if dynamic is not None else []
            ok, reason, detail = a04_controller.step(state.value, pose, ped_poses)
            a04_check = {"phase": state.value, "ok": bool(ok),
                         "reason": reason, "detail": detail,
                         "reason_code": getattr(a04_controller, "reason_code", None)
                         if not ok else None}
            events["a04_step_ok"] = bool(ok)
        elif state == State.ARM_DEPLOY:
            ped_poses = fleet.poses if dynamic is not None else []
            checker = deploy_checker or check_deploy_safety
            safe, reason, dist = checker(pose, last_cmd, ped_poses)
            deploy_check = {"safe": bool(safe), "reason": reason,
                            "min_pedestrian_distance_m": (round(dist, 4)
                                                          if math.isfinite(dist) else None)}
            if pickplace_executor is not None:
                pp = pickplace_executor(pose, last_cmd, ped_poses)
                pp_ok, pp_reason = bool(pp[0]), pp[1]
                pickplace_execution = pp[2] if len(pp) > 2 else {}
                deploy_check["pickplace_ok"] = pp_ok
                deploy_check["pickplace_reason"] = pp_reason
                safe = bool(safe) and pp_ok
                deploy_check["safe"] = bool(safe)
                if not pp_ok:
                    deploy_check["reason"] = f"{reason}；取放闭环门控拒绝：{pp_reason}"
            if lidar_feedback is not None:
                ld_ok, ld_reason, ld_detail = lidar_feedback(pose, ped_poses)
                lidar_check = ld_detail
                deploy_check["lidar_clear"] = bool(ld_ok)
                safe = bool(safe) and bool(ld_ok)
                deploy_check["safe"] = bool(safe)
                if not ld_ok:
                    deploy_check["reason"] = f"{deploy_check['reason']}；LiDAR 净空拒绝：{ld_reason}"
            events["arm_enabled"] = True
            events["deploy_safe"] = bool(safe)
        if a04_enabled:
            events["a04_enabled"] = True
            events["a04_mode"] = getattr(a04_controller, "mode", "deposit")
        nxt = next_state(state, **events)
        if (fault_recovery and nxt == State.SAFE_STOP
                and a04_controller is not None and hasattr(a04_controller, "recover")):
            rec = a04_controller.recover(
                reason_code=(None if getattr(a04_controller, "reason_code", None)
                             else drive_reason_code),
                phase=state.value, pose=pose,
                ped_poses=(fleet.poses if dynamic is not None else []),
                grid=grid, inflated=map_inflate(grid, params["inflation_radius_cells"]))
            recovery_records.append(rec)
            retry_phase = rec.get("retry_phase", "")
            if retry_phase in {s.value for s in State} and retry_phase != State.SAFE_STOP.value:
                logs.append({"time_s": elapsed, "state": state.value,
                             "next": retry_phase,
                             "recovery_action": rec["decision"]["action"]})
                drive_reason_code = None
                state = State(retry_phase)
                continue
        logs.append({"time_s": elapsed, "state": state.value, "next": nxt.value})
        state = nxt
    out = {"state": state.value, "logs": logs, "track": track, "path": path}
    if identify_validator is not None:
        out["visual_check"] = visual_check
    if arm_enabled:
        out["deploy_check"] = deploy_check
    if cargo_stow_checker is not None:
        out["cargo_stow_check"] = cargo_stow_check
    if pickplace_executor is not None:
        out["pickplace_execution"] = pickplace_execution
    if landmark_servo is not None:
        out["landmark_check"] = landmark_check
    if lidar_feedback is not None:
        out["lidar_check"] = lidar_check
        out["lidar_steps"] = lidar_steps
    if a04_controller is not None:
        out["a04_execution"] = a04_controller.audit()
        out["a04_check"] = a04_check
        if fault_recovery:
            out["fault_recovery"] = {
                "enabled": True,
                "records": recovery_records,
                "summary": getattr(a04_controller.recovery, "summary", lambda: {})(),
            }
    if dynamic is not None:
        out["avoidance"] = {
            "pedestrians": [{"pid": p.pid, "waypoints": list(p.waypoints),
                             "speed_mps": p.speed_mps, "radius_m": p.radius_m,
                             "mode": p.mode} for p in fleet.pedestrians],
            "pedestrian_tracks": ped_history,
            "events": dynamic.events,
            "replanned_paths": dynamic.replanned_paths,
            "steps": avoidance_steps,
            "stats": {
                "wait_steps": wait_steps,
                "wait_time_s": round(wait_steps * dt, 3),
                "replan_count": dynamic.replan_count,
                "min_pedestrian_distance_m": (round(min_ped_dist, 4)
                                              if math.isfinite(min_ped_dist) else None),
                "pedestrian_collisions": ped_collisions,
                "static_collisions": sum(1 for row in track if row["collision"]) - ped_collisions,
                "total_collisions": sum(1 for row in track if row["collision"]),
                "total_time_s": round(elapsed, 3),
            },
        }
    return out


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
    """PyCharm 直接运行：AGV-A04 分层放箱交接闭环 + LiDAR 观测端到端基线。"""
    import numpy as np
    from modules.controller_a04 import (
        A04_SPEC, A04TaskController, a04_avoidance_config, a04_default_pedestrians,
        a04_params,
    )
    from modules.d_a03_planning import GOAL, START, load_world_map
    from modules.d_visual_gate import make_delivery_validator

    root = _FsPath(__file__).resolve().parent.parent
    spec = A04_SPEC
    params = a04_params(spec)
    out = root / "outputs"
    grid, _ = load_world_map()
    inflated = map_inflate(grid, spec.inflation_radius_cells)
    qr = root / "data" / "qr_base.png"
    if not qr.is_file():
        raise FileNotFoundError("未找到 AGV-A04 标准二维码")

    qr_content = "AGV-BIN-001"
    ctrl = A04TaskController(layer="L6", expected_qr=qr_content, lateral_error_mm=42.0)
    result = run_mission(
        grid, START, GOAL, str(qr), params,
        goal_theta_rad=0.0,
        expected_payload=qr_content,
        pedestrians=a04_default_pedestrians(),
        avoidance_config=a04_avoidance_config(spec),
        identify_validator=make_delivery_validator(qr_content, expected_category="cargo"),
        lidar_feedback=lambda pose, ped_poses: ctrl.lidar_feedback(
            grid, pose, ped_poses, inflated=inflated),
        cargo_stow_checker=ctrl.stow_checker,
        accel_limit_mps2=spec.design_accel_mps2,
        a04_enabled=True,
        a04_controller=ctrl,
    )
    result["goal_theta_rad"] = 0.0
    _write_evidence(result, out)
    track = result["track"]
    collisions = sum(bool(row["collision"]) for row in track)
    last = track[-1]
    target = cell_to_pose(GOAL, params["resolution_m"])
    pos_err = math.hypot(last["x_m"] - target.x_m, last["y_m"] - target.y_m)
    heading_err = math.degrees(abs((last["theta_rad"] + math.pi)
                                   % (2 * math.pi) - math.pi))
    print(f"AGV-A04 状态={result['state']} 路径点={len(result['path'])} "
          f"轨迹步数={len(track)} 碰撞={collisions} 耗时={last['time_s']:.2f}s")
    print(f"位置误差={pos_err:.4f}m(≤0.10) 航向误差={heading_err:.3f}°(≤5)")
    print(f"收拢姿态={result['cargo_stow_check']['ok']}  "
          f"LiDAR 净空={result['lidar_check']['lidar_clear']}  "
          f"交接门控={result['a04_execution']['all_gates_pass']}  "
          f"料箱留层板={result['a04_execution']['handoff']['tote_on_shelf']}")
    print(f"证据已写出：{out / 'mission.json'}、{out / 'track.csv'}、{out / 'state_log.csv'}")

    from modules.controller_visualization import render_dashboard
    dash = render_dashboard(result, out / "controller_result_dashboard.png",
                            grid=grid, inflated=inflated,
                            params=params, start=START, goal=GOAL)
    print(f"可视化已写出：{dash['image']}（对接精度={'PASS' if dash['pass'] else 'FAIL'}）")

    blank = run_mission(grid, START, GOAL,
                        np.zeros((480, 640, 3), dtype=np.uint8), params)
    blank_attempts = sum(row["state"] == State.IDENTIFY for row in blank["logs"])
    print(f"异常分支：空白二维码 -> {blank['state']}，识别重试 {blank_attempts} 次")
    assert result["state"] == "DONE" and collisions == 0
    assert pos_err <= 0.10 and heading_err <= 5.0
    assert result["cargo_stow_check"]["ok"] and result["lidar_check"]["lidar_clear"]
    assert result["a04_execution"]["all_gates_pass"]
    assert result["a04_execution"]["handoff"]["tote_on_shelf"]
    assert blank["state"] == "SAFE_STOP" and blank_attempts == params["qr_max_retries"]
