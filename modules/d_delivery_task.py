"""A04-L 货物派单、车身安全及到站放行的仿真编排。"""
import math
from functools import partial

from .contracts import cell_to_pose
from .d_a03_planning import START, a03_image_cell_to_world, bfs_steps
from .d_a04_docking import (load_world_map_rev2, make_a04_docking_auditor,
                            make_pickplace_executor)
from .d_body_safety import swept_circle_clear
from .d_unified_report import build_summary, path_mask_rows, save_report, track_mask_rows
from .d_visual_gate import (DELIVERY_TARGET_CATEGORY, height_allowed,
                            verify_delivery_target)
from .map_model import map_inflate
from .params import active_params
from .simulation import run_mission
from .controller_a03 import check_deploy_safety
from .vision import decode_qr, classify_qr, verify_qr


def _failure_reason(result):
    """按证据优先级推断 SAFE_STOP 的真实原因，避免被成功的视觉结果覆盖。

    上一次进入 IDENTIFY 的结果会留在 visual_check 里（成功时为 aligned），
    若之后因机构门控、碰撞或超时停车，不能再用它当作失败原因。
    """
    deploy = result.get("deploy_check") or {}
    if deploy and not deploy.get("safe"):
        return "deploy_rejected"
    a04_check = result.get("a04_check") or {}
    if a04_check and not a04_check.get("ok", True):
        return a04_check.get("reason_code") or a04_check.get("reason") or "a04_gate_failed"
    visual = result.get("visual_check") or {}
    if visual and not visual.get("ok"):
        return visual.get("reason") or "visual_check_failed"
    if any(row.get("collision") for row in result.get("track", [])):
        return "collision"
    logs = result.get("logs") or []
    if logs and logs[-1].get("next") == "SAFE_STOP":
        return "timeout"
    return "motion_or_plan_failed"


def run_delivery_task(cargo_image, arrival_image, config, report_dir=None,
                      channel="arm", a04_mode="deposit"):
    """二维码图像代表仿真输入，未连接真实相机或机构。

    report_dir 非空时自动输出统一测试报告（路线图、轨迹图、掩码与汇总指标）。
    channel="a04" 时走方案一（C 七相位控制器为主控 + D 实际到位门控，支持
    a04_mode="deposit"/"retrieve"）；默认 "arm" 沿用旧 pickplace_executor 通道，
    两条通道仅在 a04_shelf_access.enabled 为真时生效。
    """
    params = active_params()
    radius_cells = params["inflation_radius_cells"]
    radius = params["design_radius_m"]

    def base_evidence(**extra):
        evidence = {
            "config": config,
            "mechanism_limits": config.get("mechanism_limits"),
            "target_qr": None,
            "height_m": None,
            "resolution_m": params["resolution_m"],
            "inflation_radius_cells": radius_cells,
            "body_radius_m": radius,
            "start_world": (START[0], 0),
            "goal_world": (START[0], 0),
            "goal_theta_rad": 0.0,
            "grid": None,
            "inflated": None,
            "cargo_decode": None,
            "arrival_decode": None,
            "arrival_verify": None,
            "expected_category": DELIVERY_TARGET_CATEGORY,
            "plan_info": {},
            "path_masks": [],
            "track_masks": [],
        }
        # 异常在读取地图/派单前发生时也提供底图，便于统一报告出图。
        try:
            grid, res = load_world_map_rev2()
            evidence["grid"] = grid
            evidence["inflated"] = map_inflate(grid, radius_cells)
            evidence["resolution_m"] = res
            evidence["start_world"] = START
            evidence["goal_world"] = START
        except (OSError, ValueError, KeyError):
            pass
        evidence.update(extra)
        return evidence

    def finalize(result, evidence):
        if report_dir is not None:
            result["report_files"] = save_report(result, evidence, report_dir)
            result["summary"] = build_summary(result, evidence)
        return result

    def stopped(reason, **details):
        result = {"state": "SAFE_STOP", "reason": reason, "logs": [], "track": [],
                  "path": [], **details}
        return finalize(result, base_evidence(
            cargo_decode=details.get("cargo_decode"),
            arrival_decode=details.get("arrival_decode"),
            arrival_verify=details.get("arrival_verify"),
            target_qr=details.get("target_qr"),
            height_m=details.get("height_m"),
            plan_info=details.get("plan_info") or {}))

    cargo_qr = decode_qr(cargo_image)
    if not cargo_qr["success"]:
        return stopped(cargo_qr["reason"], cargo_decode=cargo_qr)
    cargo = cargo_qr["content"]
    if classify_qr(cargo) != "cargo":
        return stopped("not_cargo_code", cargo=cargo, cargo_decode=cargo_qr)
    order = config.get("orders", {}).get(cargo)
    if not isinstance(order, dict):
        return stopped("destination_not_found", cargo=cargo, cargo_decode=cargo_qr)
    height_m = order.get("height_m")
    if not height_allowed(height_m, config.get("mechanism_limits")):
        return stopped("height_out_of_range", cargo=cargo, height_m=height_m,
                       cargo_decode=cargo_qr)
    target_qr = order.get("target_qr")
    if not isinstance(target_qr, str) or not target_qr:
        return stopped("target_qr_missing", cargo=cargo, height_m=height_m,
                       cargo_decode=cargo_qr, target_qr=target_qr)
    # 类别校验口径来自 B 的 D6 规范：投递目标只认货物码（cargo）。
    # 接线做成配置驱动：现行演示/30 单配置均显式 expected_category="cargo"；
    # A 已将库内 8 点投递码统一为 AGV-BIN-001~008，与三类码口径一致。
    # 显式省略或置 None 时关闭类别门控（仅用于兼容旧配置与测试注入）；
    # 类别门控只落在 D 侧 A04-L 统一入口的包装函数里，不改共享 run_mission
    # 与 D4 冻结接口 decode_qr。
    expected_category = config.get("expected_category")
    arrival_qr = decode_qr(arrival_image)
    arrival_verify = verify_qr(arrival_image, target_qr,
                              expected_category=expected_category)
    grid, res = load_world_map_rev2()
    if abs(res - params["resolution_m"]) > 1e-9:
        return stopped("parameter_mismatch", cargo=cargo, height_m=height_m,
                       cargo_decode=cargo_qr, arrival_decode=arrival_qr,
                       arrival_verify=arrival_verify, target_qr=target_qr)
    height, width = len(grid), len(grid[0])
    # 配置里的 goal_cell 按 A 交付格式存 A03 图像坐标 (列,行)，
    # 在此唯一入口换算为世界坐标，之后全链路只用世界坐标。
    goal = order.get("goal_cell")
    if (not isinstance(goal, (list, tuple)) or len(goal) != 2
            or any(type(v) is not int for v in goal)
            or not (0 <= goal[0] < width and 0 <= goal[1] < height)):
        return stopped("invalid_goal", cargo=cargo, height_m=height_m,
                       cargo_decode=cargo_qr, arrival_decode=arrival_qr,
                       arrival_verify=arrival_verify, target_qr=target_qr)
    theta = order.get("goal_theta_rad")
    motion_cfg = config.get("motion")
    if (not isinstance(theta, (int, float)) or not math.isfinite(theta)
            or not isinstance(motion_cfg, dict)):
        return stopped("invalid_task_config", cargo=cargo, height_m=height_m,
                       cargo_decode=cargo_qr, arrival_decode=arrival_qr,
                       arrival_verify=arrival_verify, target_qr=target_qr)
    # 全链路统一世界坐标（左下原点、+y 向上）：grid 已由 load_world_map 翻转，
    # 起终点换算只在 a03_image_cell_to_world 一处完成。
    inflated_grid = map_inflate(grid, radius_cells)
    start_world = START
    goal_world = a03_image_cell_to_world(goal, height)
    motion = {
        "wheel_base_m": params["wheel_base_m"],
        "max_linear_speed_mps": params["max_linear_speed_mps"],
        "max_angular_speed_radps": params["max_angular_speed_radps"],
        "dt_s": params["dt_s"],
        "max_accel_mps2": params["max_accel_mps2"],
        "qr_max_retries": params["qr_max_retries"],
        "resolution_m": res,
        "inflation_radius_cells": radius_cells,
    }
    motion.update(motion_cfg)  # 任务级显式覆盖（常规任务留空，供故障注入使用）
    motion["resolution_m"] = res
    motion["inflation_radius_cells"] = radius_cells

    def clear(a, b):
        return swept_circle_clear(grid, res, radius, a, b)

    # 先验证规划中心线的连续车身包络，再进入控制仿真。
    from .astar import astar_search
    from .path_analysis import analyze_path
    path, search = astar_search(inflated_grid, start_world, goal_world)
    analysis = analyze_path(inflated_grid, path, res)
    shortest = bfs_steps(inflated_grid, start_world, goal_world)
    steps = len(path) - 1 if path else None
    plan_info = {"valid": analysis["valid"], "elapsed_ms": search["elapsed_ms"],
                 "expanded": search["expanded"], "frontier_peak": search["frontier_peak"],
                 "bfs_steps": shortest,
                 "optimal_match": steps is not None and steps == shortest}
    if not path:
        return stopped("destination_unreachable", cargo=cargo, height_m=height_m,
                       cargo_decode=cargo_qr, arrival_decode=arrival_qr,
                       arrival_verify=arrival_verify, target_qr=target_qr,
                       plan_info=plan_info)
    poses = [cell_to_pose(p, res) for p in path]
    if not all(clear(a, b) for a, b in zip(poses, poses[1:])) or not clear(poses[0], poses[0]):
        return stopped("planned_body_collision", cargo=cargo, height_m=height_m,
                       cargo_decode=cargo_qr, arrival_decode=arrival_qr,
                       arrival_verify=arrival_verify, target_qr=target_qr,
                       plan_info=plan_info)
    threshold = config.get("visual", {}).get("max_offset_norm")
    if not isinstance(threshold, (int, float)) or not 0 <= threshold <= 1:
        return stopped("visual_threshold_missing", cargo=cargo, height_m=height_m,
                       cargo_decode=cargo_qr, arrival_decode=arrival_qr,
                       arrival_verify=arrival_verify, target_qr=target_qr,
                       plan_info=plan_info)

    def identify(image, expected):
        return verify_delivery_target(image, expected, threshold,
                                      expected_category=expected_category)

    # A04 分层对接门控：配置驱动启用，未启用时与既有主线/D4 冻结流完全一致。
    # channel="arm"（默认，旧通道）：pickplace_executor 回调挂在 ARM_DEPLOY 单状态；
    # channel="a04"（方案一合并通道）：C 侧 A04TaskController 七相位状态机为主控，
    # 注入 D 侧实际到位几何 auditor（面距/航向/横向偏移），支持放箱与取箱。
    a04_cfg = config.get("a04_shelf_access")
    a04_enabled_cfg = isinstance(a04_cfg, dict) and a04_cfg.get("enabled")
    if a04_enabled_cfg and channel == "a04":
        from .a04_camera_feed import SyntheticA04CameraFeed
        from .controller_a04 import A04Structure, A04TaskController
        spec_c = A04Structure()
        layer_idx = order.get("layer")
        if layer_idx is None:
            layer_idx = int(round(height_m * 1000.0 / spec_c.layer_height_mm))
        layer_idx = max(1, min(len(spec_c.layers), int(layer_idx)))
        layer_name = f"L{layer_idx}"
        # B4 层口牌码：优先订单显式 layer_code（RACK-<排><组>-L<层>），否则由 rack/shelf_id 推得；
        # 两者都没有时不启用层口码门控，避免落到 B 侧默认 A1 排架造成错配。
        rack = order.get("rack") or str(order.get("shelf_id") or "").split("_", 1)[-1] or None
        layer_code = order.get("layer_code") or (f"RACK-{rack}-{layer_name}" if rack else None)
        camera_feed = (SyntheticA04CameraFeed(cargo_code=target_qr, plate_code=layer_code,
                                              layer=layer_name)
                       if layer_code else None)
        auditor = make_a04_docking_auditor(cell_to_pose(goal_world, res), theta,
                                           float(height_m))
        a04_controller = A04TaskController(
            layer=layer_name, expected_qr=target_qr, mode=a04_mode,
            docking_auditor=auditor, layer_code=layer_code, camera_feed=camera_feed,
            spec=spec_c)
        result = run_mission(grid, start_world, goal_world, arrival_image, motion,
                             goal_theta_rad=theta,
                             expected_payload=target_qr, identify_validator=identify,
                             motion_validator=clear,
                             accel_limit_mps2=motion.get("max_accel_mps2"),
                             a04_enabled=True, a04_controller=a04_controller)
    else:
        pickplace_executor = (make_pickplace_executor(order) if a04_enabled_cfg
                              else None)
        result = run_mission(grid, start_world, goal_world, arrival_image, motion,
                             goal_theta_rad=theta,
                             expected_payload=target_qr, identify_validator=identify,
                             motion_validator=clear,
                             arm_enabled=True,
                             deploy_checker=partial(check_deploy_safety,
                                                    goal_theta_rad=theta),
                             accel_limit_mps2=motion.get("max_accel_mps2"),
                             pickplace_executor=pickplace_executor)
    result.update(cargo=cargo, goal_cell=list(goal), height_m=height_m,
                  body_radius_m=radius, scope="simulation_only")
    if result["state"] != "DONE":
        result["reason"] = _failure_reason(result)
    else:
        result["reason"] = "simulation_completed"
    evidence = base_evidence(
        grid=grid, inflated=inflated_grid, resolution_m=res,
        start_world=start_world, goal_world=goal_world,
        goal_theta_rad=theta,
        cargo_decode=cargo_qr, arrival_decode=arrival_qr,
        arrival_verify=arrival_verify, target_qr=target_qr, height_m=height_m,
        plan_info=plan_info,
        path_masks=path_mask_rows(path, inflated_grid, grid, res, radius),
        track_masks=track_mask_rows(result["track"], inflated_grid, grid, res, radius))
    return finalize(result, evidence)
