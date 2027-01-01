"""C 控制模块：AGV-A04 分层放箱/取箱交接端到端验证入口（PyCharm 右键直接运行）。

按《A04货架分层存取_分工改动清单.docx》§0.3/§0.4/C1–C5：
1. R=2 收拢包络覆盖（Rev.2 670×418 mm，半对角线 394.85 mm < 0.40 m，50×40 原地图可达）；
2. 放箱相位：RAISE 升到伸叉/扫码位 lift=H−470 -> IDENTIFY 内容+扫码位位置校验
   + C3 对接门控（面距 ±80 mm / 航向 ≤3°）-> ALIGN 麦轮横移精对准叉槽（≤±3 mm）
   -> FORK 前伸 670 mm（两级 390+280）
   -> LOWER 降 20 mm 落箱脱叉 -> RETRACT 先降 14 mm 至叉唇让位位 H−504 再空叉收回
   -> RESET 回 STOW -> DONE；
   取货模式（mode="retrieve"）走逆过程：RAISE 同样停扫码位 H−470 做位置校验，
   FORK 先降 34 mm 至叉唇让位位 H−504 再空叉伸叉，PICKUP 升 34 mm
   （14 mm 让位间隙 + 20 mm 托起料箱）回 H−470；
3. 行驶阶段收拢姿态门控、LiDAR 19 射线前向扇区净空、两名巡逻行人动态避障；
4. 如实边界：C 侧交接时序与门控按清单实现，A 侧 Rev.2 已给料箱解耦、层板叉槽
   与 Motion 参数，力学与防坠仅解析校核，不等于实物交接验证或安全认证。

输出证据与可视化：
- outputs/a04_mission.json            任务结果 + 收拢姿态 + 避障统计 + A04 交接审计
- outputs/a04_avoidance_log.csv       动态避障逐拍日志
- outputs/controller_a04_result.png   A04 综合可视化
"""
import csv
import json
import math
import sys
from pathlib import Path as _FsPath

try:
    from .a04_camera_feed import SyntheticA04CameraFeed, default_plate_code
    from .contracts import cell_to_pose
    from .controller_a04 import (
        A04_PHASES, A04_RETRIEVE_PHASES, A04_SPEC, A04TaskController,
        a04_avoidance_config, a04_default_pedestrians, a04_params,
        inflation_audit,
    )
    from .d_a03_planning import GOAL, START, load_world_map
    from .d_visual_gate import make_delivery_validator
    from .map_model import map_inflate
    from .simulation import run_mission
    from .controller_visualization import render_a04_result
except ImportError:  # PyCharm 直接右键运行时无父包，回退为绝对导入
    sys.path.insert(0, str(_FsPath(__file__).resolve().parent.parent))
    from modules.a04_camera_feed import SyntheticA04CameraFeed, default_plate_code
    from modules.contracts import cell_to_pose
    from modules.controller_a04 import (
        A04_PHASES, A04_RETRIEVE_PHASES, A04_SPEC, A04TaskController,
        a04_avoidance_config, a04_default_pedestrians, a04_params,
        inflation_audit,
    )
    from modules.d_a03_planning import GOAL, START, load_world_map
    from modules.d_visual_gate import make_delivery_validator
    from modules.map_model import map_inflate
    from modules.simulation import run_mission
    from modules.controller_visualization import render_a04_result


def run_a04_mission(pedestrians=None, config=None, out_dir=None,
                    layer="L6", expected_qr="AGV-BIN-001",
                    lateral_error_mm=0.0, spec=A04_SPEC, draw=True,
                    mode="deposit", face_distance_mm=500.0,
                    heading_error_deg=0.0, slot_offset_mm=0.0,
                    rack=None, layer_code=None, camera_feed=None,
                    docking_auditor=None):
    """运行 AGV-A04 端到端任务，写出证据与可视化，返回 (result, metrics)。

    mode="deposit" 走清单 §0.4 放箱交接；mode="retrieve" 走取货逆过程。
    face_distance_mm / heading_error_deg / slot_offset_mm 用于注入对接偏差做门控测试。
    ``expected_qr`` 是到站货物码 ``AGV-BIN-*``（cargo，= D 订单 target_qr），由
    ``IDENTIFY`` 经朝内货物相机校验；``layer_code`` 是层口牌码
    ``RACK-<排><组>-L<层>``（category=shelf，默认由 ``layer`` + ``rack`` 给出），
    由下层相机在 ``FORK`` 伸叉前校验（B4 门控）。``camera_feed`` 缺省用 B 侧
    按标定几何渲染的虚拟相机帧源（``modules.a04_camera_feed``）。
    ``docking_auditor`` 缺省 None（名义面距/航向门控，终点为 A 官方 GOAL 的独立演示）；
    传入 D 侧 ``make_a04_docking_auditor(...)`` 时按实际到位位姿做几何审计。
    """
    root = _FsPath(__file__).resolve().parent.parent
    out = _FsPath(out_dir) if out_dir else root / "outputs"
    out.mkdir(parents=True, exist_ok=True)
    params = a04_params(spec)
    grid, _ = load_world_map()  # 官方 A 地图，世界坐标（+y 向上）
    inflated = map_inflate(grid, spec.inflation_radius_cells)
    start, goal = START, GOAL
    qr = root / "data" / "qr_base.png"
    if not qr.is_file():
        raise FileNotFoundError(f"未找到标准二维码：{qr}")

    peds = pedestrians if pedestrians is not None else a04_default_pedestrians()
    cfg = config or a04_avoidance_config(spec)
    if layer_code is None:
        layer_code = default_plate_code(layer, rack=rack)
    if camera_feed is None:
        camera_feed = SyntheticA04CameraFeed(cargo_code=expected_qr,
                                             plate_code=layer_code, layer=layer)
    # 本独立入口默认按名义合规对接条件（面距 500±80 mm / 航向 ≤3°）演示，终点为 A 官方
    # 正式终点 GOAL = B1 前对接位（世界格 (14,23)），车头朝南（-π/2）正对 B 排货架层板；
    # 需要 D 侧实际到位几何审计时，传入 docking_auditor（如 make_a04_docking_auditor(...)）；
    # D 侧 30 单主流程 d_delivery_task 已统一注入该审计器。
    goal_theta = -math.pi / 2
    ctrl = A04TaskController(layer=layer, expected_qr=expected_qr,
                             lateral_error_mm=lateral_error_mm, spec=spec,
                             mode=mode, face_distance_mm=face_distance_mm,
                             heading_error_deg=heading_error_deg,
                             slot_offset_mm=slot_offset_mm,
                             docking_auditor=docking_auditor,
                             layer_code=layer_code, camera_feed=camera_feed)
    identify_validator = make_delivery_validator(expected_qr, expected_category="cargo")

    result = run_mission(
        grid, start, goal, str(qr), params,
        goal_theta_rad=goal_theta,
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
        "goal_theta_rad": goal_theta,
        "map_source": "config/a03_map_raw.json（A 官方地图，经 d_a03_planning.load_world_map 翻转）",
        "model_source": "A04货架分层存取_分工改动清单.docx §0.3/§0.4/C1–C5 + A_Cainiao_AGV/parameters_tote.json",
        "start_world": list(start), "goal_world": list(goal),
        "cargo_stow": result.get("cargo_stow_check"),
        "deploy_check": result.get("deploy_check"),
        "visual_check": result.get("visual_check"),
        "inflation_audit": inflation_audit(grid, spec, start=start, goal=goal),
        "a04_execution": result.get("a04_execution"),
        "a04_check": result.get("a04_check"),
        "lidar_check": result.get("lidar_check"),
        "qr_category_policy": ("IDENTIFY：success && content==expected_qr（expected_category='cargo'，"
                               "AGV-BIN-* 货物码，= D 订单 target_qr）；FORK 前另由下层相机校验层口牌 "
                               "RACK-<排><组>-L<层>（shelf，非投递目标），不通过拒绝伸叉"),
        "code_gate": {
            "cargo_target_code": expected_qr,
            "cargo_category": "cargo",
            "layer_plate_code": layer_code,
            "layer_plate_category": "shelf",
            "camera_feed": type(camera_feed).__name__,
            "camera_calls": list(getattr(camera_feed, "calls", []) or []),
        },
        "docking_source": ("actual_pose（D 侧实际到位几何审计）+ C 侧名义门控" if docking_auditor is not None
                           else "nominal（C 侧名义合规对接条件 面距 500±80 mm / 航向 ≤3°；"
                                "D 实际到位几何审计由 d_delivery_task 主流程注入）"),
        "mode": ctrl.mode,
        "phases": list(ctrl.phases),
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
    """PyCharm 直接运行：A04 收拢行驶 + 分层放箱交接 + 动态避障端到端验证。"""
    result, metrics = run_a04_mission()
    stats = result["avoidance"]["stats"]
    stow = result["cargo_stow_check"]
    lidar = result["lidar_check"]
    exec_audit = result["a04_execution"]
    handoff = exec_audit["handoff"]
    last = result["track"][-1]
    goal_pose = cell_to_pose(tuple(result["a04_mission"]["goal_world"]), A04_SPEC.resolution_m)
    goal_theta = float(result["a04_mission"]["goal_theta_rad"])
    pos_err = math.hypot(last["x_m"] - goal_pose.x_m, last["y_m"] - goal_pose.y_m)
    head_err = math.degrees(abs((last["theta_rad"] - goal_theta + math.pi) % (2 * math.pi) - math.pi))
    print(f"任务终态={result['state']}  轨迹步数={len(result['track'])}  "
          f"耗时={stats['total_time_s']:.2f}s  碰撞={stats['total_collisions']}")
    print(f"最小行人距={stats['min_pedestrian_distance_m']} m  "
          f"安全停等={stats['wait_time_s']:.2f}s  局部重规划={stats['replan_count']} 次")
    print(f"收拢姿态门控：ok={stow['ok']}  {stow['reason']}")
    print(f"LiDAR 扇区：{lidar['ray_count']} 条射线 / FOV {lidar['fov_deg']}°，"
          f"净空={lidar['lidar_clear']}，最小障碍距={lidar['min_obstacle_distance_m']} m")
    print(f"A04 交接相位：{exec_audit['all_gates_pass']}，"
          f"伸叉扫码 lift={exec_audit['target_lift_scan_mm']:.0f} mm，"
          f"落箱 lift={exec_audit['target_lift_release_mm']:.0f} mm，"
          f"叉唇让位 lift={exec_audit['target_lift_clear_mm']:.0f} mm，"
          f"Fork_X={exec_audit['fork_stroke_mm']:.0f} mm，横移余差={exec_audit['lateral_residual_mm']} mm")
    print(f"交接结果：料箱在层板={handoff['tote_on_shelf']}、料箱在货叉={handoff['tote_on_fork']}、"
          f"落箱余量={handoff['drop_clearance_mm']:.0f} mm、单侧槽余量={handoff['geometry']['single_side_margin_mm']:.1f} mm")
    print(f"终点位置误差={pos_err:.4f} m（≤0.10）  航向误差={head_err:.3f}°（≤5°）")
    if metrics:
        print(f"可视化：{metrics['image']}  判定={'PASS' if metrics['ok'] else 'FAIL'}")
    assert result["state"] == "DONE", "A04 动态场景下未完成任务"
    assert stats["total_collisions"] == 0, "A04 动态避障出现碰撞"
    assert stow["ok"], "A04 收拢行驶姿态门控未通过"
    assert lidar["lidar_clear"], "A04 LiDAR 净空门控未通过"
    assert exec_audit["all_gates_pass"], "A04 放箱交接门控未通过"
    assert handoff["tote_on_shelf"] and not handoff["tote_on_fork"], "放箱后料箱未留在层板"
    assert pos_err <= 0.10 and head_err <= 5.0, "A04 终点对接精度未达标"
