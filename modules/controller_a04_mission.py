"""C 控制模块：AGV-A04 分层放箱/取箱交接端到端验证入口（PyCharm 右键直接运行）。

按《A04货架分层存取_分工改动清单.docx》§0.3/§0.4/C1–C5：
1. R=2 收拢包络覆盖（Rev.2 672×418 mm，半对角线 395.70 mm < 0.40 m，50×40 原地图可达）；
2. 放箱相位：RAISE 升到伸叉/扫码位 lift=H−470 -> IDENTIFY 内容+扫码位位置校验
   + C3 对接门控（面距 ±80 mm / 航向 ≤3°）-> ALIGN 麦轮横移精对准叉槽（≤±3 mm）
   -> FORK 前伸 670 mm（两级 390+280）
   -> LOWER 降 20 mm 落箱脱叉 -> RETRACT 先降 14 mm 至叉唇让位位 H−504 再空叉收回
   -> RESET 回 STOW -> DONE；
   取箱模式（mode="retrieve"）走逆过程：RAISE 同样停扫码位 H−470 做位置校验，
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
    from .contracts import Pose, cell_to_pose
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
    from modules.contracts import Pose, cell_to_pose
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

    mode="deposit" 走清单 §0.4 放箱交接；mode="retrieve" 走取箱逆过程。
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


def _load_a04_orders():
    """读取 D 侧 30 单订单（config/d_orders_30.json，dict：订单号 → 订单字段）。"""
    root = _FsPath(__file__).resolve().parent.parent
    path = root / "config" / "d_orders_30.json"
    if not path.is_file():
        raise FileNotFoundError(f"未找到订单数据：{path}")
    return json.loads(path.read_text(encoding="utf-8"))["orders"]


def _order_goal_world(order, grid_rows: int):
    """订单 goal_cell 为 A03 图像口径（列, 行，左上原点）；转为世界格（+y 向上）。"""
    return (int(order["goal_cell"][0]), grid_rows - 1 - int(order["goal_cell"][1]))


def _order_qr_bgr(payload: str):
    """按 D6 standard_image 同口径（version 1、纠错 M、静区 4 模块）生成二维码 BGR 帧。

    与 ``a04_camera_feed._qr_patch`` 同一实现口径，供闭环任务按订单内存生成
    IDENTIFY 到站校验图（qr_base.png 只编码 AGV-BIN-001，不适用于任意订单）。
    """
    import cv2
    import numpy as np
    import qrcode
    qr = qrcode.QRCode(version=1, error_correction=qrcode.constants.ERROR_CORRECT_M,
                       box_size=10, border=4)
    qr.add_data(payload)
    qr.make(fit=False)
    return cv2.cvtColor(np.asarray(qr.make_image().convert("RGB")), cv2.COLOR_RGB2BGR)


def run_a04_closed_loop_mission(pick_order_id: str = "AGV-BIN-002",
                                place_order_id: str = "AGV-BIN-005",
                                pedestrians=None, config=None, out_dir=None,
                                spec=A04_SPEC, draw=False, docking_auditor=None):
    """AGV-A04 全流程连续闭环：① 取箱（货架→车上）→ ② 载箱转运 → ③ 放箱（车上→货架）。

    与仿真器「全流程闭环演示」同一口径，两段 run_mission 之间位姿连续：
    - 第 1 段（retrieve）：世界起点 START → 取箱订单对接格，RAISE→IDENTIFY→ALIGN→FORK
      （先降 H−504 让位再空叉入槽）→PICKUP（升 34 mm 托起）→RETRACT（带箱收叉）→RESET，
      结束时料箱在货叉上、车停在取箱对接格；
    - 第 2 段（deposit）：**不调用 initOrder/不重置位姿**——以第 1 段末位姿作为
      ``start_pose`` 连续出发，按当前所在格经 ``map_inflate``+``astar_plan`` 冻结口径
      重新规划到放箱订单对接格，到位后走放箱交接（FORK 载箱伸叉→LOWER 落箱→
      RETRACT 让位收叉→RESET），全程不回世界起点。

    Args:
        pick_order_id: 取箱订单号（A/B 侧货架层板上的料箱来源）。
        place_order_id: 放箱订单号（目标货架对接格）。
        pedestrians/config/spec/docking_auditor: 与 :func:`run_a04_mission` 同义。
        draw: True 时输出两段可视化 PNG。

    Returns:
        dict：含 ``leg1``/``leg2`` 两段任务结果与 ``closed_loop`` 连续性审计；
        两段 state 均为 DONE 时 ``closed_loop["ok"]`` 为 True。
    """
    root = _FsPath(__file__).resolve().parent.parent
    out = _FsPath(out_dir) if out_dir else root / "outputs"
    out.mkdir(parents=True, exist_ok=True)

    orders = _load_a04_orders()
    for oid in (pick_order_id, place_order_id):
        if oid not in orders:
            raise KeyError(f"订单 {oid} 不在 d_orders_30.json 中")
    pick_order, place_order = orders[pick_order_id], orders[place_order_id]

    grid, _ = load_world_map()
    rows = len(grid)
    inflated = map_inflate(grid, spec.inflation_radius_cells)
    qr = root / "data" / "qr_base.png"
    if not qr.is_file():
        raise FileNotFoundError(f"未找到标准二维码：{qr}")
    peds = pedestrians if pedestrians is not None else a04_default_pedestrians()
    cfg = config or a04_avoidance_config(spec)
    params = a04_params(spec)
    res = spec.resolution_m

    pick_goal = _order_goal_world(pick_order, rows)
    place_goal = _order_goal_world(place_order, rows)

    def _run_leg(order, goal_world, mode, start_cell, start_pose=None, tag=""):
        """跑一段任务：mode=retrieve 取箱 / deposit 载箱转运+放箱。"""
        # run_mission 的 image 是 IDENTIFY 到站校验输入：qr_base.png 只编码 AGV-BIN-001，
        # 闭环两段是不同订单，这里按 D6 standard_image 同口径（version1/M/静区4）
        # 内存生成各订单 target_qr 的二维码 BGR 帧，保证 verify_qr(payload) 匹配。
        payload_img = _order_qr_bgr(order["target_qr"])
        layer = f"L{int(order['layer'])}"
        layer_code = order["layer_code"]
        feed = SyntheticA04CameraFeed(cargo_code=order["target_qr"],
                                      plate_code=layer_code, layer=layer)
        ctrl = A04TaskController(layer=layer, expected_qr=order["target_qr"],
                                 spec=spec, mode=mode, layer_code=layer_code,
                                 camera_feed=feed, docking_auditor=docking_auditor)
        validator = make_delivery_validator(order["target_qr"], expected_category="cargo")
        result = run_mission(
            grid, start_cell, goal_world, payload_img, params,
            goal_theta_rad=float(order["goal_theta_rad"]),
            expected_payload=order["target_qr"],
            pedestrians=peds, avoidance_config=cfg,
            start_pose=start_pose,
            identify_validator=validator,
            lidar_feedback=lambda pose, ped_poses: ctrl.lidar_feedback(
                grid, pose, ped_poses, inflated=inflated),
            cargo_stow_checker=ctrl.stow_checker,
            accel_limit_mps2=spec.design_accel_mps2,
            a04_enabled=True,
            a04_controller=ctrl,
        )
        result["a04_mission"] = {
            "leg": tag, "mode": mode, "order_id": order["target_qr"],
            "rack_layer": order["layer_code"],
            "start_world": list(start_cell), "goal_world": list(goal_world),
            "goal_theta_rad": float(order["goal_theta_rad"]),
            "phases": list(ctrl.phases),
        }
        return result

    # 第 1 段：取箱（货架→车上），从世界起点 START 出发
    leg1 = _run_leg(pick_order, pick_goal, "retrieve", START, None, "leg1_pick")
    leg1_end = leg1["track"][-1]
    pose_bridge = Pose(x_m=leg1_end["x_m"], y_m=leg1_end["y_m"],
                       theta_rad=leg1_end["theta_rad"])

    # 第 2 段：载箱连续转运 + 放箱。起点格取自第 1 段末位姿（不回 START），
    # 位姿直接沿用（x/y/theta 连续），A* 由 run_mission 冻结口径从当前格重规划。
    carry_cell = (int(round(pose_bridge.x_m / res - 0.5)),
                  int(round(pose_bridge.y_m / res - 0.5)))
    leg2 = _run_leg(place_order, place_goal, "deposit", carry_cell, pose_bridge,
                    "leg2_transport_place")

    handoff = leg2.get("a04_execution", {}).get("handoff", {})
    continuity_gap_m = math.hypot(
        leg2["track"][0]["x_m"] - leg1_end["x_m"],
        leg2["track"][0]["y_m"] - leg1_end["y_m"])
    summary = {
        "ok": leg1["state"] == "DONE" and leg2["state"] == "DONE",
        "pick_order": pick_order_id, "place_order": place_order_id,
        "leg1_state": leg1["state"], "leg2_state": leg2["state"],
        # 连续性证据：第 2 段起始位姿与第 1 段末位姿逐项一致；A* 起点为当前对接格
        # 而非世界起点 START=(14,4)——"取箱→转运→放箱"一趟连续跑完，无瞬移重置。
        "leg1_end_pose_m": {"x": round(leg1_end["x_m"], 4),
                            "y": round(leg1_end["y_m"], 4),
                            "theta_deg": round(math.degrees(leg1_end["theta_rad"]), 2)},
        "leg2_start_pose_m": {"x": round(leg2["track"][0]["x_m"], 4),
                              "y": round(leg2["track"][0]["y_m"], 4),
                              "theta_deg": round(math.degrees(leg2["track"][0]["theta_rad"]), 2)},
        "leg2_start_cell": list(carry_cell),
        "leg2_start_is_world_start": (carry_cell == tuple(START)),
        "continuity_gap_m": round(continuity_gap_m, 6),
        "tote_on_shelf_after_place": bool(handoff.get("tote_on_shelf")),
        "total_time_s": round(leg1["avoidance"]["stats"]["total_time_s"]
                              + leg2["avoidance"]["stats"]["total_time_s"], 2),
        "total_collisions": (leg1["avoidance"]["stats"]["total_collisions"]
                             + leg2["avoidance"]["stats"]["total_collisions"]),
    }
    out_result = {"closed_loop": summary, "leg1": leg1, "leg2": leg2}
    (out / "a04_closed_loop.json").write_text(
        json.dumps(out_result, ensure_ascii=False, indent=2), encoding="utf-8")
    if draw:
        render_a04_result(leg1, out / "a04_closed_loop_leg1.png",
                          grid=grid, inflated=inflated, params=params,
                          start=START, goal=pick_goal, spec=spec, cfg=cfg)
        render_a04_result(leg2, out / "a04_closed_loop_leg2.png",
                          grid=grid, inflated=inflated, params=params,
                          start=carry_cell, goal=place_goal, spec=spec, cfg=cfg)
    return out_result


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
