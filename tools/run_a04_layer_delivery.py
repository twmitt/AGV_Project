"""A04 六层货架分层存取端到端证据脚本（D 侧）。

逐单调用主线 run_delivery_task，核对"合规对接格 → 按层举升 → 校码 → 伸叉 →
落箱/托箱 → 空叉收回"的软件门控，并输出含 lift_z_m / fork_x_mm / phase 的
对接证据帧。注意：本脚本验证的是软件门控与几何校核，A04 三维机构解耦、
层板叉槽与力学校核仍待 A 落地。

两条执行通道（--channel）：
- a04（默认，方案一合并通道）：C 侧 A04TaskController 七相位状态机为主控，
  注入 D 侧实际到位几何门控（面距 ±0.08 m / 航向 ±3° / 横向偏移交 ALIGN 消解），
  --mode deposit 放箱、retrieve 取箱（LOWER→PICKUP）、both 先放后取往返；
- arm（旧通道）：pickplace_executor 挂在 ARM_DEPLOY 单状态，只出放箱 6 帧。

运行：
  python tools/run_a04_layer_delivery.py                       # 30 单放箱（a04 通道）
  python tools/run_a04_layer_delivery.py --cargo AGV-BIN-006 --mode both
  python tools/run_a04_layer_delivery.py --channel arm         # 旧通道回归
"""
import argparse
import csv
import json
import math
import sys
from collections import Counter
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from modules.contracts import Pose, cell_to_pose
from modules.d_a04_docking import docking_audit, load_world_map_rev2
from modules.d_a03_planning import a03_image_cell_to_world
from modules.d_delivery_task import run_delivery_task
from modules.d_unified_report import wrap_angle_deg
from modules.vision_evaluation import standard_image

IN_SHELF_PHASES = ("FORK", "LOWER", "PICKUP", "RETRACT")


def _write_csv(path, rows):
    if not rows:
        return
    with path.open("w", encoding="utf-8-sig", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)


def _phase_frames(result, channel):
    """取出该通道的相位帧：a04 通道读七相位时间线（含 lift/fork 快照），arm 通道读旧帧表。"""
    if channel == "a04":
        ae = result.get("a04_execution") or {}
        return [{"phase": t["phase"],
                 "lift_z_m": round(float(t.get("lift_mm", 0.0)) / 1000.0, 4),
                 "fork_x_mm": float(t.get("fork_mm", 0.0)),
                 "gate_ok": bool(t.get("ok")),
                 "reason_code": t.get("reason_code")}
                for t in (ae.get("timeline") or [])]
    pp = result.get("pickplace_execution") or {}
    return [{"phase": fr["phase"], "lift_z_m": float(fr["lift_z_m"]),
             "fork_x_mm": float(fr["fork_x_mm"])} for fr in (pp.get("frames") or [])]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--orders", type=Path, default=ROOT / "config/d_orders_30.json")
    parser.add_argument("--output", type=Path, default=ROOT / "outputs/a04_layer_delivery")
    parser.add_argument("--cargo", default=None,
                        help="只执行指定货物码的 1 单（单次取放演示），例如 AGV-BIN-006")
    parser.add_argument("--channel", choices=("a04", "arm"), default="a04",
                        help="a04=C 七相位主控+D 实际到位门控（默认）；arm=旧 pickplace_executor 通道")
    parser.add_argument("--mode", choices=("deposit", "retrieve", "both"), default="deposit",
                        help="放箱 / 取箱 / 先放后取（仅 a04 通道支持 retrieve）")
    args = parser.parse_args()
    cfg = json.loads(args.orders.read_text(encoding="utf-8-sig"))
    grid, res = load_world_map_rev2()
    if not isinstance(cfg.get("a04_shelf_access"), dict) or not cfg["a04_shelf_access"].get("enabled"):
        raise SystemExit("订单配置未启用 a04_shelf_access，请先按 A04 对接格重映射")
    orders = cfg["orders"]
    if args.cargo:
        if args.cargo not in orders:
            raise SystemExit(f"订单配置中不存在货物码：{args.cargo}")
        orders = {args.cargo: orders[args.cargo]}
    args.output.mkdir(parents=True, exist_ok=True)
    modes = ["deposit", "retrieve"] if args.mode == "both" else [args.mode]
    if args.channel == "arm":
        modes = ["deposit"]  # 旧通道只生成放箱帧

    all_frames, waypoints, missions = [], [], []
    total = len(orders) * len(modes)
    idx_run = 0
    for cargo, order in orders.items():
        cargo_img, _ = standard_image(cargo)
        arrival_img, _ = standard_image(order["target_qr"])
        goal_world = a03_image_cell_to_world(order["goal_cell"], len(grid))
        theta = float(order["goal_theta_rad"])
        target = cell_to_pose(goal_world, res, theta)
        for mode in modes:
            idx_run += 1
            result = run_delivery_task(cargo_img, arrival_img, cfg,
                                       channel=args.channel, a04_mode=mode)
            ae = result.get("a04_execution") or {}
            pp = result.get("pickplace_execution") or {}
            deploy = result.get("deploy_check") or {}
            track = result.get("track", [])
            last = track[-1] if track else None
            pos_err = (math.hypot(last["x_m"] - target.x_m, last["y_m"] - target.y_m)
                       if last else None)
            heading_err = abs(wrap_angle_deg(last["theta_rad"] - theta)) if last else None
            # 以真实到位姿态复核对接与层板/叉槽碰撞
            actual_pose = (Pose(last["x_m"], last["y_m"], last["theta_rad"])
                           if last else target)
            ok, audit_reason, audit = docking_audit(actual_pose, theta,
                                                    float(order["height_m"]))
            frames = _phase_frames(result, args.channel)
            if args.channel == "a04":
                gates_ok = bool(ae.get("all_gates_pass"))
                gate_reason = (ae.get("reason_code")
                               or (result.get("a04_check") or {}).get("reason"))
            else:
                gates_ok = bool(deploy.get("safe")) and bool(deploy.get("pickplace_ok"))
                gate_reason = deploy.get("pickplace_reason")
            t0 = last["time_s"] if last else 0.0
            start_row = len(all_frames)
            for idx, fr in enumerate(frames):
                phase = fr["phase"]
                # 层板/叉槽碰撞：仅叉齿入架的相位按实际到位几何判定
                collision = bool(phase in IN_SHELF_PHASES and not ok)
                all_frames.append({
                    "time_s": round(t0 + idx * 1.0, 4),
                    "cargo": cargo, "layer": order.get("layer"),
                    "shelf_id": order.get("shelf_id"),
                    "rack": order.get("rack"), "layer_code": order.get("layer_code"),
                    "channel": args.channel, "a04_mode": mode,
                    "x_m": round(actual_pose.x_m, 4), "y_m": round(actual_pose.y_m, 4),
                    "theta_rad": round(actual_pose.theta_rad, 6),
                    "lift_z_m": fr["lift_z_m"], "fork_x_mm": fr["fork_x_mm"],
                    "phase": phase,
                    "gate_ok": fr.get("gate_ok"),
                    "face_m": round(audit.get("face_m") or 0.0, 4),
                    "collision": collision,
                })
            new_frames = all_frames[start_row:]
            actual_docking = ae.get("actual_docking") or {}
            passed = (result["state"] == "DONE"
                      and gates_ok
                      and ok and pos_err is not None and pos_err <= 0.10
                      and heading_err is not None and heading_err <= 5.0
                      and not any(r["collision"] for r in track)
                      and not any(f["collision"] for f in new_frames))
            waypoints.append({
                "cargo": cargo, "target_qr": order["target_qr"],
                "channel": args.channel, "a04_mode": mode,
                "layer": order.get("layer"), "height_m": order["height_m"],
                "shelf_id": order.get("shelf_id"), "shelf_cell": order.get("shelf_cell"),
                "rack": order.get("rack"), "layer_code": order.get("layer_code"),
                "goal_cell_a03_image": order["goal_cell"],
                "goal_theta_rad": round(theta, 4),
                "face_m": round(audit.get("face_m") or 0.0, 4),
                "lift_mm": order.get("lift_mm"), "fork_x_mm": order.get("fork_x_mm"),
                "tine_tip_margin_mm": audit.get("tine_tip_margin_mm"),
                "tote_tip_margin_mm": audit.get("tote_tip_margin_mm"),
                "lateral_offset_mm": actual_docking.get("lateral_error_mm"),
                "state": result["state"], "reason": result.get("reason"),
                "gates_ok": gates_ok, "gate_reason": gate_reason,
                "position_error_m": round(pos_err, 6) if pos_err is not None else None,
                "heading_error_deg": round(heading_err, 4) if heading_err is not None else None,
                "collision_count": sum(1 for r in track if r["collision"]),
                "phases": len(frames), "passed": passed,
            })
            missions.append({
                "cargo": cargo, "channel": args.channel, "a04_mode": mode,
                "state": result["state"], "reason": result.get("reason"),
                "deploy_check": deploy, "pickplace_execution": pp,
                "a04_execution": ({"mode": ae.get("mode"), "phases": ae.get("phases"),
                                   "gates": ae.get("gates"),
                                   "all_gates_pass": ae.get("all_gates_pass"),
                                   "reason_code": ae.get("reason_code"),
                                   "actual_docking": ae.get("actual_docking"),
                                   "handoff_ok": (ae.get("handoff") or {}).get("handoff_ok")}
                                  if args.channel == "a04" else None),
            })
            print(f"[{idx_run:2d}/{total}] {cargo} {mode:8s} L{order.get('layer')} "
                  f"{order.get('shelf_id')} {result['state']} "
                  f"face={audit.get('face_m')}m lat={actual_docking.get('lateral_error_mm')}mm "
                  f"lift={order.get('lift_mm')}mm "
                  f"{'PASS' if passed else 'FAIL'}", flush=True)

    try:  # --orders 可能是相对当前目录的路径，不能直接 relative_to(ROOT)
        orders_file = str(args.orders.resolve().relative_to(ROOT)).replace("\\", "/")
    except ValueError:
        orders_file = str(args.orders).replace("\\", "/")
    summary = {
        "scope": "A04 六层货架分层存取软件门控与几何校核（A04 三维机构待 A 落地）",
        "channel": args.channel,
        "mode": args.mode,
        "orders_file": orders_file,
        "cargo_filter": args.cargo,
        "order_count": len(waypoints),
        "passed": sum(1 for w in waypoints if w["passed"]),
        "failed": sum(1 for w in waypoints if not w["passed"]),
        "layer_distribution": dict(sorted(Counter(w["layer"] for w in waypoints).items())),
        "shelf_distribution": dict(sorted(Counter(w["shelf_id"] for w in waypoints).items())),
        "mode_distribution": dict(sorted(Counter(w["a04_mode"] for w in waypoints).items())),
        "total_collisions": sum(w["collision_count"] for w in waypoints)
                            + sum(1 for f in all_frames if f["collision"]),
        "max_position_error_m": max((w["position_error_m"] for w in waypoints
                                     if w["position_error_m"] is not None), default=None),
        "max_heading_error_deg": max((w["heading_error_deg"] for w in waypoints
                                      if w["heading_error_deg"] is not None), default=None),
        "max_abs_lateral_offset_mm": max((abs(w["lateral_offset_mm"]) for w in waypoints
                                          if w["lateral_offset_mm"] is not None), default=None),
        "min_tine_tip_margin_mm": min((w["tine_tip_margin_mm"] for w in waypoints
                                       if w["tine_tip_margin_mm"] is not None), default=None),
        "all_passed": all(w["passed"] for w in waypoints) if waypoints else False,
    }
    (args.output / "mission.json").write_text(
        json.dumps({"summary": summary, "missions": missions, "frames": all_frames},
                   ensure_ascii=False, indent=2), encoding="utf-8")
    (args.output / "summary.json").write_text(
        json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8")
    _write_csv(args.output / "delivery_track.csv", all_frames)
    _write_csv(args.output / "delivery_waypoints.csv", waypoints)
    print("--- 汇总 ---")
    print(json.dumps(summary, ensure_ascii=False, indent=2))
    print(f"证据：{args.output / 'delivery_track.csv'} / {args.output / 'delivery_waypoints.csv'}")
    return 0 if summary["all_passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
