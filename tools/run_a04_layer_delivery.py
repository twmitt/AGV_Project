"""A04 六层货架分层存取端到端证据脚本（D 侧）。

逐单调用主线 run_delivery_task，核对"合规对接格 → 按层举升 → 校码 → 伸叉 →
落箱 → 空叉收回"的软件门控，并输出含 lift_z_m / fork_x_mm / phase 的真实
对接证据帧。注意：本脚本验证的是软件门控与几何校核，A04 三维机构解耦、
层板叉槽与力学校核仍待 A 落地。

运行：python tools/run_a04_layer_delivery.py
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

from modules.contracts import cell_to_pose
from modules.d_a04_docking import A04_SPEC, docking_audit
from modules.d_a03_planning import a03_image_cell_to_world, load_world_map
from modules.d_delivery_task import run_delivery_task
from modules.d_unified_report import wrap_angle_deg
from modules.vision_evaluation import standard_image


def _write_csv(path, rows):
    if not rows:
        return
    with path.open("w", encoding="utf-8-sig", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--orders", type=Path, default=ROOT / "config/d_orders_30.json")
    parser.add_argument("--output", type=Path, default=ROOT / "outputs/a04_layer_delivery")
    parser.add_argument("--cargo", default=None,
                        help="只执行指定货物码的 1 单（单次取放演示），例如 AGV-BIN-006")
    args = parser.parse_args()
    cfg = json.loads(args.orders.read_text(encoding="utf-8-sig"))
    grid, res = load_world_map()
    if not isinstance(cfg.get("a04_shelf_access"), dict) or not cfg["a04_shelf_access"].get("enabled"):
        raise SystemExit("订单配置未启用 a04_shelf_access，请先按 A04 对接格重映射")
    orders = cfg["orders"]
    if args.cargo:
        if args.cargo not in orders:
            raise SystemExit(f"订单配置中不存在货物码：{args.cargo}")
        orders = {args.cargo: orders[args.cargo]}
    args.output.mkdir(parents=True, exist_ok=True)

    all_frames, waypoints, missions = [], [], []
    for idx_order, (cargo, order) in enumerate(orders.items(), start=1):
        cargo_img, _ = standard_image(cargo)
        arrival_img, _ = standard_image(order["target_qr"])
        result = run_delivery_task(cargo_img, arrival_img, cfg)
        pp = result.get("pickplace_execution") or {}
        deploy = result.get("deploy_check") or {}
        goal_world = a03_image_cell_to_world(order["goal_cell"], len(grid))
        theta = float(order["goal_theta_rad"])
        target = cell_to_pose(goal_world, res, theta)
        track = result.get("track", [])
        last = track[-1] if track else None
        pos_err = (math.hypot(last["x_m"] - target.x_m, last["y_m"] - target.y_m)
                   if last else None)
        heading_err = abs(wrap_angle_deg(last["theta_rad"] - theta)) if last else None
        # 以真实到位姿态复核对接与层板/叉槽碰撞
        from modules.contracts import Pose
        actual_pose = Pose(last["x_m"], last["y_m"], last["theta_rad"]) if last else target
        ok, reason, audit = docking_audit(actual_pose, theta, float(order["height_m"]))
        frames = pp.get("frames") or audit.get("frames") or []
        t0 = last["time_s"] if last else 0.0
        for idx, fr in enumerate(frames):
            phase = fr["phase"]
            lift_z = float(fr["lift_z_m"])
            fork_x = float(fr["fork_x_mm"])
            # 层板/叉槽碰撞：仅 FORK/LOWER/RETRACT 相位叉齿进入货架，按实际面距校核
            in_shelf = phase in ("FORK", "LOWER", "RETRACT")
            collision = bool(in_shelf and not ok)
            all_frames.append({
                "time_s": round(t0 + idx * 1.0, 4),
                "cargo": cargo, "layer": order.get("layer"),
                "shelf_id": order.get("shelf_id"),
                "x_m": round(actual_pose.x_m, 4), "y_m": round(actual_pose.y_m, 4),
                "theta_rad": round(actual_pose.theta_rad, 6),
                "lift_z_m": lift_z, "fork_x_mm": fork_x, "phase": phase,
                "face_m": round(audit.get("face_m") or 0.0, 4),
                "collision": collision,
            })
        passed = (result["state"] == "DONE"
                  and bool(deploy.get("safe"))
                  and bool(deploy.get("pickplace_ok"))
                  and ok and pos_err is not None and pos_err <= 0.10
                  and heading_err is not None and heading_err <= 5.0
                  and not any(r["collision"] for r in track)
                  and not any(f["collision"] for f in all_frames[-len(frames):] if frames))
        waypoints.append({
            "cargo": cargo, "target_qr": order["target_qr"],
            "layer": order.get("layer"), "height_m": order["height_m"],
            "shelf_id": order.get("shelf_id"), "shelf_cell": order.get("shelf_cell"),
            "goal_cell_a03_image": order["goal_cell"],
            "goal_theta_rad": round(theta, 4),
            "face_m": round(audit.get("face_m") or 0.0, 4),
            "lift_mm": order.get("lift_mm"), "fork_x_mm": order.get("fork_x_mm"),
            "tine_tip_margin_mm": audit.get("tine_tip_margin_mm"),
            "tote_tip_margin_mm": audit.get("tote_tip_margin_mm"),
            "state": result["state"], "reason": result.get("reason"),
            "pickplace_ok": bool(deploy.get("pickplace_ok")),
            "pickplace_reason": deploy.get("pickplace_reason"),
            "position_error_m": round(pos_err, 6) if pos_err is not None else None,
            "heading_error_deg": round(heading_err, 4) if heading_err is not None else None,
            "collision_count": sum(1 for r in track if r["collision"]),
            "phases": len(frames), "passed": passed,
        })
        missions.append({"cargo": cargo, "state": result["state"],
                         "reason": result.get("reason"),
                         "deploy_check": deploy, "pickplace_execution": pp})
        print(f"[{idx_order:2d}/{len(orders)}] {cargo} L{order.get('layer')} "
              f"{order.get('shelf_id')} {result['state']} "
              f"face={audit.get('face_m')}m lift={order.get('lift_mm')}mm "
              f"{'PASS' if passed else 'FAIL'}", flush=True)

    try:  # --orders 可能是相对当前目录的路径，不能直接 relative_to(ROOT)
        orders_file = str(args.orders.resolve().relative_to(ROOT)).replace("\\", "/")
    except ValueError:
        orders_file = str(args.orders).replace("\\", "/")
    summary = {
        "scope": "A04 六层货架分层存取软件门控与几何校核（A04 三维机构待 A 落地）",
        "orders_file": orders_file,
        "cargo_filter": args.cargo,
        "order_count": len(waypoints),
        "passed": sum(1 for w in waypoints if w["passed"]),
        "failed": sum(1 for w in waypoints if not w["passed"]),
        "layer_distribution": dict(sorted(Counter(w["layer"] for w in waypoints).items())),
        "shelf_distribution": dict(sorted(Counter(w["shelf_id"] for w in waypoints).items())),
        "total_collisions": sum(w["collision_count"] for w in waypoints)
                            + sum(1 for f in all_frames if f["collision"]),
        "max_position_error_m": max((w["position_error_m"] for w in waypoints
                                     if w["position_error_m"] is not None), default=None),
        "max_heading_error_deg": max((w["heading_error_deg"] for w in waypoints
                                      if w["heading_error_deg"] is not None), default=None),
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
