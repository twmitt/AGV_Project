"""多订单回归：随机抽取假设订单表，逐单核对派单、可达、避障、到站码与高度。

运行：python tools/validate_d_multi_order.py
随机的是测试订单，不改变任何真实货物目的地；异常注入单独计组，不混入正常通过率。
"""
import argparse
import csv
import json
import math
import random
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from modules.contracts import cell_to_pose
from modules.d_a03_planning import a03_image_cell_to_world
from modules.d_a04_docking import load_world_map_rev2
from modules.d_body_safety import swept_circle_clear
from modules.d_delivery_task import run_delivery_task
from modules.d_unified_report import build_summary, wrap_angle_deg
from modules.d_visual_gate import height_allowed
from modules.map_model import map_inflate
from modules.vision_evaluation import standard_image

CHECKS = ("correct_dispatch", "route_reachable", "body_no_collision",
          "arrival_qr_ok", "height_compliant")


def _mask_ok(path, inflated):
    return bool(path) and all(0 <= y < len(inflated) and 0 <= x < len(inflated[y])
                              and inflated[y][x] == 0 for x, y in path)


def _body_ok(track, grid, res, radius, inflated):
    if not track:
        return False
    previous = None
    for row in track:
        x, y = int(row["x_m"] // res), int(row["y_m"] // res)
        if not (0 <= y < len(inflated) and 0 <= x < len(inflated[y])
                and inflated[y][x] == 0 and not row["collision"]):
            return False
        pose = cell_to_pose((x, y), res)
        if not swept_circle_clear(grid, res, radius, pose, pose):
            return False
        if previous is not None:
            a = type(pose)(previous["x_m"], previous["y_m"], previous["theta_rad"])
            b = type(pose)(row["x_m"], row["y_m"], row["theta_rad"])
            if not swept_circle_clear(grid, res, radius, a, b):
                return False
        previous = row
    return True


def evaluate_order(cargo, order, config, grid, inflated, res, radius, report_dir=None):
    """执行单笔订单并核对六项要求。"""
    cargo_img, _ = standard_image(cargo)
    arrival_img, _ = standard_image(order["target_qr"])
    result = run_delivery_task(cargo_img, arrival_img, config, report_dir=report_dir)
    path, track = result.get("path", []), result.get("track", [])
    visual = result.get("visual_check") or {}
    deploy = result.get("deploy_check") or {}
    goal = order["goal_cell"]
    # 订单表存 A03 图像坐标，规划/仿真统一用世界坐标。
    goal_world = a03_image_cell_to_world(goal, len(grid))
    theta = order["goal_theta_rad"]
    target = cell_to_pose(goal_world, res, theta)
    pos_err = heading_err = None
    if track:
        last = track[-1]
        pos_err = math.hypot(last["x_m"] - target.x_m, last["y_m"] - target.y_m)
        heading_err = abs(wrap_angle_deg(last["theta_rad"] - theta))
    checks = {
        "correct_dispatch": (result.get("cargo") == cargo
                             and cargo in config["orders"]),
        "route_reachable": _mask_ok(path, inflated),
        "body_no_collision": _body_ok(track, grid, res, radius, inflated),
        "arrival_qr_ok": bool(visual.get("ok")) and visual.get("content") == order["target_qr"],
        "height_compliant": height_allowed(order.get("height_m"), config.get("mechanism_limits")),
    }
    passed = (result["state"] == "DONE" and bool(deploy.get("safe"))
              and pos_err is not None and pos_err <= 0.10
              and heading_err is not None and heading_err <= 5.0
              and all(checks.values()))
    return {
        "cargo": cargo,
        "target_qr": order["target_qr"],
        "goal_cell_a03_image": list(goal),
        "height_m": order["height_m"],
        "state": result["state"],
        "reason": result.get("reason"),
        "path_points": len(path),
        "planned_distance_m": round(max(0, len(path) - 1) * res, 4),
        "track_samples": len(track),
        "drive_time_s": track[-1]["time_s"] if track else None,
        "collision_count": sum(1 for row in track if row["collision"]),
        "position_error_m": round(pos_err, 6) if pos_err is not None else None,
        "heading_error_deg": round(heading_err, 4) if heading_err is not None else None,
        "visual_reason": visual.get("reason"),
        "deploy_reason": deploy.get("reason"),
        "checks": checks,
        "passed": passed,
        "result": result,
    }


def inject_faults(config, grid, inflated, res, radius, sample_cargo, out_dir):
    """四类异常注入：正常订单不得误放行，必须进入 SAFE_STOP 且不 DROP。"""
    base = dict(config["orders"][sample_cargo])
    cases = []
    definitions = [
        ("wrong_arrival_qr", lambda cfg, order: ("STN-OTHER-01", "payload_mismatch")),
        ("height_out_of_range", lambda cfg, order: (order["target_qr"], "height_out_of_range")),
        ("destination_unreachable", lambda cfg, order: (order["target_qr"], "destination_unreachable")),
        ("destination_not_found", lambda cfg, order: (order["target_qr"], "destination_not_found")),
        ("known_bad_qr", lambda cfg, order: ("RACK-B3-L6", "decode_failed")),
    ]
    for name, setup in definitions:
        cfg = json.loads(json.dumps(config, ensure_ascii=False))
        order = dict(base)
        if name == "height_out_of_range":
            order["height_m"] = 2.0
        elif name == "destination_unreachable":
            order["goal_cell"] = [0, 0]
        cfg["orders"][sample_cargo] = order
        target_qr, expected_reason = setup(cfg, order)
        if name == "destination_not_found":
            cargo_img, _ = standard_image("AGV-BIN-999")
        else:
            cargo_img, _ = standard_image(sample_cargo)
        arrival_img, _ = standard_image(target_qr)
        result = run_delivery_task(cargo_img, arrival_img, cfg,
                                   report_dir=out_dir / "faults" / name)
        has_drop = "DROP" in [row["state"] for row in result["logs"]]
        ok = (result["state"] == "SAFE_STOP"
              and result.get("reason") == expected_reason and not has_drop)
        cases.append({"case": name, "expected_reason": expected_reason,
                      "state": result["state"], "reason": result.get("reason"),
                      "drop_executed": has_drop, "passed": ok})
    return cases


def write_csv(path, rows):
    with path.open("w", encoding="utf-8-sig", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)


def render_markdown(summary, cases, faults):
    lines = [
        "# 多订单回归测试报告",
        "",
        "> 订单表为教学假设，随机抽取的是测试订单，不代表真实货物目的地；"
        "正式对应表与机构可达范围待组长与 A 确认。",
        "",
        f"- 订单总数：{summary['orders_total']}，本次抽取：{summary['sample_count']}，"
        f"通过：{summary['passed']}，失败：{summary['failed']}，通过率：{summary['pass_rate']:.1%}",
        f"- 规划距离合计：{summary['total_planned_distance_m']:.2f} m，"
        f"累计碰撞：{summary['total_collisions']}，"
        f"最大终点位置误差：{summary['max_position_error_m']} m，"
        f"最大航向误差：{summary['max_heading_error_deg']}°",
        "",
        "## 六项核对通过率",
        "",
        "| 核对项 | 通过数 | 总数 |",
        "|---|---:|---:|",
    ]
    for name in CHECKS:
        lines.append(f"| `{name}` | {summary['check_pass_counts'][name]} | {summary['sample_count']} |")
    lines += ["", "## 异常注入（须 SAFE_STOP 且不得执行 DROP）", "",
              "| 场景 | 期望原因 | 实际状态 | 实际原因 | 执行投递 | 判定 |",
              "|---|---|---|---|---|---|"]
    for row in faults:
        lines.append(f"| `{row['case']}` | `{row['expected_reason']}` | {row['state']} | "
                     f"`{row['reason']}` | {row['drop_executed']} | "
                     f"{'PASS' if row['passed'] else 'FAIL'} |")
    lines += ["", "## 逐单明细", "",
              "| 货物码 | 目标码 | 目标格(A03图) | 高度(m) | 状态 | 距离(m) | 碰撞 | 位置误差(m) | 判定 |",
              "|---|---|---|---|---|---:|---:|---:|---|"]
    for row in cases:
        lines.append(f"| `{row['cargo']}` | `{row['target_qr']}` | {row['goal_cell_a03_image']} | "
                     f"{row['height_m']} | {row['state']} | {row['planned_distance_m']:.2f} | "
                     f"{row['collision_count']} | {row['position_error_m']} | "
                     f"{'PASS' if row['passed'] else 'FAIL'} |")
    lines += ["", "## 边界说明", "",
              "- 本回归是单订单依次执行的统计验证，不等同于多订单连续投递的最终统一测试；"
              "后者需待 A 的小车设计、B 的贴码位置及完整流程确定后统一开展。",
              "- 视觉仅做图像层中心偏差门控，不含物理距离与方向估计，未与 C 构成连续视觉闭环。"]
    return "\n".join(lines) + "\n"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--orders", type=Path, default=ROOT / "config/d_orders_30.json")
    parser.add_argument("--count", type=int, default=30)
    parser.add_argument("--seed", type=int, default=20261229)
    parser.add_argument("--output", type=Path, default=ROOT / "outputs/d_multi_order")
    args = parser.parse_args()
    if not args.orders.is_file():
        raise SystemExit(f"订单表不存在：{args.orders}，请先运行 tools/generate_d_orders_30.py")
    config = json.loads(args.orders.read_text(encoding="utf-8-sig"))
    orders = config["orders"]
    count = min(args.count, len(orders))
    rng = random.Random(args.seed)
    selected = rng.sample(list(orders), count)
    grid, res = load_world_map_rev2()
    inflated = map_inflate(grid, 2)
    radius = 0.40
    args.output.mkdir(parents=True, exist_ok=True)

    cases = []
    for idx, cargo in enumerate(selected, 1):
        show_report = (args.output / "cases" / cargo) if idx == 1 else None
        row = evaluate_order(cargo, orders[cargo], config, grid, inflated, res,
                             radius, report_dir=show_report)
        if not row["passed"]:
            row = evaluate_order(cargo, orders[cargo], config, grid, inflated, res,
                                 radius, report_dir=args.output / "cases" / cargo)
        cases.append({k: v for k, v in row.items() if k != "result"})
        print(f"[{idx:2d}/{count}] {cargo} -> {orders[cargo]['target_qr']} "
              f"{row['state']} {'PASS' if row['passed'] else 'FAIL'}", flush=True)
    faults = inject_faults(config, grid, inflated, res, radius, selected[0], args.output)
    check_counts = {name: sum(1 for row in cases if row["checks"][name])
                    for name in CHECKS}
    passed = sum(1 for row in cases if row["passed"])
    summary = {
        "scope": "教学假设订单的多订单回归；非正式订单表，非连续投递最终统一测试",
        "orders_file": str(args.orders.relative_to(ROOT)).replace("\\", "/"),
        "seed": args.seed,
        "orders_total": len(orders),
        "sample_count": len(cases),
        "passed": passed,
        "failed": len(cases) - passed,
        "pass_rate": passed / len(cases) if cases else 0.0,
        "check_pass_counts": check_counts,
        "total_planned_distance_m": round(sum(r["planned_distance_m"] for r in cases), 4),
        "total_collisions": sum(r["collision_count"] for r in cases),
        "max_position_error_m": max((r["position_error_m"] for r in cases
                                     if r["position_error_m"] is not None), default=None),
        "max_heading_error_deg": max((r["heading_error_deg"] for r in cases
                                      if r["heading_error_deg"] is not None), default=None),
        "fault_injection": faults,
        "fault_injection_passed": sum(1 for f in faults if f["passed"]),
        "all_passed": passed == len(cases) and all(f["passed"] for f in faults),
    }
    (args.output / "summary.json").write_text(
        json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8")
    write_csv(args.output / "orders.csv", cases)
    (args.output / "report.md").write_text(render_markdown(summary, cases, faults),
                                           encoding="utf-8")
    print(f"完成：{passed}/{len(cases)} 通过，异常注入 "
          f"{summary['fault_injection_passed']}/{len(faults)} 通过 -> {args.output}")
    return 0 if summary["all_passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
