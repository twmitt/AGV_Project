"""A04-L 分层存取统一仿真入口。无参数运行明确标注的教学演示。"""
import argparse
import json
from pathlib import Path

from modules.d_delivery_task import run_delivery_task
from modules.vision_evaluation import standard_image

ROOT = Path(__file__).resolve().parent


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, help="订单、机构范围和视觉阈值 JSON")
    parser.add_argument("--cargo-image", type=Path, help="取货时的货物码图像")
    parser.add_argument("--arrival-image", type=Path, help="到站目标码图像")
    parser.add_argument("--demo", action="store_true", help="使用教学假设订单与合成图像")
    parser.add_argument("--output", type=Path, default=ROOT / "outputs/unified_delivery")
    parser.add_argument("--channel", choices=("a04", "arm"), default="a04",
                        help="a04=七相位主控+分层对接门控（默认）；arm=旧通道回归")
    args = parser.parse_args()
    demo = args.demo or not any((args.config, args.cargo_image, args.arrival_image))
    if demo and any((args.config, args.cargo_image, args.arrival_image)):
        parser.error("演示模式不能与外部订单或图像混用")
    if demo:
        print("教学仿真：订单、机构范围、视觉阈值和图像均为示例。")
        config = json.loads((ROOT / "config/d_delivery_example.json").read_text(encoding="utf-8"))
        cargo = standard_image("AGV-BIN-001")[0]
        # 到站目标码按 B 的 D6 规范为货物码（cargo），与 base.png 一致；
        # 从订单表读取，避免在入口处硬编码码值。
        demo_target = next(iter(config["orders"].values()))["target_qr"]
        arrival = standard_image(demo_target)[0]
    else:
        if not all((args.config, args.cargo_image, args.arrival_image)):
            parser.error("自定义任务需要 --config、--cargo-image 和 --arrival-image")
        config = json.loads(args.config.read_text(encoding="utf-8-sig"))
        cargo, arrival = args.cargo_image, args.arrival_image
    result = run_delivery_task(cargo, arrival, config, report_dir=args.output,
                               channel=args.channel)
    args.output.mkdir(parents=True, exist_ok=True)
    (args.output / "mission.json").write_text(
        json.dumps(result, ensure_ascii=False, indent=2), encoding="utf-8")
    print("state =", result["state"], "reason =", result["reason"])
    summary = result.get("summary") or {}
    if summary:
        plan, motion, mech = summary["planning"], summary["motion"], summary["mechanism"]
        print(f"规划距离 = {plan['planned_distance_m']:.2f} m，规划耗时 = {plan['planning_time_ms']:.4f} ms，"
              f"行驶耗时 = {motion['drive_time_s']:.2f} s，碰撞 = {motion['collision_count']}")
        print(f"终点误差 = {motion['position_error_m']} m / {motion['heading_error_deg']}°，"
              f"机构 = {mech['release_decision']}（{mech['release_reason']}）")
        print("统一判定 =", "PASS" if summary["passed"] else "FAIL")
    print("结果目录", args.output)
    # 退出码同时反映统一判定：DONE 但存在核对项 FAIL 时不应视为成功。
    passed = summary.get("passed") if summary else None
    return 0 if result["state"] == "DONE" and passed is not False else 1


if __name__ == "__main__":
    raise SystemExit(main())
