"""运行视觉误差接口评测，输出图像层偏差统计与代表性样本图。

运行：python tools/validate_d_visual_error.py
"""
import argparse
import csv
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from modules.d_visual_error import evaluate_visual_errors, shift_image, summarize
from modules.vision_evaluation import perturb_with_sensor, standard_image


def save_samples(out_dir, payload, threshold):
    """保存用于汇报展示的代表性失败/边界样本。"""
    import cv2

    samples = out_dir / "samples"
    samples.mkdir(parents=True, exist_ok=True)
    base, _ = standard_image(payload)
    items = [
        ("offset_right_0p40.png", shift_image(base, 0.40, 0.0)),
        ("offset_down_0p40.png", shift_image(base, 0.0, 0.40)),
        ("rotation_35.png", perturb_with_sensor(base, "P2", 35, 42)),
        ("occlusion_32.png", perturb_with_sensor(base, "D2_center_occlusion", 32, 42)),
        ("wrong_code.png", standard_image("STN-OTHER-01")[0]),
        ("known_bad_qr_RACK-B3-L6.png", standard_image("RACK-B3-L6")[0]),
    ]
    for name, image in items:
        ok, encoded = cv2.imencode(".png", image)
        if ok:
            encoded.tofile(str(samples / name))
    return [name for name, _ in items]


def render_markdown(summary, cases, samples):
    by_kind = summary["by_kind"]
    lines = [
        "# 视觉误差接口评测报告（图像层）",
        "",
        "> 仅测试图像层中心偏差门控与解码一致性，不推算物理距离与方向；"
        "待 A 确定相机安装位置、B 确定贴码位置后，再与 C 的控制器闭环联调。",
        "",
        f"- 目标码：`{summary['payload']}`，归一化偏差阈值 `max_offset_norm={summary['threshold']}`",
        f"- 用例总数：{summary['total_cases']}，综合判定：**{'PASS' if summary['passed'] else 'FAIL'}**",
        f"- 安全不变量：错误码放行 {summary['wrong_qr_leaks']}，超阈值放行 "
        f"{summary['offset_gate_violations']}，解码不符却放行 {summary['safety_violations']}",
        "",
        "## 分类统计",
        "",
        "| 类别 | 用例数 | 解码成功 | 中心门控放行 | 放行率 |",
        "|---|---:|---:|---:|---:|",
    ]
    for kind, stat in by_kind.items():
        lines.append(f"| `{kind}` | {stat['total']} | {stat['decoded']} | {stat['accepted']} | "
                     f"{stat['accepted'] / stat['total']:.1%} |")
    lines += ["", "## 关键边界与观察", ""]
    for row in cases:
        if row["kind"] == "wrong_qr":
            lines.append(f"- 错误码 `{row['value']}`：解码 `{row['actual_content']}`"
                         f"（`{row['decode_reason']}`），门控 `{row['alignment_reason']}`，"
                         f"放行 `{row['accepted']}`。")
    bad = summary.get("known_bad_qr")
    if bad:
        lines.append(f"- 已知漏检码 `RACK-B3-L6`：现有 version=1 标准图下 OpenCV "
                     f"`{bad['decode_reason']}`，已正确拒绝放行；不属于门控阈值问题，"
                     "待 B/D 复核编码与生成参数，未改动冻结的 `decode_qr`。")
    lines += ["", "## 后续联调条件", "",
              "1. A 确认相机安装高度、俯角与机构展开包络；",
              "2. B 确认三类码贴附位置与工作距离；",
              "3. D 在图像偏差基础上增加距离与方向估计，与 C 的跟踪控制器形成连续视觉闭环。",
              "", "## 展示样本", ""]
    for name in samples:
        lines.append(f"- `samples/{name}`")
    return "\n".join(lines) + "\n"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--threshold", type=float, default=0.15)
    parser.add_argument("--payload", default="RACK-A1-L1")
    parser.add_argument("--output", type=Path, default=ROOT / "outputs/d_visual_error")
    args = parser.parse_args()
    if not 0 <= args.threshold <= 1:
        parser.error("--threshold 须在 0 到 1 之间")
    result = evaluate_visual_errors(args.threshold, args.payload)
    cases = result["cases"]
    summary = summarize(args.threshold, args.payload, cases)
    args.output.mkdir(parents=True, exist_ok=True)
    (args.output / "summary.json").write_text(
        json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8")
    with (args.output / "cases.csv").open("w", encoding="utf-8-sig", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(cases[0].keys()))
        writer.writeheader()
        writer.writerows(cases)
    samples = save_samples(args.output, args.payload, args.threshold)
    (args.output / "report.md").write_text(render_markdown(summary, cases, samples),
                                           encoding="utf-8")
    print(json.dumps(summary, ensure_ascii=False, indent=2))
    return 0 if summary["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
