"""按 B 的扰动梯度生成至少 100 帧并评测。"""
import argparse
import csv
import json
from pathlib import Path

import cv2
import numpy as np
from modules.vision import decode_qr
from modules.vision_evaluation import GRADIENTS, standard_image, perturb, perturb_with_sensor


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--frames", type=int, default=120)
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--source", choices=["sensor", "reference"], default="sensor",
                        help="sensor 调用 B 的函数，reference 使用 D 的历史实现")
    parser.add_argument("--output-dir", type=Path, help="结果目录")
    args = parser.parse_args()
    if args.frames < 100:
        parser.error("至少需要 100 帧")
    out = args.output_dir or (Path(__file__).resolve().parent / "outputs" /
                              ("vision_sensor" if args.source == "sensor" else "vision_reference"))
    out.mkdir(parents=True, exist_ok=True)
    cases = [(kind, value) for kind, values in GRADIENTS.items() for value in values]
    rng = np.random.default_rng(args.seed)
    rows = []
    for i in range(args.frames):
        # 每轮覆盖全部梯度，轮内打乱顺序。每张图仅施加一个因素。
        if i % len(cases) == 0:
            order = rng.permutation(len(cases))
        kind, value = cases[int(order[i % len(cases)])]
        payload = f"AGV-BIN-{i+1:03d}"
        base, box = standard_image(payload)
        if args.source == "sensor":
            image = perturb_with_sensor(base, kind, value, args.seed + i)
        else:
            image = perturb(base, kind, value, args.seed + i, box)
        result = decode_qr(image)
        filename = f"frame_{i:03d}.png"
        ok, encoded = cv2.imencode(".png", image)
        if not ok:
            raise RuntimeError("图像编码失败")
        encoded.tofile(str(out / filename))
        rows.append({"frame": i, "kind": kind, "value": value, "seed": args.seed + i,
                     "expected": payload,
                     "success": bool(result["success"] and result["content"] == payload),
                     "content": result["content"], "reason": result["reason"], "image": filename})
    groups = {}
    for row in rows:
        key = row["kind"]
        groups.setdefault(key, []).append(row["success"])
    summary = {key: {"count": len(values), "success_rate": sum(values) / len(values)}
               for key, values in groups.items()}
    by_value = {}
    for row in rows:
        key = (row["kind"], row["value"])
        by_value.setdefault(key, []).append(row["success"])
    gradient_rows = [{"kind": kind, "value": value, "count": len(values),
                      "correct": sum(values), "success_rate": sum(values) / len(values)}
                     for (kind, value), values in sorted(by_value.items())]
    with (out / "gradient_summary.csv").open("w", encoding="utf-8-sig", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=["kind", "value", "count", "correct", "success_rate"])
        writer.writeheader()
        writer.writerows(gradient_rows)
    rate = sum(row["success"] for row in rows) / len(rows)
    (out / "qr_decode.json").write_text(json.dumps(
        {"source": args.source, "seed": args.seed, "success_rate": rate, "by_type": summary,
         "by_gradient": gradient_rows, "frames": rows},
        ensure_ascii=False, indent=2), encoding="utf-8")
    print(f"{len(rows)} 帧，正确识别率 {rate:.1%}，结果见 {out}")


if __name__ == "__main__":
    main()
