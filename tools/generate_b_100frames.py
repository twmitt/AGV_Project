"""D5 产出：生成 100 帧二维码扰动测试集，并统计亮度/角度识别率。

分工口径（九天计划 D5）：B 负责生成图像与亮度/角度测试，D 负责识别统计。
口径沿用 D4：标准图来自 modules.vision_evaluation.standard_image，
扰动调用 modules.image_disturbance.disturb_image，固定 seed=42 可复现。
写入用 imencode + tofile 兼容中文路径。
"""
import argparse
import csv
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

import cv2
from modules.vision_evaluation import standard_image, GRADIENTS
from modules.image_disturbance import disturb_image
from modules.vision import decode_qr

SEED = 42
OUT = ROOT / "data" / "qr_dataset_100"

KEYS = {
    "P1": "brightness",
    "P2": "angle_deg",
    "P5_gaussian": "blur_kernel",
    "D2_center_occlusion": "occlusion_px",
}
NAMES = {
    "P1": "brightness",
    "P2": "rotation",
    "P5_gaussian": "blur",
    "D2_center_occlusion": "occlusion",
}
# 100 帧配额：突出亮度与角度（D5 重点），兼顾模糊与遮挡。
QUOTA = {
    "P1": 30,                 # 5 档 × 6
    "P2": 35,                 # 7 档 × 5
    "P5_gaussian": 20,        # 3 档（7/7/6）
    "D2_center_occlusion": 15,  # 3 档 × 5
}


def save_png(image, path):
    ok, buf = cv2.imencode(".png", image)
    if not ok:
        raise IOError(f"编码失败: {path}")
    buf.tofile(str(path))


def build_plan():
    """按配额把每帧分配到具体扰动类型与梯度值，轮转覆盖全部梯度。"""
    plan = []
    for kind, total in QUOTA.items():
        values = GRADIENTS[kind]
        for i in range(total):
            plan.append((kind, values[i % len(values)]))
    # 交错的确定性顺序：让四类扰动与亮度/角度梯度均匀铺开
    order = []
    buckets = {kind: [p for p in plan if p[0] == kind] for kind in QUOTA}
    idx = {kind: 0 for kind in QUOTA}
    kinds = list(QUOTA)
    while len(order) < len(plan):
        for kind in kinds:
            if idx[kind] < len(buckets[kind]):
                order.append(buckets[kind][idx[kind]])
                idx[kind] += 1
    return order


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--seed", type=int, default=SEED)
    parser.add_argument("--output-dir", type=Path, default=OUT)
    args = parser.parse_args()
    out = args.output_dir
    out.mkdir(parents=True, exist_ok=True)

    plan = build_plan()
    rows = []
    for i, (kind, value) in enumerate(plan):
        payload = f"AGV-BIN-{i + 1:03d}"
        base, _ = standard_image(payload)
        key = KEYS[kind]
        name = NAMES[kind]
        image = disturb_image(base, seed=args.seed + i, **{key: value})
        vstr = str(value).replace(".", "p").replace("-", "m")
        filename = f"frame_{i:03d}_{name}_{vstr}.png"
        save_png(image, out / filename)

        result = decode_qr(image)  # 传 ndarray，规避中文路径 imread 问题
        rows.append({
            "frame": i,
            "filename": filename,
            "type": kind,
            "name": name,
            "param": key,
            "value": value,
            "seed": args.seed + i,
            "expected": payload,
            "success": bool(result["success"] and result["content"] == payload),
            "reason": result["reason"],
        })

    with (out / "labels.csv").open("w", encoding="utf-8-sig", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)

    # 按类型 / 按梯度 / 亮度角度专项统计
    by_type = {}
    by_gradient = {}
    for r in rows:
        by_type.setdefault(r["type"], []).append(r["success"])
        by_gradient.setdefault((r["type"], r["value"]), []).append(r["success"])
    summary = {
        "generator": "tools/generate_b_100frames.py",
        "seed": args.seed,
        "standard_image": "modules.vision_evaluation.standard_image",
        "disturbance_impl": "modules.image_disturbance.disturb_image",
        "gradients": GRADIENTS,
        "quota": QUOTA,
        "count": len(rows),
        "overall_success_rate": sum(r["success"] for r in rows) / len(rows),
        "by_type": {k: {"count": len(v), "success_rate": sum(v) / len(v)}
                    for k, v in by_type.items()},
        "by_gradient": [
            {"type": k[0], "value": k[1], "count": len(v),
             "correct": sum(v), "success_rate": sum(v) / len(v)}
            for k, v in sorted(by_gradient.items())
        ],
    }
    (out / "manifest.json").write_text(
        json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8")

    print(f"生成 {len(rows)} 帧，总识别率 {summary['overall_success_rate']:.1%}")
    for kind, stat in summary["by_type"].items():
        print(f"  {kind} ({NAMES[kind]}): {stat['count']} 帧，识别率 {stat['success_rate']:.1%}")


if __name__ == "__main__":
    main()
