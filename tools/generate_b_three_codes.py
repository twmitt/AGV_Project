"""D6 产出：三类二维码样例与扰动识别验证（B 侧，本地产出未入库）。

三类码共用同一相机/同一套解码逻辑，按前缀路由：
  AGV-BIN-NNN   货物码（保留 D2/D5 原有格式）
  LMK-xxx       地标码（引导小车定位/位姿）
  RACK-A1-L6    货架码（目标货架与层位）

复用 standard_image / disturb_image / decode_qr，固定 seed 可复现，
沿用 D2 四类扰动梯度（亮度/角度/模糊/遮挡），写入用 imencode+tofile 兼容中文路径。
相机内参/工作距离待 A 定安装高度后重算，本脚本只验证编码与解码鲁棒性。
"""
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
OUT = ROOT / "data" / "qr_dataset_three"

# 三类码各 3 个代表样例
PAYLOADS = {
    "cargo": ["AGV-BIN-001", "AGV-BIN-002", "AGV-BIN-003"],
    "landmark": ["LMK-A01", "LMK-G01", "LMK-S01"],
    "shelf": ["RACK-A1-L1", "RACK-B2-L3", "RACK-A3-L6"],
}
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
# 每类每扰动梯度各 1 帧，共 3类 × 3样例 × (5+7+3+3) = 162 帧
QUOTA = {k: GRADIENTS[k] for k in KEYS}


def save_png(image, path):
    ok, buf = cv2.imencode(".png", image)
    if not ok:
        raise IOError(f"编码失败: {path}")
    buf.tofile(str(path))


def route(payload):
    """按前缀判定类别，验证一套解码逻辑可区分三类。"""
    if payload.startswith("AGV-BIN-"):
        return "cargo"
    if payload.startswith("LMK-"):
        return "landmark"
    if payload.startswith("RACK-"):
        return "shelf"
    return "unknown"


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    rows = []
    idx = 0
    for category, payloads in PAYLOADS.items():
        for payload in payloads:
            # 标准样例图（清晰，供 A 贴码参考）
            base, _ = standard_image(payload)
            save_png(base, OUT / f"sample_{category}_{payload.replace('-', '_')}.png")
            for kind, values in QUOTA.items():
                key = KEYS[kind]
                name = NAMES[kind]
                for value in values:
                    image = disturb_image(base, seed=SEED + idx, **{key: value})
                    vstr = str(value).replace(".", "p").replace("-", "m")
                    filename = f"frame_{idx:03d}_{category}_{name}_{vstr}.png"
                    save_png(image, OUT / filename)
                    result = decode_qr(image)
                    content = result.get("content", "") if result["success"] else ""
                    ok = bool(content == payload)
                    rows.append({
                        "frame": idx,
                        "filename": filename,
                        "category": category,
                        "type": kind,
                        "param": key,
                        "value": value,
                        "seed": SEED + idx,
                        "expected": payload,
                        "decoded": content,
                        "route": route(content) if content else "",
                        "success": ok,
                        "route_ok": ok and route(content) == category,
                        "reason": result["reason"],
                    })
                    idx += 1

    with (OUT / "labels.csv").open("w", encoding="utf-8-sig", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)

    by_cat = {}
    by_type = {}
    for r in rows:
        by_cat.setdefault(r["category"], []).append(r["success"])
        by_type.setdefault(r["type"], []).append(r["success"])
    summary = {
        "generator": "tools/generate_b_three_codes.py",
        "spec": "docs/D6_三类二维码编码规范.md",
        "seed": SEED,
        "count": len(rows),
        "overall_success_rate": sum(r["success"] for r in rows) / len(rows),
        "overall_route_rate": sum(r["route_ok"] for r in rows) / len(rows),
        "by_category": {k: {"count": len(v), "success_rate": sum(v) / len(v)}
                        for k, v in by_cat.items()},
        "by_type": {k: {"count": len(v), "success_rate": sum(v) / len(v)}
                    for k, v in by_type.items()},
    }
    (OUT / "manifest.json").write_text(
        json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8")

    print(f"生成 {len(rows)} 帧，总识别率 {summary['overall_success_rate']:.1%}，"
          f"前缀路由正确率 {summary['overall_route_rate']:.1%}")
    for cat, stat in summary["by_category"].items():
        print(f"  {cat}: {stat['count']} 帧，识别率 {stat['success_rate']:.1%}")
    for kind, stat in summary["by_type"].items():
        print(f"  {kind} ({NAMES[kind]}): {stat['count']} 帧，识别率 {stat['success_rate']:.1%}")


if __name__ == "__main__":
    main()
