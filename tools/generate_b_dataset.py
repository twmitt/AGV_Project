"""B 生成第一批二维码扰动测试图像（D4 产出）。

使用 B 的 modules.image_disturbance.disturb_image 与 D 的 standard_image 口径，
按 D2 单因素梯度生成图像，并输出标签表 labels.csv 与条件说明 README。
固定随机种子，保证可复现（老师铁律③）。
"""
import csv
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from modules.vision_evaluation import standard_image, GRADIENTS
from modules.image_disturbance import disturb_image

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "data" / "qr_dataset"
SEED = 42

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


def save_png(image, path):
    """用 imencode + tofile 写入，兼容含中文的 Windows 路径。"""
    import cv2
    ok, buf = cv2.imencode(".png", image)
    if not ok:
        raise IOError(f"编码失败: {path}")
    buf.tofile(str(path))


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    base, _ = standard_image()
    save_png(base, OUT / "base.png")

    rows = []
    for kind, values in GRADIENTS.items():
        key = KEYS[kind]
        name = NAMES[kind]
        for idx, value in enumerate(values):
            img = disturb_image(base, seed=SEED, **{key: value})
            filename = f"{name}_{idx:02d}_{str(value).replace('.', 'p')}.png"
            save_png(img, OUT / filename)
            rows.append({
                "filename": filename, "type": kind, "name": name,
                "param": key, "value": value, "seed": SEED,
            })

    with (OUT / "labels.csv").open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=["filename", "type", "name", "param",
                                               "value", "seed"])
        writer.writeheader()
        writer.writerows(rows)

    summary = {
        "generator": "tools/generate_b_dataset.py",
        "seed": SEED,
        "base_image": "base.png",
        "standard_image": "modules.vision_evaluation.standard_image",
        "disturbance_impl": "modules.image_disturbance.disturb_image",
        "gradients": GRADIENTS,
        "count": len(rows) + 1,
    }
    (OUT / "manifest.json").write_text(
        json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8")

    print(f"生成 {len(rows)} 张扰动图 + 1 张标准图 = {len(rows) + 1} 张，标签表 labels.csv")
    for kind, values in GRADIENTS.items():
        print(f"  {kind} ({NAMES[kind]}): {values}")


if __name__ == "__main__":
    main()
