"""生成固定种子的二维码扰动集并统计识别率。"""
import argparse
import json
from pathlib import Path
import cv2
import numpy as np
from modules.vision import decode_qr


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--frames", type=int, default=120)
    parser.add_argument("--seed", type=int, default=42)
    args = parser.parse_args()
    if args.frames < 100:
        parser.error("验收测试至少需要 100 帧")
    rng = np.random.default_rng(args.seed)
    out = Path(__file__).resolve().parent / "outputs" / "vision"
    out.mkdir(parents=True, exist_ok=True)
    payload = "AGV-DELIVERY-001"
    encoder = cv2.QRCodeEncoder_create()
    qr = encoder.encode(payload)
    qr = cv2.copyMakeBorder(qr, 4, 4, 4, 4, cv2.BORDER_CONSTANT, value=255)
    base = cv2.resize(qr, (300, 300), interpolation=cv2.INTER_NEAREST)
    rows = []
    for i in range(args.frames):
        brightness = float(rng.uniform(0.55, 1.35))
        angle = float(rng.uniform(-35, 35))
        blur = int(rng.choice([1, 3, 5]))
        occlusion = int(rng.choice([0, 0, 0, 8, 16]))
        image = cv2.convertScaleAbs(base, alpha=brightness)
        matrix = cv2.getRotationMatrix2D((150, 150), angle, 1)
        image = cv2.warpAffine(image, matrix, (300, 300), borderValue=255)
        if blur > 1:
            image = cv2.GaussianBlur(image, (blur, blur), 0)
        if occlusion:
            image[140:140 + occlusion, 140:140 + occlusion] = 255
        result = decode_qr(image)
        success = result["success"] and result["content"] == payload
        filename = f"frame_{i:03d}.png"
        cv2.imwrite(str(out / filename), image)
        rows.append(dict(frame=i, success=success, content=result["content"],
                         reason=result["reason"], brightness=brightness, angle_deg=angle,
                         blur_kernel=blur, occlusion_px=occlusion, image=filename))
    rate = sum(r["success"] for r in rows) / len(rows)
    (out / "qr_decode.json").write_text(json.dumps(
        {"seed": args.seed, "success_rate": rate, "frames": rows},
        ensure_ascii=False, indent=2), encoding="utf-8")
    print(f"{len(rows)} 帧，正确识别率 {rate:.1%}，结果见 {out}")


if __name__ == "__main__":
    main()
