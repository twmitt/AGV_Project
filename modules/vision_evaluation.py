"""D 的视觉评测参考生成器，参数取自 B 的传感器方案。

默认评测通过 perturb_with_sensor 调用 B 的实现。
perturb 保留为历史参考和回归对照。
"""
import math
import json
from pathlib import Path
import cv2
import numpy as np

SPEC = json.loads((Path(__file__).resolve().parents[1] / "data" / "b_sensor_spec.json")
                  .read_text(encoding="utf-8"))
CAMERA = SPEC["camera"]
D2 = SPEC["d2_evaluation"]
WIDTH, HEIGHT = D2["width_px"], D2["height_px"]
PAYLOAD = CAMERA["payload"]
GRADIENTS = {
    "P1": [D2["brightness_min"], 0.75, 1.0, 1.15, D2["brightness_max"]],
    "P2": [D2["angle_min_deg"], -25, -15, 0, 15, 25, D2["angle_max_deg"]],
    "P5_gaussian": D2["blur_kernels"],
    "D2_center_occlusion": D2["center_occlusion_px"],
}
# 早期扩展梯度保留供后续专项测试，默认评测采用 D2。
EXTENDED_GRADIENTS = {
    "P1": [0.3, 0.5, 0.8, 1.0, 1.5, 2.0],
    "P2": [-30, -20, -10, 0, 10, 20, 30],
    "P3": [-20, -10, 0, 10, 20],
    "P4_gaussian": [5, 15, 25, 35, 45],
    "P4_salt": [0.01, 0.05, 0.10, 0.15],
    "P5_gaussian": [3, 5, 7, 11, 15],
    "P5_motion": [5, 10, 15],
    "P6": [0.05, 0.10, 0.15, 0.20, 0.25, 0.30],
}


def standard_image(payload=PAYLOAD):
    """生成居中的 BGR 标准图，二维码含 4 模块静区。"""
    import qrcode
    code = qrcode.QRCode(version=1, error_correction=qrcode.constants.ERROR_CORRECT_M,
                         box_size=8, border=CAMERA["quiet_zone_modules"])
    code.add_data(payload)
    code.make(fit=False)
    qr = cv2.cvtColor(np.asarray(code.make_image().convert("RGB")), cv2.COLOR_RGB2BGR)
    image = np.full((HEIGHT, WIDTH, 3), 255, np.uint8)
    h, w = qr.shape[:2]
    x, y = (WIDTH - w) // 2, (HEIGHT - h) // 2
    image[y:y+h, x:x+w] = qr
    return image, (x, y, w, h)


def perturb(image, kind, value, seed, qr_box):
    """每次仅施加一种扰动。P6 面积以含静区的二维码区域为基准。"""
    rng = np.random.default_rng(seed)
    if kind == "D2_center_occlusion":
        result = image.copy()
        size = int(value)
        if size > 0:
            h, w = image.shape[:2]
            x, y = (w - size) // 2, (h - size) // 2
            result[y:y+size, x:x+size] = 255
        return result
    if kind == "P1":
        return cv2.convertScaleAbs(image, alpha=value)
    if kind == "P2":
        h, w = image.shape[:2]
        matrix = cv2.getRotationMatrix2D((w / 2, h / 2), value, 1)
        return cv2.warpAffine(image, matrix, (w, h), borderValue=(255, 255, 255))
    if kind == "P3":
        # 以图像中心为轴模拟水平透视倾斜，角度控制近远边比例。
        x, y, w, h = qr_box
        src = np.float32([[x, y], [x+w, y], [x+w, y+h], [x, y+h]])
        shift = math.sin(math.radians(value)) * w * 0.35
        dst = np.float32([[x, y+shift], [x+w, y-shift],
                          [x+w, y+h+shift], [x, y+h-shift]])
        return cv2.warpPerspective(image, cv2.getPerspectiveTransform(src, dst),
                                   (WIDTH, HEIGHT), borderValue=(255, 255, 255))
    if kind == "P4_gaussian":
        noise = rng.normal(0, value, image.shape)
        return np.clip(image.astype(float) + noise, 0, 255).astype(np.uint8)
    if kind == "P4_salt":
        result = image.copy()
        mask = rng.random(image.shape[:2])
        result[mask < value / 2] = 0
        result[mask > 1 - value / 2] = 255
        return result
    if kind == "P5_gaussian":
        return cv2.GaussianBlur(image, (int(value), int(value)), 0)
    if kind == "P5_motion":
        size = int(value)
        kernel = np.ones((1, size), np.float32) / size
        return cv2.filter2D(image, -1, kernel)
    if kind == "P6":
        result = image.copy()
        x, y, w, h = qr_box
        side = min(w, h, round(math.sqrt(value * w * h)))
        ox = x + int(rng.integers(0, w - side + 1))
        oy = y + int(rng.integers(0, h - side + 1))
        result[oy:oy+side, ox:ox+side] = 255
        return result
    raise ValueError(f"未知扰动类型 {kind}")


def perturb_with_sensor(image, kind, value, seed):
    """将 D2 单因素梯度映射到 B 的扰动接口。"""
    from .image_disturbance import disturb_image

    keys = {"P1": "brightness", "P2": "angle_deg",
            "P5_gaussian": "blur_kernel", "D2_center_occlusion": "occlusion_px"}
    if kind not in keys:
        raise ValueError(f"当前 B 接口不支持扰动类型 {kind}")
    return disturb_image(image, seed=seed, **{keys[kind]: value})
