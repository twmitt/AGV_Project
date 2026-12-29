"""D 侧图像层视觉偏差评测接口（左右/上下偏移、旋转、遮挡、错误二维码）。

只评价图像层中心偏差门控 visual_alignment 与解码一致性，不推算物理距离与方向；
待 A 确定相机安装位置、B 确定贴码位置后，再与 C 的控制器闭环联调。
"""
from .d_visual_gate import visual_alignment
from .vision import decode_qr
from .vision_evaluation import perturb_with_sensor, standard_image


BASE_PAYLOAD = "RACK-A1-L1"
DEFAULT_THRESHOLD = 0.15

OFFSET_VALUES = (-0.60, -0.40, -0.25, -0.15, 0.0, 0.15, 0.25, 0.40, 0.60)
ROTATION_DEG = (-35, -25, -15, -5, 0, 5, 15, 25, 35)
OCCLUSION_PX = (0, 8, 16, 24, 32)
WRONG_CODES = ("STN-OTHER-01", "LMK-A01", "AGV-BIN-999", "RACK-B3-L6")


def shift_image(image, dx_norm, dy_norm):
    """按图像半宽/半高归一化平移，白色填充；与 visual_alignment 的 dx/dy 同口径。"""
    import numpy as np

    height, width = image.shape[:2]
    dx = int(round(dx_norm * width / 2.0))
    dy = int(round(dy_norm * height / 2.0))
    out = np.full_like(image, 255)
    x0, y0 = max(0, dx), max(0, dy)
    x1, y1 = min(width, width + dx), min(height, height + dy)
    sx0, sy0 = x0 - dx, y0 - dy
    crop_w, crop_h = x1 - x0, y1 - y0
    if crop_w > 0 and crop_h > 0:
        out[y0:y1, x0:x1] = image[sy0:sy0 + crop_h, sx0:sx0 + crop_w]
    return out


def evaluate_case(image, expected, threshold):
    """返回单帧解码、中心偏差和门控判定。"""
    decoded = decode_qr(image)
    check = visual_alignment(image, expected, threshold)
    return {"actual_content": decoded.get("content"),
            "decode_reason": decoded.get("reason"),
            "alignment_ok": bool(check.get("ok")),
            "alignment_reason": check.get("reason"),
            "dx_norm": check.get("dx_norm"),
            "dy_norm": check.get("dy_norm"),
            "accepted": bool(check.get("ok")),
            "safety_violation": bool(check.get("ok") and decoded.get("content") != expected)}


def evaluate_visual_errors(threshold=DEFAULT_THRESHOLD, payload=BASE_PAYLOAD, seed=42):
    """生成全梯度图像并统计图像层偏差门控表现。"""
    base, _ = standard_image(payload)
    cases = []

    def add(kind, value, image, expected=payload, expected_accept=None):
        row = {"kind": kind, "value": value, "expected": expected,
               "expected_accept": expected_accept}
        row.update(evaluate_case(image, expected, threshold))
        cases.append(row)
        return row

    for value in OFFSET_VALUES:
        add("horizontal_offset", value, shift_image(base, value, 0.0))
    for value in OFFSET_VALUES:
        add("vertical_offset", value, shift_image(base, 0.0, value))
    for value in ROTATION_DEG:
        add("rotation", value, perturb_with_sensor(base, "P2", value, seed))
    for value in OCCLUSION_PX:
        add("occlusion", value, perturb_with_sensor(base, "D2_center_occlusion", value, seed))
    for code in WRONG_CODES:
        image, _ = standard_image(code)
        add("wrong_qr", code, image, expected=payload, expected_accept=False)
    return {"threshold": threshold, "payload": payload, "cases": cases}


def summarize(threshold, payload, cases):
    """按类别汇总并核对安全不变量。"""
    by_kind = {}
    for row in cases:
        stat = by_kind.setdefault(row["kind"], {"total": 0, "accepted": 0, "decoded": 0})
        stat["total"] += 1
        stat["accepted"] += int(row["accepted"])
        stat["decoded"] += int(row["decode_reason"] == "ok")
    offset_gate_violations = sum(
        1 for row in cases
        if row["kind"] in ("horizontal_offset", "vertical_offset")
        and row["dx_norm"] is not None and row["dy_norm"] is not None
        and max(abs(row["dx_norm"]), abs(row["dy_norm"])) > threshold + 1e-6
        and row["accepted"])
    wrong_qr_leaks = sum(1 for row in cases if row["kind"] == "wrong_qr" and row["accepted"])
    safety_violations = sum(1 for row in cases if row["safety_violation"])
    return {
        "scope": ("图像层偏差门控评测：左右/上下偏移、旋转、遮挡、错误二维码；"
                  "不估算物理距离与方向，未与 C 构成连续视觉闭环"),
        "threshold": threshold,
        "payload": payload,
        "total_cases": len(cases),
        "by_kind": by_kind,
        "safety_violations": safety_violations,
        "offset_gate_violations": offset_gate_violations,
        "wrong_qr_leaks": wrong_qr_leaks,
        "known_bad_qr": next((row for row in cases
                              if row["kind"] == "wrong_qr" and row["value"] == "RACK-B3-L6"), None),
        "passed": safety_violations == 0 and offset_gate_violations == 0 and wrong_qr_leaks == 0,
    }
