"""到站目标码与图像中心偏差门控。阈值由项目配置提供。"""
from pathlib import Path

# B 的 D6 规范：投递目标只用货物码（cargo）。LMK- 为定位、RACK- 为货架对准，
# 均不作投递目标；库内 8 点投递的 STN- 码待 A 统一后才纳入类别校验范围。
DELIVERY_TARGET_CATEGORY = "cargo"


def verify_delivery_target(image, expected_payload, max_offset_norm,
                           expected_category=DELIVERY_TARGET_CATEGORY):
    """到站放行组合门控：在视觉中心偏差门控之上叠加二维码类别校验。

    分类使用 vision.classify_qr 这一独立包装函数，不改动 D4 冻结的
    decode_qr 返回结构；解码与内容核对沿用 visual_alignment，因此
    decode_failed / payload_mismatch / offset_exceeded 等 reason 口径不变，
    只新增 category_mismatch。返回 dict 供 simulation.run_mission 的
    identify_validator 使用（ok=False 会阻止进入 DROP）。

    边界：本门控只用于 D 侧 A03 统一入口。库内 8 点巡回投递的 STN- 码
    尚未由 A 统一为三类码，暂不接入，否则会被判 category_mismatch 拒绝。
    """
    from .vision import classify_qr

    align = visual_alignment(image, expected_payload, max_offset_norm)
    content = align.get("content")
    category = classify_qr(content) if content else None
    # 先给出解码/内容/偏差门控的既有结论，再在内容已核准时校验类别，
    # 保持 payload_mismatch / offset_exceeded / decode_failed 的 reason 口径。
    if not align.get("ok"):
        return {**align, "category": category}
    if expected_category is not None and category != expected_category:
        return {"ok": False, "reason": "category_mismatch",
                "content": content, "category": category,
                "dx_norm": align.get("dx_norm"), "dy_norm": align.get("dy_norm")}
    return {**align, "category": category}


def make_delivery_validator(expected_payload, max_offset_norm=0.15,
                            expected_category=None):
    """生成可传给 simulation.run_mission(identify_validator=...) 的到站校验回调。

    回调签名 `(image, expected_payload) -> dict`，与 run_mission 现有契约一致；
    在中心偏差门控之上叠加可选的 D6 类别校验：
    - 默认 expected_category=None：不启用类别门控，兼容库内 8 点 STN- 投递；
    - A 已确认将 8 点 STN- 码统一改为 AGV-BIN-*（待其上传），届时调用方传
      expected_category='cargo' 即可启用「投递目标只认货物码」的门控，
      无需改动 run_mission 或 decode_qr。
    """
    def validate(image, payload=None):
        target = expected_payload if payload is None else payload
        return verify_delivery_target(image, target, max_offset_norm,
                                      expected_category=expected_category)
    return validate


def visual_alignment(image, expected_payload, max_offset_norm):
    """归一化偏差以图像半宽、半高为单位，不推算物理距离或角度。"""
    import cv2
    import numpy as np

    if not 0 <= max_offset_norm <= 1:
        raise ValueError("视觉偏差阈值须在 0 到 1 之间")
    if isinstance(image, (str, Path)):
        try:
            data = np.frombuffer(Path(image).read_bytes(), dtype=np.uint8)
            image = cv2.imdecode(data, cv2.IMREAD_COLOR) if data.size else None
        except (OSError, ValueError, cv2.error):
            image = None
    if image is None or not getattr(image, "size", 0):
        return {"ok": False, "reason": "image_unavailable"}
    try:
        content, corners, _ = cv2.QRCodeDetector().detectAndDecode(image)
    except cv2.error:
        return {"ok": False, "reason": "invalid_image"}
    if not content or corners is None:
        return {"ok": False, "reason": "decode_failed"}
    if not expected_payload or content != expected_payload:
        return {"ok": False, "reason": "payload_mismatch", "content": content}
    height, width = image.shape[:2]
    cx, cy = corners.reshape(-1, 2).mean(axis=0)
    dx, dy = float((cx-width/2)/(width/2)), float((cy-height/2)/(height/2))
    ok = max(abs(dx), abs(dy)) <= max_offset_norm
    return {"ok": ok, "reason": "aligned" if ok else "offset_exceeded",
            "content": content, "dx_norm": dx, "dy_norm": dy}


def height_allowed(height_m, limits):
    """机构高度范围必须由 A 提供；缺失时不放行。"""
    import math
    try:
        low, high = float(limits["min_m"]), float(limits["max_m"])
        height = float(height_m)
        return (all(math.isfinite(v) for v in (low, high, height))
                and 0 <= low <= height <= high)
    except (KeyError, TypeError, ValueError):
        return False
