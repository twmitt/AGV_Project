from pathlib import Path
import re
def classify_qr(content):
    """按 B 的 D6 编码分类；未知或格式错误的码不参与投递。"""
    if not isinstance(content, str):
        return "unknown"
    for pattern, category in (
        (r"AGV-BIN-\d{3}", "cargo"),
        (r"LMK-[A-Z]\d{2}", "landmark"),
        (r"RACK-[A-Z][1-9]-L[1-6]", "shelf"),
    ):
        if re.fullmatch(pattern, content, flags=re.ASCII):
            return category
    return "unknown"


def verify_qr(image, expected_payload, expected_category=None):
    """解码并核对目标内容和可选类别，供投递放行前调用。"""
    result = decode_qr(image)
    category = classify_qr(result["content"])
    if not result["success"]:
        reason = result["reason"]
    elif not expected_payload or result["content"] != expected_payload:
        reason = "payload_mismatch"
    elif expected_category is not None and category != expected_category:
        reason = "category_mismatch"
    else:
        reason = "ok"
    return {"success": reason == "ok", "content": result["content"],
            "category": category, "reason": reason}



def decode_qr(image):
    """Decode QR from a BGR/gray ndarray or image path; report explicit failure reason."""
    try:
        import cv2
    except ImportError:
        return {'success': False, 'content': None, 'reason': 'opencv_unavailable'}
    if isinstance(image, (str, Path)):
        # 用 Python 读取文件字节，兼容 Windows 中文路径。
        try:
            import numpy as np
            data = np.frombuffer(Path(image).read_bytes(), dtype=np.uint8)
            image = cv2.imdecode(data, cv2.IMREAD_COLOR) if data.size else None
        except (OSError, ValueError, cv2.error):
            image = None
        if image is None:
            return {'success':False,'content':None,'reason':'image_read_failed'}
    if image is None or getattr(image,'size',0)==0:
        return {'success':False,'content':None,'reason':'empty_image'}
    detector=cv2.QRCodeDetector()
    content, points, _=detector.detectAndDecode(image)
    if content:
        return {'success':True,'content':content,'reason':'ok'}
    if points is None:
        return {'success':False,'content':None,'reason':'not_detected'}
    return {'success':False,'content':None,'reason':'decode_failed'}
