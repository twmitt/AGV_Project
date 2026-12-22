"""B 负责模拟相机成像扰动。输入输出均为 OpenCV 图像。"""
import cv2


def disturb_image(image, *, seed: int, brightness: float = 1.0,
                  angle_deg: float = 0.0, blur_kernel: int = 1,
                  occlusion_px: int = 0):
    """对二维码图像施加亮度、旋转、模糊、中心遮挡扰动，返回同尺寸新图。

    参数
    ----
    image : ndarray
        输入 OpenCV 图像（BGR 或灰度），不会被修改。
    seed : int
        随机种子，保证扰动可复现；确定性变换不依赖随机数，
        预留 seed 供噪声等随机扰动扩展。
    brightness : float
        亮度增益 alpha，<1 变暗、>1 变亮，通过 convertScaleAbs 实现。
    angle_deg : float
        平面内旋转角（度），逆时针为正，白边填充。
    blur_kernel : int
        高斯核边长，>1 时生效；偶数自动加 1 取奇数。
    occlusion_px : int
        中心方形遮挡边长（像素），>0 时在图像中心填充白色方块；
        与 D 的评测脚本 center_occlusion_px 口径一致。
    """
    if image is None or getattr(image, "size", 0) == 0:
        raise ValueError("输入图像不能为空")
    if brightness <= 0:
        raise ValueError("亮度增益必须为正")

    out = cv2.convertScaleAbs(image, alpha=float(brightness))

    if angle_deg != 0:
        h, w = out.shape[:2]
        center = (w / 2.0, h / 2.0)
        matrix = cv2.getRotationMatrix2D(center, float(angle_deg), 1.0)
        border = 255 if out.ndim == 2 else (255, 255, 255)
        out = cv2.warpAffine(out, matrix, (w, h), flags=cv2.INTER_LINEAR,
                             borderMode=cv2.BORDER_CONSTANT, borderValue=border)

    if blur_kernel and blur_kernel > 1:
        k = int(blur_kernel)
        if k % 2 == 0:
            k += 1
        out = cv2.GaussianBlur(out, (k, k), 0)

    if occlusion_px and occlusion_px > 0:
        h, w = out.shape[:2]
        size = min(int(occlusion_px), h, w)
        cy, cx = h // 2, w // 2
        y0, x0 = cy - size // 2, cx - size // 2
        fill = 255 if out.ndim == 2 else (255, 255, 255)
        out[y0:y0 + size, x0:x0 + size] = fill

    return out
