"""B 负责模拟相机成像扰动。输入输出均为 OpenCV 图像。"""


def disturb_image(image, *, seed: int, brightness: float = 1.0,
                  angle_deg: float = 0.0, blur_kernel: int = 1):
    """实现亮度、旋转、模糊；随机扰动使用 seed 保证复现。"""
    raise NotImplementedError("请 B 实现图像扰动")
