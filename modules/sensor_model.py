"""B 负责虚拟传感器检测边界。保留旧接口的导入方式。"""
from .actuator import limit_velocity
from .image_disturbance import disturb_image


def perturb_image(image, *, seed: int, brightness: float = 1.0,
                  angle_deg: float = 0.0):
    return disturb_image(image, seed=seed, brightness=brightness, angle_deg=angle_deg)


def obstacle_detected(grid, position, heading_rad: float, range_m: float,
                      resolution_m: float) -> bool:
    """B 定义虚拟传感器视野及检测规则。"""
    raise NotImplementedError("请 B 实现虚拟障碍检测")
