"""B 负责虚拟传感器检测边界。保留旧接口的导入方式。"""
import math

from .actuator import limit_velocity
from .image_disturbance import disturb_image

# 虚拟激光检测参数（与 data/b_sensor_spec.json 一致）
_LASER_FOV_DEG = 60.0
_LASER_RAY_COUNT = 9
_LASER_STEP_M = 0.05


def perturb_image(image, *, seed: int, brightness: float = 1.0,
                  angle_deg: float = 0.0):
    return disturb_image(image, seed=seed, brightness=brightness, angle_deg=angle_deg)


def obstacle_detected(grid, position, heading_rad: float, range_m: float,
                      resolution_m: float) -> bool:
    """B 定义虚拟传感器视野及检测规则：前方扇形射线法。

    以 position 为原点、heading_rad 为航向，在前方 ±60° 扇形内均匀发射
    9 条射线，沿每条射线按 0.05 m 步进采样；命中障碍栅格（值为 1）或
    越出地图边界即判定检测到障碍。

    参数
    ----
    grid : list[list[int]]
        二维栅格地图，grid[y][x]，0 通行、1 障碍。
    position : (x, y) 或 Pose
        机器人位置。元组按格坐标解释；Pose 则取其 x_m/y_m 换算为格坐标。
    heading_rad : float
        航向角，弧度，以 +x 为零、逆时针为正。
    range_m : float
        最大检测距离，单位米。
    resolution_m : float
        地图分辨率，单位米/格。

    返回
    ----
    bool
        True 表示检测范围内存在障碍，False 表示无障碍。
    """
    if not grid or not grid[0]:
        return False
    if range_m <= 0 or resolution_m <= 0:
        raise ValueError("检测距离与分辨率必须为正")

    rows, cols = len(grid), len(grid[0])
    if hasattr(position, "x_m") and hasattr(position, "y_m"):
        x0 = position.x_m / resolution_m
        y0 = position.y_m / resolution_m
    else:
        x0, y0 = position[0], position[1]

    half_fov = math.radians(_LASER_FOV_DEG)
    n = _LASER_RAY_COUNT
    offsets = [0.0] if n == 1 else [
        -half_fov + 2.0 * half_fov * k / (n - 1) for k in range(n)
    ]

    for offset in offsets:
        theta = heading_rad + offset
        dx, dy = math.cos(theta), math.sin(theta)
        s = _LASER_STEP_M
        while s <= range_m + 1e-9:
            gx = int(round(x0 + s * dx / resolution_m))
            gy = int(round(y0 + s * dy / resolution_m))
            if gx < 0 or gy < 0 or gx >= cols or gy >= rows:
                break  # 射线穿出地图，该方向检测结束
            if grid[gy][gx] == 1:
                return True
            s += _LASER_STEP_M
    return False
