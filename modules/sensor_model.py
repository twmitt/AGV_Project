"""B 负责虚拟传感器检测边界。保留旧接口的导入方式。"""
import json
import math
from functools import lru_cache
from pathlib import Path

from .actuator import limit_velocity
from .image_disturbance import disturb_image


@lru_cache(maxsize=1)
def _load_laser_params():
    """从 parameters.json 读取虚拟激光参数，文件缺失时用方案基准值。"""
    path = Path(__file__).resolve().parent.parent / "parameters.json"
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
        laser = data["virtual_laser"]
        return {
            "fov_min_deg": float(laser["fov_min_deg"]),
            "fov_max_deg": float(laser["fov_max_deg"]),
            "ray_count": int(laser["ray_count"]),
            "step_m": float(laser["step_m"]),
            "safe_distance_m": float(laser["safe_distance_m"]),
        }
    except (OSError, KeyError, ValueError, TypeError):
        return {
            "fov_min_deg": -60.0,
            "fov_max_deg": 60.0,
            "ray_count": 9,
            "step_m": 0.05,
            "safe_distance_m": 0.20,
        }


def perturb_image(image, *, seed: int, brightness: float = 1.0,
                  angle_deg: float = 0.0):
    return disturb_image(image, seed=seed, brightness=brightness, angle_deg=angle_deg)


def _position_to_world_m(position, resolution_m):
    """把格坐标元组或 Pose 统一换算为世界米坐标（格中心）。"""
    if hasattr(position, "x_m") and hasattr(position, "y_m"):
        return float(position.x_m), float(position.y_m)
    return (position[0] + 0.5) * resolution_m, (position[1] + 0.5) * resolution_m


def detect_obstacles(grid, position, heading_rad: float, range_m: float,
                     resolution_m: float, laser_params=None) -> dict:
    """扇形射线法检测，返回每条射线距离、最近距离及危险判定。

    激光视场、射线数、步长、安全阈值从 parameters.json 读取（可通过
    laser_params 覆盖），修改配置后自动生效，不再写死在代码里。

    返回字段
    --------
    rays : list[float]
        各射线探测到的障碍距离，未命中记为 range_m。
    min_dist_m : float
        最近障碍距离。
    bearing_rad : float
        最近障碍相对航向的方位角（弧度）。
    hit : bool
        是否存在任意障碍（min_dist_m < range_m）。
    danger : bool
        最近障碍是否小于安全距离（min_dist_m < safe_distance_m）。
    """
    if range_m <= 0 or resolution_m <= 0:
        raise ValueError("检测距离与分辨率必须为正")
    if not grid or not grid[0]:
        return {"rays": [], "min_dist_m": range_m, "bearing_rad": 0.0,
                "hit": False, "danger": False}

    lp = laser_params if laser_params is not None else _load_laser_params()
    rows, cols = len(grid), len(grid[0])
    x0_m, y0_m = _position_to_world_m(position, resolution_m)
    fov_min = math.radians(lp["fov_min_deg"])
    fov_max = math.radians(lp["fov_max_deg"])
    n = max(1, int(lp["ray_count"]))
    step = float(lp["step_m"])
    safe = float(lp["safe_distance_m"])
    if step <= 0:
        raise ValueError("射线步长必须为正")

    offsets = ([(fov_min + fov_max) / 2.0] if n == 1 else
               [fov_min + (fov_max - fov_min) * k / (n - 1) for k in range(n)])

    rays = []
    best_dist, best_bearing = range_m, 0.0
    for offset in offsets:
        theta = heading_rad + offset
        dx, dy = math.cos(theta), math.sin(theta)
        dist = range_m
        s = step
        while s <= range_m + 1e-9:
            gx = int((x0_m + s * dx) / resolution_m)
            gy = int((y0_m + s * dy) / resolution_m)
            if gx < 0 or gy < 0 or gx >= cols or gy >= rows:
                break  # 射线穿出地图，该方向结束
            if grid[gy][gx] == 1:
                dist = s
                break
            s += step
        rays.append(dist)
        if dist < best_dist:
            best_dist, best_bearing = dist, offset

    return {
        "rays": rays,
        "min_dist_m": best_dist,
        "bearing_rad": best_bearing,
        "hit": best_dist < range_m,
        "danger": best_dist < safe,
    }


def obstacle_detected(grid, position, heading_rad: float, range_m: float,
                      resolution_m: float, laser_params=None) -> bool:
    """兼容旧接口：检测范围内存在任意障碍则返回 True。

    坐标约定：position 可为格坐标 (x, y) 或带 x_m/y_m 的 Pose，
    两者先统一换算为世界米坐标（格中心）再采样，结果一致。
    """
    return detect_obstacles(grid, position, heading_rad, range_m,
                            resolution_m, laser_params)["hit"]
