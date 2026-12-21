"""四人共用接口类型。坐标单位见各字段，网格索引为 (x, y)。"""
from dataclasses import dataclass
from typing import TypedDict

Point = tuple[int, int]
Grid = list[list[int]]
Path = list[Point]


@dataclass(frozen=True)
class Pose:
    x_m: float
    y_m: float
    theta_rad: float


@dataclass(frozen=True)
class Velocity:
    v_mps: float = 0.0
    omega_radps: float = 0.0


@dataclass(frozen=True)
class TrackResult:
    velocity: Velocity
    waypoint_index: int
    arrived: bool


class QRResult(TypedDict):
    success: bool
    content: str | None
    reason: str


def cell_to_pose(point: Point, resolution_m: float, theta_rad: float = 0.0) -> Pose:
    """栅格中心坐标，原点为地图左下角，行号沿世界 +y 增长。"""
    if resolution_m <= 0:
        raise ValueError("resolution_m must be positive")
    x, y = point
    return Pose((x + 0.5) * resolution_m, (y + 0.5) * resolution_m, theta_rad)
