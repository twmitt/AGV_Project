"""A 负责地图与障碍膨胀。"""
from .contracts import Grid


def map_inflate(grid: Grid, radius: int = 1) -> Grid:
    """返回新地图，0 可通行，1 禁行。radius 单位为格。"""
    raise NotImplementedError("请 A 实现障碍膨胀")
