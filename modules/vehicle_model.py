"""A 负责小车几何尺寸及膨胀半径的计算依据。"""
from math import ceil


def radius_cells(radius_m: float, resolution_m: float) -> int:
    """保守地向上取整，将米转换为栅格半径。"""
    if radius_m < 0 or resolution_m <= 0:
        raise ValueError("半径不能为负，分辨率必须为正")
    return ceil(radius_m / resolution_m)
