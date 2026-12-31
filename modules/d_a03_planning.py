"""D 的 A03 地图规划适配，以及全组唯一的坐标换算入口。

坐标口径（全组共用一套）：
- 规划、仿真、控制与报告接口统一使用「世界坐标」：左下角原点、+y 向上、
  grid[y][x]，与 contracts.cell_to_pose 完全一致。
- A 交付的 config/a03_map_raw.json 与订单配置中的 (列, 行) 是 A03 图像坐标
  （左上原点、行向下），仅作为输入数据格式；统一在本模块做一次显式换算，
  不再把 height-1-y 之类的换算散落到各工具、报告与测试中。
"""
import json
import math
from collections import deque
from pathlib import Path

from .astar import astar_search
from .map_model import map_inflate
from .path_analysis import analyze_path

MAP_FILE = Path(__file__).resolve().parents[1] / "config" / "a03_map_raw.json"
A03_IMAGE_HEIGHT = 40          # 与 a03_map_raw.json 的 height 一致，读取时校验
START_A03_IMAGE = (14, 35)     # A 设计说明口径（左上原点，列,行）：西南装车起点
GOAL_A03_IMAGE = (14, 16)      # 主线目标：B1 货架前对接位（原 (37,6) 自提柜为旧投递口径）
DESIGN_RADIUS_M = 0.40


def a03_image_cell_to_world(cell, height=A03_IMAGE_HEIGHT):
    """A03 图像格 (列, 行) -> 世界格 (x, y)。唯一正向换算入口。"""
    x, row = cell
    return (x, height - 1 - row)


def a03_world_cell_to_image(cell, height=A03_IMAGE_HEIGHT):
    """世界格 (x, y) -> A03 图像格 (列, 行)。仅用于展示或回写配置。"""
    x, y = cell
    return (x, height - 1 - y)


# 起终点一律以世界坐标对外（与 cell_to_pose / run_mission 同口径）。
START = a03_image_cell_to_world(START_A03_IMAGE)   # (14, 4)
GOAL = a03_image_cell_to_world(GOAL_A03_IMAGE)     # (14, 23)


def load_a03_map(path=MAP_FILE):
    """读取 A 的原始地图交付文件（A03 图像坐标 grid），核对尺寸和占用值。"""
    data = json.loads(Path(path).read_text(encoding="utf-8-sig"))
    grid = data["grid"]
    width, height = data["width"], data["height"]
    resolution = data["resolution_m_per_cell"]
    if (width <= 0 or height <= 0 or resolution <= 0 or height != A03_IMAGE_HEIGHT
            or len(grid) != height or any(len(row) != width for row in grid)
            or any(type(v) is not int or v not in (0, 1) for row in grid for v in row)):
        raise ValueError("A03 地图尺寸、分辨率或障碍值无效")
    return grid, resolution


def load_world_map(path=MAP_FILE):
    """唯一读取入口：把 A03 原始栅格翻转为世界坐标栅格（+y 向上）。"""
    grid, resolution = load_a03_map(path)
    return list(reversed(grid)), resolution


def bfs_steps(grid, start, goal):
    """独立四邻域 BFS，用于核对等代价 A* 的最短步数。"""
    height = len(grid)
    width = len(grid[0]) if height else 0

    def free(p):
        x, y = p
        return 0 <= x < width and 0 <= y < height and grid[y][x] == 0

    if not free(start) or not free(goal):
        return None
    queue = deque([(start, 0)])
    visited = {start}
    while queue:
        (x, y), steps = queue.popleft()
        if (x, y) == goal:
            return steps
        for point in ((x + 1, y), (x - 1, y), (x, y + 1), (x, y - 1)):
            if point not in visited and free(point):
                visited.add(point)
                queue.append((point, steps + 1))
    return None


def plan_a03(start=START, goal=GOAL, radius_m=DESIGN_RADIUS_M):
    """按 A03 折叠行驶半径膨胀并规划，返回路径及核算指标。

    start / goal 与返回的 path 均为世界坐标；grid / inflated 亦为世界坐标栅格。
    """
    grid, resolution = load_world_map()
    if not math.isfinite(radius_m) or radius_m < 0:
        raise ValueError("半径须为有限非负数")
    radius_cells = math.ceil(radius_m / resolution)
    inflated = map_inflate(grid, radius_cells)
    path, search = astar_search(inflated, start, goal)
    analysis = analyze_path(inflated, path, resolution)
    shortest = bfs_steps(inflated, start, goal)
    steps = len(path) - 1 if path else None
    return {"path": path, "grid": grid, "inflated": inflated,
            "resolution_m": resolution, "radius_cells": radius_cells,
            "radius_m": radius_cells * resolution, "steps": steps,
            "bfs_steps": shortest, "optimal_match": steps is not None and steps == shortest,
            "analysis": analysis, "search": search}
