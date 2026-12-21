"""D 负责路径结果分析。长度按四邻域每步一格计算。"""
from time import perf_counter
from .contracts import Grid, Path
from .astar import astar_plan


def analyze_path(grid: Grid, path: Path, resolution_m: float) -> dict:
    if resolution_m <= 0:
        raise ValueError("分辨率必须为正")
    height = len(grid)
    width = len(grid[0]) if height else 0
    free = all(0 <= x < width and 0 <= y < height and grid[y][x] == 0
               for x, y in path)
    adjacent = all(abs(a[0] - b[0]) + abs(a[1] - b[1]) == 1
                   for a, b in zip(path, path[1:]))
    return {"found": bool(path), "valid": bool(path) and free and adjacent,
            "length_m": max(0, len(path) - 1) * resolution_m}


def benchmark_plan(grid, start, goal, resolution_m=0.1):
    begin = perf_counter()
    path = astar_plan(grid, start, goal)
    elapsed_ms = (perf_counter() - begin) * 1000
    return {**analyze_path(grid, path, resolution_m), "elapsed_ms": elapsed_ms}
