"""A 负责地图与障碍膨胀。

膨胀规则（依据任务书 + D1 文档第4节 R=1格=0.10m）：
- 把每个障碍格向外扩 radius 格，用 (2R+1)x(2R+1) 方形核，含对角。
- 含对角是为了防止 4 邻域 A* 走对角时"切角"擦到障碍。
- 网格边界外视为不可通行，越界邻居直接忽略。
- 输入 grid[y][x]：0 可通行，非 0 障碍；输出新地图，膨胀区统一置 1。
"""
from .contracts import Grid


def map_inflate(grid: Grid, radius: int = 1) -> Grid:
    """返回新地图，0 可通行，1 禁行。radius 单位为格。"""
    if radius < 0:
        raise ValueError("膨胀半径不能为负")
    if not grid:
        return []
    width = len(grid[0])
    if width == 0:
        return [[] for _ in grid]
    if any(len(row) != width for row in grid):
        raise ValueError("地图必须是矩形")

    height = len(grid)
    inflated = [[0] * width for _ in range(height)]

    for y in range(height):
        for x in range(width):
            if grid[y][x] == 0:
                continue
            # 方形核（含对角）：把障碍向外扩 radius 格
            for dy in range(-radius, radius + 1):
                for dx in range(-radius, radius + 1):
                    ny, nx = y + dy, x + dx
                    if 0 <= ny < height and 0 <= nx < width:
                        inflated[ny][nx] = 1
    return inflated
