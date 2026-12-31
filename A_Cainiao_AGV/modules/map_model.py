# -*- coding: utf-8 -*-
"""成员A｜结构与机构：AGV-A04-L 六组六层货架存取场景二维栅格地图与障碍膨胀（纯标准库）。

冻结接口保持为 map_inflate(map, R)。坐标约定沿用项目B任务书：
    x = 列索引（向右），y = 行索引（向下），grid[y][x]
    0 = 自由，1 = 静态障碍；距离单位 m，膨胀半径 R 的单位为“格”。

本文件只负责 A 的地图建模、膨胀与 T1 连通性/合法性检查，不包含 A*、控制器或视觉。
"""
from __future__ import annotations

from collections import deque
import json
import os

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
DEFAULT_PARAMETERS = os.path.join(ROOT, "parameters.json")


def load_parameters(path=None):
    """读取 JSON 参数；path 缺省时读取工程根目录的 parameters.json。"""
    path = path or DEFAULT_PARAMETERS
    with open(path, "r", encoding="utf-8") as f:
        return json.load(f)


def grid_shape(params):
    """返回 (宽, 高)，同时兼容新版 width/height 与任务书旧版 size。"""
    m = params["map"]
    if "width" in m or "height" in m:
        w = int(m.get("width", m.get("height")))
        h = int(m.get("height", m.get("width")))
        return w, h
    n = int(m["size"])
    return n, n


def build_grid(params):
    """构建原始 0/1 栅格地图；障碍矩形按 parameters.json 的闭区间填 1。"""
    width, height = grid_shape(params)
    grid = [[0 for _ in range(width)] for _ in range(height)]

    # 1) 可选的四周墙体
    if params["map"].get("border_wall", False):
        for x in range(width):
            grid[0][x] = 1
            grid[height - 1][x] = 1
        for y in range(height):
            grid[y][0] = 1
            grid[y][width - 1] = 1

    # 2) 在围墙上开门洞；门洞只对配置中明确给出的格生效
    for opening in params["map"].get("entrances", []):
        side = opening.get("side", "south")
        a, b = int(opening["x0"]), int(opening["x1"])
        if side == "south":
            y = int(opening.get("row", height - 1))
            for x in range(a, b + 1):
                if 0 <= x < width and 0 <= y < height:
                    grid[y][x] = 0
        elif side == "north":
            y = int(opening.get("row", 0))
            for x in range(a, b + 1):
                if 0 <= x < width and 0 <= y < height:
                    grid[y][x] = 0
        elif side in ("west", "east"):
            # 对东西门，配置沿用 x0..x1 表示行区间
            x = int(opening.get("col", 0 if side == "west" else width - 1))
            for y in range(a, b + 1):
                if 0 <= x < width and 0 <= y < height:
                    grid[y][x] = 0
        else:
            raise ValueError("未知 entrance side: " + str(side))

    # 3) 静态设施障碍（闭区间）
    for ob in params.get("obstacles", []):
        for y in range(int(ob["y0"]), int(ob["y1"]) + 1):
            for x in range(int(ob["x0"]), int(ob["x1"]) + 1):
                if 0 <= x < width and 0 <= y < height:
                    grid[y][x] = 1
    return grid


def map_inflate(grid, R=1):
    """障碍物按 R 格做含对角的方形形态学膨胀，返回新的 0/1 地图。

    参数
    ----
    grid : list[list[int]]
        原始 0/1 栅格，不会被原地修改。
    R : int
        膨胀半径，单位为格（非负整数）。

    返回
    ----
    list[list[int]]
        1 = 原障碍或新增安全膨胀带（A* 中不可通行），0 = 安全可通行。

    说明：项目 D 若升级为 8 邻域搜索，方形膨胀核可防止对角切角；4 邻域的
    曼哈顿搜索同样可直接使用本掩码。物理意义是机器人外包圆半径向上圆整到
    整格后的保守安全边界。函数签名保持 map_inflate(map, R) 不变。
    """
    if isinstance(R, bool) or not isinstance(R, int):
        raise TypeError("R 必须是非负整数（单位：格）")
    if R < 0:
        raise ValueError("R 必须为非负整数")
    height = len(grid)
    width = len(grid[0]) if height else 0
    if any(len(row) != width for row in grid):
        raise ValueError("栅格必须为矩形")
    expanded = [row[:] for row in grid]
    for y in range(height):
        for x in range(width):
            if grid[y][x] == 1:
                for dy in range(-R, R + 1):
                    ny = y + dy
                    if not (0 <= ny < height):
                        continue
                    row = expanded[ny]
                    for dx in range(-R, R + 1):
                        nx = x + dx
                        if 0 <= nx < width:
                            row[nx] = 1
    return expanded


def display_grid(base, inflated):
    """合成展示栅格：0=自由，1=原障碍，2=新增膨胀带。"""
    height = len(base)
    width = len(base[0]) if height else 0
    out = [[0] * width for _ in range(height)]
    for y in range(height):
        for x in range(width):
            if base[y][x] == 1:
                out[y][x] = 1
            elif inflated[y][x] == 1:
                out[y][x] = 2
    return out


def _inside(grid, point):
    return bool(grid) and 0 <= point[0] < len(grid[0]) and 0 <= point[1] < len(grid)


def check_points(grid, start, goal):
    """校验点是否在自由区；越界按不可通行处理。"""
    start, goal = tuple(start), tuple(goal)
    return {
        "start": list(start),
        "goal": list(goal),
        "start_free": _inside(grid, start) and grid[start[1]][start[0]] == 0,
        "goal_free": _inside(grid, goal) and grid[goal[1]][goal[0]] == 0,
    }


def bfs_reachable(grid, start, goal):
    """4 邻域 BFS，仅用于 A 的连通性/死胡同校验，返回 (是否可达, 最短步数)。"""
    start, goal = tuple(start), tuple(goal)
    if not (_inside(grid, start) and _inside(grid, goal)):
        return False, None
    if grid[start[1]][start[0]] == 1 or grid[goal[1]][goal[0]] == 1:
        return False, None
    q = deque([(start[0], start[1], 0)])
    visited = {start}
    while q:
        x, y, d = q.popleft()
        if (x, y) == goal:
            return True, d
        for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            nx, ny = x + dx, y + dy
            if 0 <= nx < len(grid[0]) and 0 <= ny < len(grid) and grid[ny][nx] == 0 and (nx, ny) not in visited:
                visited.add((nx, ny))
                q.append((nx, ny, d + 1))
    return False, None


def bfs_shortest_path(grid, start, goal):
    """返回一条 4 邻域最短格点序列；不可达返回 None。

    该结果用于 A 的地图连通性示意和最小通道宽度复核，不替代成员D的 A* 交付。
    """
    start, goal = tuple(start), tuple(goal)
    if not (_inside(grid, start) and _inside(grid, goal)):
        return None
    if grid[start[1]][start[0]] == 1 or grid[goal[1]][goal[0]] == 1:
        return None
    q = deque([start])
    parent = {start: None}
    while q:
        cur = q.popleft()
        if cur == goal:
            path = []
            while cur is not None:
                path.append(list(cur))
                cur = parent[cur]
            path.reverse()
            return path
        x, y = cur
        for dx, dy in ((1, 0), (0, 1), (-1, 0), (0, -1)):
            nxt = (x + dx, y + dy)
            if 0 <= nxt[0] < len(grid[0]) and 0 <= nxt[1] < len(grid) and grid[nxt[1]][nxt[0]] == 0 and nxt not in parent:
                parent[nxt] = cur
                q.append(nxt)
    return None


def count_values(grid):
    """统计一个矩形栅格中 0/1 的个数。"""
    free = blocked = 0
    for row in grid:
        for value in row:
            if value == 1:
                blocked += 1
            else:
                free += 1
    return {"free": free, "blocked": blocked, "total": free + blocked}


def to_ascii(grid, start=None, goal=None):
    """输出字符地图：.=自由，#=障碍，S=起点，G=终点。"""
    height = len(grid)
    lines = []
    for y in range(height):
        row = []
        for x in range(len(grid[y])):
            if start is not None and [x, y] == list(start):
                row.append("S")
            elif goal is not None and [x, y] == list(goal):
                row.append("G")
            else:
                row.append("#" if grid[y][x] == 1 else ".")
        lines.append("".join(row))
    return "\n".join(lines)


def to_display_ascii(base, inflated, start=None, goal=None):
    """膨胀后字符地图：.=安全可走，#=原障碍，+=新增膨胀带，S/G=起终点。"""
    disp = display_grid(base, inflated)
    lines = []
    for y, row in enumerate(disp):
        out = []
        for x, v in enumerate(row):
            if start is not None and [x, y] == list(start):
                out.append("S")
            elif goal is not None and [x, y] == list(goal):
                out.append("G")
            else:
                out.append("#" if v == 1 else ("+" if v == 2 else "."))
        lines.append("".join(out))
    return "\n".join(lines)


def verify_wall_and_entrance(grid, params):
    """检查边界墙及入口格。返回字典，供测试与报告共用。"""
    height, width = len(grid), len(grid[0])
    allowed_north, allowed_south, allowed_west, allowed_east = set(), set(), set(), set()
    for opening in params["map"].get("entrances", []):
        side = opening.get("side", "south")
        a, b = int(opening["x0"]), int(opening["x1"])
        if side == "south":
            allowed_south.update((x, int(opening.get("row", height - 1))) for x in range(a, b + 1))
        elif side == "north":
            allowed_north.update((x, int(opening.get("row", 0))) for x in range(a, b + 1))
        elif side == "west":
            x = int(opening.get("col", 0))
            allowed_west.update((x, y) for y in range(a, b + 1))
        elif side == "east":
            x = int(opening.get("col", width - 1))
            allowed_east.update((x, y) for y in range(a, b + 1))
    wall_cells_ok = True
    if params["map"].get("border_wall", False):
        for x in range(width):
            wall_cells_ok &= (grid[0][x] == 0 if (x, 0) in allowed_north else grid[0][x] == 1)
            wall_cells_ok &= (grid[height - 1][x] == 0 if (x, height - 1) in allowed_south else grid[height - 1][x] == 1)
        for y in range(height):
            wall_cells_ok &= (grid[y][0] == 0 if (0, y) in allowed_west else grid[y][0] == 1)
            wall_cells_ok &= (grid[y][width - 1] == 0 if (width - 1, y) in allowed_east else grid[y][width - 1] == 1)
    entrance_checks = []
    for c in params.get("validation", {}).get("expected_entrance_cells_free", []):
        entrance_checks.append({"cell": c, "free": _inside(grid, tuple(c)) and grid[c[1]][c[0]] == 0})
    for opening in params["map"].get("entrances", []):
        side = opening.get("side", "south")
        y = int(opening.get("row", height - 1)) if side == "south" else 0
        for x in range(int(opening["x0"]), int(opening["x1"]) + 1):
            entrance_checks.append({"cell": [x, y], "free": grid[y][x] == 0})
    return {"border_wall_complete": bool(wall_cells_ok), "entrances": entrance_checks}


if __name__ == "__main__":
    p = load_parameters()
    base = build_grid(p)
    inf = map_inflate(base, p["robot"]["radius_cells"])
    print(to_ascii(base, p["start"], p["goal"]))
    print("\n" + to_display_ascii(base, inf, p["start"], p["goal"]))
    print("\n起终点校验:", check_points(inf, p["start"], p["goal"]))
    print("BFS:", bfs_reachable(inf, p["start"], p["goal"]))
    print("统计:", count_values(base), "->", count_values(inf))
