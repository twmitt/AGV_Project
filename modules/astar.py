"""四邻域 A*，输入应为 A 提供的膨胀地图。"""
import csv
from heapq import heappop, heappush
from itertools import count
from pathlib import Path
from time import perf_counter


def astar_search(grid, start, goal):
    """返回 (path, stats)。不可达或端点禁行时 path=[]。"""
    begin = perf_counter()
    stats = {"expanded": 0, "frontier_peak": 0, "elapsed_ms": 0.0}

    def finish(path):
        stats["elapsed_ms"] = (perf_counter() - begin) * 1000
        return path, stats

    if not grid:
        return finish([])
    width, height = len(grid[0]), len(grid)
    if any(len(row) != width for row in grid):
        raise ValueError("地图必须为矩形")
    if not width:
        return finish([])
    start, goal = tuple(start), tuple(goal)
    if any(len(p) != 2 or any(type(v) is not int for v in p) for p in (start, goal)):
        raise ValueError("起终点必须为两个整数坐标")

    def valid(p):
        x, y = p
        return 0 <= x < width and 0 <= y < height and grid[y][x] == 0

    def heuristic(p):
        return abs(p[0] - goal[0]) + abs(p[1] - goal[1])

    if not valid(start) or not valid(goal):
        return finish([])
    serial = count()
    # 同 f 时优先选 g 较大的节点，使等价路线的选择稳定。
    frontier = [(heuristic(start), 0, next(serial), start)]
    cost, parent = {start: 0}, {start: None}
    stats["frontier_peak"] = 1
    while frontier:
        _, negative_g, _, current = heappop(frontier)
        g = -negative_g
        if g != cost.get(current):
            continue
        stats["expanded"] += 1
        if current == goal:
            path = []
            while current is not None:
                path.append(current)
                current = parent[current]
            return finish(path[::-1])
        x, y = current
        for nxt in ((x+1, y), (x-1, y), (x, y+1), (x, y-1)):
            if not valid(nxt):
                continue
            new_g = g + 1
            if new_g < cost.get(nxt, float("inf")):
                cost[nxt], parent[nxt] = new_g, current
                heappush(frontier, (new_g + heuristic(nxt), -new_g, next(serial), nxt))
        stats["frontier_peak"] = max(stats["frontier_peak"], len(frontier))
    return finish([])


def astar_plan(grid, start, goal, output_csv=None):
    """兼容原接口，返回格点路径，可选保存 step,x,y。"""
    path, _ = astar_search(grid, start, goal)
    if output_csv and path:
        target = Path(output_csv)
        target.parent.mkdir(parents=True, exist_ok=True)
        with target.open("w", newline="", encoding="utf-8") as f:
            writer = csv.writer(f)
            writer.writerow(["step", "x", "y"])
            writer.writerows((i, x, y) for i, (x, y) in enumerate(path))
    return path


if __name__ == "__main__":
    from demo_astar import main
    main()
