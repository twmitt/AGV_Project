"""核算 6×6 货架主线地图与手算示例的 A* 路线，记录重复搜索耗时。"""
import argparse
import csv
import json
import math
import platform
import statistics
import sys
from collections import deque
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from modules.astar import astar_search
from modules.d_a03_planning import GOAL, START, load_world_map
from modules.map_model import map_inflate


def bfs_distance(grid, start, goal):
    """用广度优先搜索独立核对四邻域最少步数，无法到达时返回 None。"""
    height, width = len(grid), len(grid[0])
    def free(point):
        x, y = point
        return 0 <= x < width and 0 <= y < height and grid[y][x] == 0

    if not free(start) or not free(goal):
        return None
    queue = deque([(start, 0)])
    seen = {start}
    while queue:
        (x, y), distance = queue.popleft()
        if (x, y) == goal:
            return distance
        for point in ((x+1, y), (x-1, y), (x, y+1), (x, y-1)):
            if free(point) and point not in seen:
                seen.add(point)
                queue.append((point, distance + 1))
    return None


def check_path(grid, start, goal, path, distance):
    if distance is None:
        return not path
    if not path or path[0] != start or path[-1] != goal or len(path) - 1 != distance:
        return False
    height, width = len(grid), len(grid[0])
    if any(not (0 <= x < width and 0 <= y < height and grid[y][x] == 0)
           for x, y in path):
        return False
    return all(abs(a[0]-b[0]) + abs(a[1]-b[1]) == 1
               for a, b in zip(path, path[1:]))


def benchmark(grid, start, goal, repeats):
    distance = bfs_distance(grid, start, goal)
    path, stats = astar_search(grid, start, goal)
    if not check_path(grid, start, goal, path, distance):
        raise AssertionError("A* 路线与独立 BFS 核算不一致")
    for _ in range(10):
        astar_search(grid, start, goal)
    times = []
    for _ in range(repeats):
        current, timing = astar_search(grid, start, goal)
        if current != path:
            raise AssertionError("重复运行路线不一致")
        times.append(timing["elapsed_ms"])
    times.sort()
    return {"width": len(grid[0]), "height": len(grid), "bfs_steps": distance,
            "path_points": len(path), "expanded": stats["expanded"],
            "frontier_peak": stats["frontier_peak"], "repeats": repeats,
            "min_ms": times[0], "median_ms": statistics.median(times),
            "p95_ms": times[math.ceil(0.95 * repeats) - 1], "max_ms": times[-1],
            "verified": True, "path": path}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--repeats", type=int, default=500)
    parser.add_argument("--output", type=Path, default=ROOT / "outputs" / "astar_benchmark")
    args = parser.parse_args()
    if args.repeats < 1:
        parser.error("重复次数必须为正整数")
    # 示例地图已经是规划用地图，不再额外膨胀。
    detour = [[0] * 5 for _ in range(5)]
    detour[0][2] = detour[1][2] = 1
    blocked = [[int(x == 2) for x in range(5)] for _ in range(5)]
    grid, _ = load_world_map()
    cases = {"a04_map": (map_inflate(grid, 2), START, GOAL),
             "manual_detour": (detour, (0, 0), (4, 0)),
             "unreachable": (blocked, (0, 0), (4, 0))}
    results = {name: benchmark(*case, args.repeats) for name, case in cases.items()}
    report = {"python": platform.python_version(), "platform": platform.platform(),
              "timing_scope": "astar_search only, excludes map loading and inflation",
              "cases": results}
    args.output.mkdir(parents=True, exist_ok=True)
    (args.output / "report.json").write_text(json.dumps(report, ensure_ascii=False, indent=2),
                                            encoding="utf-8")
    with (args.output / "summary.csv").open("w", newline="", encoding="utf-8-sig") as f:
        fields = ["case"] + [key for key in next(iter(results.values())) if key != "path"]
        writer = csv.DictWriter(f, fieldnames=fields)
        writer.writeheader()
        for name, result in results.items():
            writer.writerow({"case": name, **{k: v for k, v in result.items() if k != "path"}})
    for name, result in results.items():
        print(f"{name}: steps={result['bfs_steps']}, expanded={result['expanded']}, "
              f"median={result['median_ms']:.4f} ms, p95={result['p95_ms']:.4f} ms")


if __name__ == "__main__":
    main()
