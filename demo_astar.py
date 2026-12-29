"""D 的 A* 示例。使用独立测试地图，不依赖 A/B/C 的实现。"""
import json
import csv
from pathlib import Path

from modules.astar import astar_search
from modules.path_analysis import analyze_path
from modules.path_visualization import save_path_image

RESOLUTION_M = json.loads(
    (Path(__file__).resolve().parent / "config" / "station_params.json").read_text(encoding="utf-8-sig")
)["resolution_m"]
START = (2, 4)
GOAL = (16, 4)


def example_grid():
    """20×20 地图，x=9 的墙从 y=0 延伸到 y=10。

    仅用于验证点机器人四邻域最短路。正式小车应使用 A 提供的膨胀地图。
    """
    grid = [[0] * 20 for _ in range(20)]
    for y in range(11):
        grid[y][9] = 1
    return grid


def render_grid(grid, path, start, goal):
    """从大 y 到小 y 显示，和项目世界坐标方向一致。"""
    route = set(path)
    lines = []
    for y in range(len(grid) - 1, -1, -1):
        row = []
        for x in range(len(grid[y])):
            p = (x, y)
            row.append("S" if p == start else "G" if p == goal else
                       "#" if grid[y][x] else "*" if p in route else ".")
        lines.append(f"{y:02d} " + " ".join(row))
    lines.append("   " + " ".join(str(x % 10) for x in range(max(map(len, grid)))))
    return "\n".join(lines)


def main():
    out = Path(__file__).resolve().parent / "outputs" / "d_astar"
    out.mkdir(parents=True, exist_ok=True)
    grid = example_grid()
    path, search_stats = astar_search(grid, START, GOAL)
    with (out / "path.csv").open("w", encoding="utf-8", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["step", "x", "y"])
        writer.writerows((i, x, y) for i, (x, y) in enumerate(path))
    result = analyze_path(grid, path, RESOLUTION_M)
    save_path_image(grid, path, START, GOAL, out / "astar_path.png",
                    resolution_m=RESOLUTION_M)
    # 此示例包含一面墙，必须到 y=11 才能从墙上方通过。
    manual_steps = abs(GOAL[0] - START[0]) + 2 * (11 - START[1])
    result.update(steps=max(0, len(path) - 1), manual_steps=manual_steps,
                  matches_manual=bool(path) and len(path) - 1 == manual_steps,
                  search_stats=search_stats)
    picture = render_grid(grid, path, START, GOAL)
    (out / "map.txt").write_text(picture + "\n", encoding="utf-8")
    (out / "analysis.json").write_text(json.dumps(result, ensure_ascii=False, indent=2),
                                       encoding="utf-8")
    print(picture)
    print(json.dumps(result, ensure_ascii=False, indent=2))
    print(f"Results: {out}")


if __name__ == "__main__":
    main()
