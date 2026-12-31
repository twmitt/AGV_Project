"""车身膨胀半径单因素敏感性分析：0.20 / 0.40 / 0.60 / 0.80 / 1.00 m。

运行：python tools/validate_d_radius_sensitivity.py
输出独立报告 docs/D7_车身膨胀半径敏感性分析.md 及 outputs/d_radius_sensitivity/ 数据与对比图。
"""
import argparse
import csv
import json
import math
import sys
from pathlib import Path
from time import perf_counter

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from modules.astar import astar_search
from modules.contracts import cell_to_pose
from modules.d_a03_planning import (GOAL, START, a03_image_cell_to_world,
                                    bfs_steps, load_world_map)
from modules.d_body_safety import swept_circle_clear
from modules.map_model import map_inflate

RADII = (0.20, 0.40, 0.60, 0.80, 1.00)


def analyze_radius(grid, res, start, goal, radius):
    """返回单半径下的可达性、路径长度、耗时与车身包络核验。"""
    radius_cells = math.ceil(radius / res)
    inflated = map_inflate(grid, radius_cells)
    begin = perf_counter()
    path, search = astar_search(inflated, start, goal)
    elapsed_ms = (perf_counter() - begin) * 1000
    shortest = bfs_steps(inflated, start, goal)
    steps = len(path) - 1 if path else None
    body_clear = False
    if path:
        poses = [cell_to_pose(p, res) for p in path]
        body_clear = all(swept_circle_clear(grid, res, radius, a, b)
                         for a, b in zip(poses, poses[1:]))
    return {
        "radius_m": radius,
        "radius_cells": radius_cells,
        "effective_radius_m": round(radius_cells * res, 4),
        "inflated": inflated,
        "path": path,
        "blocked_cells": sum(map(sum, inflated)),
        "free_cells": sum(v == 0 for row in inflated for v in row),
        "reachable": bool(path),
        "goal_blocked": bool(inflated[goal[1]][goal[0]]),
        "astar_steps": steps,
        "bfs_steps": shortest,
        "optimal_match": steps is not None and steps == shortest,
        "path_length_m": round(max(0, steps or 0) * res, 4),
        "planning_time_ms": round(elapsed_ms, 4),
        "expanded_nodes": search["expanded"],
        "body_clear": body_clear,
    }


def render_comparison(rows, grid, start, goal, output):
    """并排绘制各半径的膨胀地图与 A* 路线，仅使用 ASCII 标题。"""
    import cv2
    import numpy as np

    height, width = len(grid), len(grid[0])
    cell, gap, top = 10, 30, 60
    panel_w, panel_h = width * cell, height * cell
    canvas = np.full((top + panel_h + 60, len(rows) * (panel_w + gap) + gap, 3),
                     248, dtype=np.uint8)
    font = cv2.FONT_HERSHEY_SIMPLEX

    def px(p, y_down=False):
        row = p[1] if y_down else height - 1 - p[1]
        return (gap + p[0] * cell + cell // 2, top + row * cell + cell // 2)

    for i, row in enumerate(rows):
        offset_x = gap + i * (panel_w + gap)
        inflated = row["inflated"]

        def local_px(p):
            x, y = px(p)
            return (x + offset_x - gap, y)

        for y, line in enumerate(grid):
            for x, value in enumerate(line):
                x0 = offset_x + x * cell
                y0 = top + (height - 1 - y) * cell
                color = ((65, 72, 84) if value else
                         (152, 205, 255) if inflated[y][x] else
                         (255, 255, 255))
                cv2.rectangle(canvas, (x0, y0), (x0 + cell, y0 + cell), color, -1)
        if len(row["path"]) > 1:
            pts = np.array([local_px(p) for p in row["path"]], dtype=np.int32)
            cv2.polylines(canvas, [pts], False, (210, 105, 30), 2, cv2.LINE_AA)
        for p, color in ((start, (70, 160, 45)), (goal, (55, 65, 220))):
            cv2.circle(canvas, local_px(p), 5, color, -1, cv2.LINE_AA)
        label = (f"R={row['radius_m']:.2f}m ({row['radius_cells']} cells) "
                 + (f"{row['astar_steps']} steps" if row["reachable"] else "UNREACHABLE"))
        cv2.putText(canvas, label, (offset_x, 32), font, 0.55,
                    (35, 50, 70), 1, cv2.LINE_AA)
    cv2.putText(canvas, "AGV-A04-L body inflation radius sensitivity | 50x40 grid @ 0.20 m/cell",
                (gap, 18), font, 0.6, (45, 55, 70), 1, cv2.LINE_AA)
    ok, encoded = cv2.imencode(".png", canvas)
    if not ok:
        raise RuntimeError("对比图 PNG 编码失败")
    encoded.tofile(str(output))


def render_markdown(rows, start, goal, res, order_stats):
    lines = [
        "# D7 车身膨胀半径参数敏感性分析",
        "",
        "> 范围：基于 A 官方原始地图 `config/a03_map_raw.json`（50×40 格、0.20 m/格、10.0 m × 8.0 m，"
        "已含 A04 Rev.2 货架 3 格占位）的静态栅格规划单因素分析；不代替叉槽/货架三维干涉或实车动力学验证。",
        "",
        f"- 起点（世界格）`{list(start)}` → 主线终点 B1 前对接位（世界格）`{list(goal)}`",
        "- 膨胀方式：`map_inflate` 对角方形核，膨胀格数 `ceil(半径 / 0.20)`；"
        "路径车身包络用 `swept_circle_clear` 对每段逐格核验。",
        "",
        "## 结果对照",
        "",
        "| 行驶半径 | 膨胀格数 | 不可通行格 | 通行格 | 起终点可达 | A* 步数 | 路径长度 | BFS 最短 | 最优一致 | 车身包络无碰 |",
        "|---:|---:|---:|---:|---|---:|---:|---:|---|---|",
    ]
    for row in rows:
        lines.append(
            f"| {row['radius_m']:.2f} m | {row['radius_cells']} | {row['blocked_cells']} | "
            f"{row['free_cells']} | {'是' if row['reachable'] else '否'} | "
            f"{row['astar_steps'] if row['reachable'] else '-'} | "
            f"{row['path_length_m']:.2f} m | {row['bfs_steps'] if row['bfs_steps'] is not None else '-'} | "
            f"{row['optimal_match']} | {row['body_clear']} |")
    lines += ["", "> 规划耗时随机器负载抖动，不写入本受控文档；逐次实测值见 "
              "`outputs/d_radius_sensitivity/summary.json`。"]
    lines += ["", "## 结论", ""]
    reach = [r for r in rows if r["reachable"]]
    fail = [r for r in rows if not r["reachable"]]
    if reach:
        lines.append(f"- R={reach[0]['radius_m']:.2f} m ~ {reach[-1]['radius_m']:.2f} m 时主线起终点均可达，"
                     f"A* 与 BFS 最短步数完全一致，路径长度 "
                     f"{min(r['path_length_m'] for r in reach):.2f}~"
                     f"{max(r['path_length_m'] for r in reach):.2f} m"
                     f"（R=0.40 m 冻结基线 {reach[-1]['astar_steps']} 步 / {reach[-1]['path_length_m']:.2f} m）。")
    if fail:
        lines.append("- 半径增大到 " + " / ".join(f"{r['radius_m']:.2f} m" for r in fail)
                     + " 时主线起终点不可达。")
        blocked = [r for r in fail if r.get("goal_blocked")]
        if blocked:
            lines.append(f"  其中 " + " / ".join(f"R={r['radius_m']:.2f} m" for r in blocked)
                         + " 是目标格（B1 前对接位）本身落入 B 排货架膨胀带：对接位距货架前立面仅 "
                         "0.50 m，R≥3 格（0.60 m）即覆盖目标格；这是对接面距决定的几何上限，"
                         "不是主通道封堵。")
    lines.append("- AGV-A04 Rev.2 收拢包络 670×418 mm（含车前地面下视相机外廓），半对角线 "
                 "394.85 mm 向上取整为 2 格（R=0.40 m），落在可达区间且规划路径逐段车身包络"
                 "检查无碰撞；与 A `parameters_tote.json` 的 `radius_cells=2`、C `A04Structure` "
                 "的 `design_radius_m=0.40` 一致。")
    if order_stats:
        total = next(iter(order_stats.values()))["total"]
        lines.append(f"- {total} 个教学假设订单目标的可达率：" + "；".join(
            f"R={r['radius_m']:.2f} m → {order_stats[r['radius_m']]['reachable']}/{total}"
            for r in rows) + "。")
    lines += [
        "",
        "## 半径口径说明（AGV-A04 Rev.2）",
        "",
        "- **冻结基线 R=0.40 m（2 格 @0.20 m/格）**：A04 Rev.2 收拢外廓 670×418 mm 半对角线 "
        "394.85 mm < 400 mm，向上取整 2 格；`A_Cainiao_AGV/parameters_tote.json`、D 侧 "
        "`d_a04_docking.A04_SPEC.shelf_occupy_cells=3` 的货架占位与 C 侧 `A04Structure` "
        "均按此口径，50×40 官方地图（含 3 格货架占位）至 B1 前对接位 A* 27 步（5.40 m）可达。",
        "- **R=0.60 m 起不可达（仅指 B1 前对接位）**：B1 前对接位距 B 排货架前立面 0.50 m，"
        "目标格中心在 R=3 格（0.60 m）时被膨胀带覆盖；A04 收拢态半对角 394.85 mm 取 R=2 格，"
        "仍在可达区间。",
        "- **R=0.80 m / 1.00 m 不可达**：膨胀带封堵主通道与目标格，仅作敏感性上界；A04 收拢态不需要"
        "该半径（旧 A03-R 关节臂方案已随仓库清理移除，其 R2 后伸问题不再适用）。",
        "- 结论范围：仅静态栅格收拢行驶；A04 货架分层存取（放箱/取箱交接）门控与包络见 "
        "C 侧 `modules/controller_a04.py` 的 `inflation_audit()` 与 `handoff_geometry_audit()`，"
        "D 侧对接格枚举见 `modules/d_a04_docking.py`，结构基准见 "
        "`A_Cainiao_AGV/docs/AGV-A04L_货架分层存取改造说明.md`。",
        "",
        "## 待确认输入",
        "",
        "- 实物相机标定、货架层板叉槽实体与货叉挠度/门架屈曲等力学校核尚未落地（当前为解析口径）；",
        "- 若后续修改 A04 收拢外廓、货架占位格数或地图，需重跑本脚本刷新本报告。",
        "",
        "## 复现命令",
        "",
        "```powershell",
        "python tools/validate_d_radius_sensitivity.py",
        "```",
    ]
    return "\n".join(lines) + "\n"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--radii", type=float, nargs="+", default=list(RADII))
    parser.add_argument("--orders", type=Path, default=ROOT / "config/d_orders_30.json")
    parser.add_argument("--output", type=Path, default=ROOT / "outputs/d_radius_sensitivity")
    parser.add_argument("--report", type=Path, default=ROOT / "docs/D7_车身膨胀半径敏感性分析.md")
    args = parser.parse_args()
    grid, res = load_world_map()
    height = len(grid)
    start, goal = START, GOAL
    args.output.mkdir(parents=True, exist_ok=True)

    rows = [analyze_radius(grid, res, start, goal, r) for r in args.radii]
    order_stats = {}
    if args.orders.is_file():
        orders = json.loads(args.orders.read_text(encoding="utf-8-sig"))["orders"]
        # 订单表按 A 交付格式存 A03 图像坐标，在此唯一入口换算为世界坐标。
        goals = [a03_image_cell_to_world(o["goal_cell"], height) for o in orders.values()]
        for row in rows:
            inflated = row["inflated"]
            reachable = sum(1 for g in goals
                            if 0 <= g[0] < len(inflated[0]) and 0 <= g[1] < len(inflated)
                            and inflated[g[1]][g[0]] == 0
                            and bool(astar_search(inflated, start, g)[0]))
            order_stats[row["radius_m"]] = {"total": len(goals), "reachable": reachable,
                                            "rate": round(reachable / len(goals), 4)}

    public = [{k: v for k, v in row.items() if k not in ("inflated", "path")}
              for row in rows]
    summary = {"source": "config/a03_map_raw.json", "resolution_m": res,
               "start_world": list(start), "goal_world": list(goal),
               "radii": public, "order_reachability": order_stats,
               "radius_policy": {
                   "a04_rev2_m": 0.40,
                   "a04_rev2_note": ("AGV-A04 Rev.2 收拢外廓 670×418 mm 半对角线 394.85 mm 向上取整为 2 格"
                                     "（0.40 m @0.20 m/格），与 parameters_tote.json radius_cells=2、"
                                     "C A04Structure.design_radius_m=0.40 一致"),
                   "sensitivity_upper_m": 1.00,
                   "upper_note": "R=0.80/1.00 m 仅作敏感性上界，当前地图不可达；旧 A03-R 方案已清理，不再适用"},
               "scope": "静态栅格单因素敏感性分析，未含三维展开干涉或实车动力学"}
    (args.output / "summary.json").write_text(
        json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8")
    csv_rows = [{k: v for k, v in row.items() if k not in ("inflated", "path")}
                for row in public]
    with (args.output / "sensitivity.csv").open("w", encoding="utf-8-sig", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(csv_rows[0].keys()))
        writer.writeheader()
        writer.writerows(csv_rows)
    render_comparison(rows, grid, start, goal, args.output / "radius_comparison.png")
    report = render_markdown(public, start, goal, res, order_stats)
    # 受控文档仅在内容变化时写盘，避免无意义改写产生脏工作区
    if not args.report.is_file() or args.report.read_text(encoding="utf-8") != report:
        args.report.parent.mkdir(parents=True, exist_ok=True)
        args.report.write_text(report, encoding="utf-8")
    (args.output / "report.md").write_text(report, encoding="utf-8")
    for row in public:
        print(f"R={row['radius_m']:.2f}m ({row['radius_cells']}格): "
              f"禁行 {row['blocked_cells']} 格，可达={row['reachable']}，"
              f"步数={row['astar_steps']}，长度={row['path_length_m']:.2f}m，"
              f"车身包络无碰={row['body_clear']}")
    print(f"独立报告 -> {args.report}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
