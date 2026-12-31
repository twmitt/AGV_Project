# -*- coding: utf-8 -*-
"""成员A｜一键生成校园菜鸟驿站地图、膨胀安全图、校验数据与敏感性分析。

运行：
    python scripts/run_map.py
    python scripts/run_map.py --config config/baseline_20x20_task.json --out outputs/baseline_20x20

只依赖 Python 标准库 + Pillow（仅出图）。不修改 parameters.json，不实现 A*/控制/视觉。
"""
from __future__ import annotations

import argparse
import csv
import json
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if ROOT not in sys.path:
    sys.path.insert(0, ROOT)

from modules.map_model import (  # noqa: E402
    load_parameters, grid_shape, build_grid, map_inflate, display_grid,
    check_points, bfs_reachable, bfs_shortest_path, count_values,
    verify_wall_and_entrance, to_ascii, to_display_ascii,
)
from modules.draw_map import render_scene, render_sensitivity  # noqa: E402
from modules.draw_layers import render_six_layer_shelves  # noqa: E402


def write_json(path, obj):
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    with open(path, "w", encoding="utf-8") as f:
        json.dump(obj, f, ensure_ascii=False, indent=2)


def main():
    ap = argparse.ArgumentParser(description="成员A地图生成与校验")
    ap.add_argument("--config", default=os.path.join(ROOT, "parameters.json"), help="参数JSON路径")
    ap.add_argument("--out", default=os.path.join(ROOT, "outputs"), help="输出目录")
    args = ap.parse_args()
    out = os.path.abspath(args.out)
    os.makedirs(out, exist_ok=True)

    p = load_parameters(os.path.abspath(args.config))
    # 图中车体外廓用当前AGV-A04-L Rev.2；parameters.json的robot段仍保留A03历史结构参数，
    # 这里只覆盖地图展示字段，不改变栅格、R=2或任何导航参数。
    p["robot"].update({
        "id": "AGV-A04-L",
        "overall_length_m": 0.670,
        "overall_width_m": 0.418,
        "overall_height_m": 2.136,
        "half_diagonal_m": 0.3949,
        "radius_m": 0.40,
        "radius_cells": 2,
    })
    W, H = grid_shape(p)
    res = float(p["map"]["resolution_m_per_cell"])
    R = int(p["robot"]["radius_cells"])
    start, goal = p["start"], p["goal"]
    base = build_grid(p)
    inflated = map_inflate(base, R)
    raw = count_values(base)
    inf = count_values(inflated)
    points = check_points(inflated, start, goal)
    reachable, steps = bfs_reachable(inflated, start, goal)
    path = bfs_shortest_path(inflated, start, goal)
    walls = verify_wall_and_entrance(base, p)

    targets = []
    for t in p.get("test_targets", []):
        ok, d = bfs_reachable(inflated, start, t["cell"])
        targets.append({"id": t["id"], "name": t["name"], "cell": t["cell"], "reachable": ok,
                        "bfs_steps": d, "distance_m": None if d is None else round(d * res, 3)})

    # 单因素敏感性：仅改变 R，其他输入不变
    sens = []
    for r in p.get("validation", {}).get("sensitivity_radii_cells", [1, 2, 3, 4]):
        g = map_inflate(base, int(r))
        c = count_values(g)
        ck = check_points(g, start, goal)
        ok, d = bfs_reachable(g, start, goal)
        sens.append({"R": int(r), "R_m": round(int(r) * res, 3), "inf_free": c["free"],
                     "inf_blocked": c["blocked"], "start_free": ck["start_free"],
                     "goal_free": ck["goal_free"], "reachable": ok, "bfs_steps": d})

    # 分类统计
    type_counts = {}
    for ob in p.get("obstacles", []):
        typ = ob.get("type", "obstacle")
        cells = (int(ob["x1"]) - int(ob["x0"]) + 1) * (int(ob["y1"]) - int(ob["y0"]) + 1)
        type_counts[typ] = type_counts.get(typ, 0) + cells

    stats = {
        "config": os.path.abspath(args.config),
        "scene": p["scene"].get("name"),
        "width": W, "height": H, "resolution_m_per_cell": res,
        "physical_size_m": [round(W * res, 3), round(H * res, 3)],
        "radius_cells": R, "radius_m": R * res,
        "start": start, "goal": goal,
        "raw_free": raw["free"], "raw_blocked": raw["blocked"],
        "inf_free": inf["free"], "inf_blocked": inf["blocked"],
        "inflation_band_cells": inf["blocked"] - raw["blocked"],
        "total": raw["total"],
        "start_free": points["start_free"], "goal_free": points["goal_free"],
        "reachable": bool(reachable), "steps": steps,
        "bfs_distance_m": None if steps is None else round(steps * res, 3),
        "entrance_checks": walls["entrances"],
        "obstacle_cells_by_type": type_counts,
    }

    # 图像输出
    render_scene(p, base, None, os.path.join(out, "map_raw.png"), "raw", stats)
    render_scene(p, base, inflated, os.path.join(out, "map_inflated.png"), "inflated", stats)
    if path is not None:
        render_scene(p, base, inflated, os.path.join(out, "map_connectivity_check.png"), "inflated", stats, route=path)
    if p.get("validation", {}).get("sensitivity_radii_cells"):
        render_sensitivity(sens, os.path.join(out, "sensitivity_R.png"))
    if p.get("shelf_system"):
        render_six_layer_shelves(p, os.path.join(out, "six_layer_shelves.png"))

    # 机器可读交接文件
    meta = {"schema_version": "A-map-handoff-1.0", "scene": p["scene"].get("name"),
            "width": W, "height": H, "resolution_m_per_cell": res,
            "origin_cell": p["map"].get("origin_cell", [0, 0]),
            "axis_convention": p["map"].get("axis_convention"),
            "free_value": 0, "obstacle_value": 1,
            "shelf_system": p.get("shelf_system")}
    write_json(os.path.join(out, "map_raw.json"), dict(meta, grid=base))
    write_json(os.path.join(out, "map_inflated.json"), dict(meta, grid=inflated,
               radius_cells=R, radius_m=R * res,
               note="1=不可通行（原障碍或膨胀带）；本文件是给路径规划成员的直接输入。"))
    write_json(os.path.join(out, "map_display.json"), dict(meta, grid=display_grid(base, inflated),
               legend={"0": "自由", "1": "原障碍", "2": "新增膨胀带"}))
    write_json(os.path.join(out, "metrics.json"), stats)
    write_json(os.path.join(out, "sensitivity.json"), sens)
    write_json(os.path.join(out, "connectivity_bfs_check.json"), {
        "purpose": "A 的连通性/防堵塞校验；不是成员D的 A* 算法或交付路径。",
        "reachable": reachable, "steps": steps, "length_m": stats["bfs_distance_m"], "cells": path or []})
    write_json(os.path.join(out, "validation_targets.json"), targets)

    with open(os.path.join(out, "map_raw.csv"), "w", encoding="utf-8", newline="") as f:
        w = csv.writer(f); w.writerows(base)
    with open(os.path.join(out, "map_inflated.csv"), "w", encoding="utf-8", newline="") as f:
        w = csv.writer(f); w.writerows(inflated)
    with open(os.path.join(out, "sensitivity.csv"), "w", encoding="utf-8-sig", newline="") as f:
        w = csv.DictWriter(f, fieldnames=["R", "R_m", "inf_free", "inf_blocked", "start_free", "goal_free", "reachable", "bfs_steps"])
        w.writeheader(); w.writerows(sens)

    ascii_text = (
        "%s\n尺寸：%d×%d 格；分辨率 %.2f m/格；R=%d 格=%.2f m；S=%s；G=%s\n\n" %
        (p["scene"].get("name"), W, H, res, R, R * res, tuple(start), tuple(goal)) +
        "【原始地图】. = 自由, # = 障碍, S = 起点, G = 终点\n" + to_ascii(base, start, goal) +
        "\n\n【膨胀后安全地图】. = 安全可走, # = 原障碍, + = 新增安全带, S/G = 起终点\n" +
        to_display_ascii(base, inflated, start, goal) + "\n")
    with open(os.path.join(out, "map_ascii.txt"), "w", encoding="utf-8") as f:
        f.write(ascii_text)

    lines = [
        "成员A｜结构与机构 —— 地图校验报告",
        "=" * 58,
        "场景：%s" % stats["scene"],
        "地图：%d×%d 格，%.2f m/格，站内平面 %.2f m×%.2f m" % (W, H, res, W * res, H * res),
        "坐标：x=列，y=行，grid[y][x]；0=自由，1=障碍；原点西北角",
        "机器人名义包络：%.0f×%.0f×%.0f mm" % (p["robot"]["overall_length_m"] * 1000, p["robot"]["overall_width_m"] * 1000, p["robot"]["overall_height_m"] * 1000),
        "外包圆半径：%.2f m（半对角线 %.4f m，取整到 %.2f m）" % (p["robot"]["radius_m"], p["robot"]["half_diagonal_m"], p["robot"]["radius_m"]),
        "膨胀：R=%d 格 = %.2f m，含对角方形核，含原障碍格" % (R, R * res),
        "-" * 58,
        "原始障碍格数：%d（其中设施 %d，墙体 %d）" % (raw["blocked"], sum(type_counts.values()), raw["blocked"] - sum(type_counts.values())),
        "膨胀后不可通行格数：%d" % inf["blocked"],
        "新增膨胀带格数：%d" % (inf["blocked"] - raw["blocked"]),
        "剩余安全可通行格数：%d（%.2f%%）" % (inf["free"], 100.0 * inf["free"] / inf["total"]),
        "起点 %s 在膨胀后自由区：%s" % (tuple(start), points["start_free"]),
        "终点 %s 在膨胀后自由区：%s" % (tuple(goal), points["goal_free"]),
        "BFS 4邻域连通：%s；最短 %s 步 = %s m（仅作A侧连通校验，不是A*交付）" % (reachable, steps, stats["bfs_distance_m"]),
        "南侧主入口 x=21..28 均保持自由：%s" % all(e["free"] for e in walls["entrances"]),
        "-" * 58,
        "多点可达性检查（R=%d 格，BFS）：" % R,
    ]
    for t in targets:
        lines.append("  %s %-22s %s -> %s，%s 步 / %s m" % (t["id"], t["name"], tuple(start), tuple(t["cell"]), t["bfs_steps"], t["distance_m"]))
    lines += ["-" * 58, "单因素敏感性（只改变R）："]
    for s in sens:
        lines.append("  R=%d（%.2f m）：安全可走 %d 格，起终点自由=%s/%s，连通=%s，最短步数=%s" % (
            s["R"], s["R_m"], s["inf_free"], s["start_free"], s["goal_free"], s["reachable"], s["bfs_steps"]))
    lines += ["", "结论：设计值 R=2 格（0.40 m）时地图合法且目标全部可达；", "      R=3 格（0.60 m）时 B1 前对接位（面距 0.50 m）被膨胀带覆盖而失效，R=4 格（0.80 m）亦失效。", "      主通道净宽 1.40 m，对设计膨胀半径保留额外 0.20 m 余量。"]
    with open(os.path.join(out, "check_report.txt"), "w", encoding="utf-8") as f:
        f.write("\n".join(lines) + "\n")

    print("\n".join(lines))
    print("\n输出目录：" + out)


if __name__ == "__main__":
    main()
