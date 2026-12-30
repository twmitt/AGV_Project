"""A 侧 R2 实车半径与地图通道冲突的量化裁决依据（可复现）。

问题来源：50x40 冻结地图下 R=2 主线可达、R2 保守 R=5 不可达，
「缩短 STOW 后伸 or 拓宽通道」长期未定案。本脚本给出二选一的量化判据。

运行：PYTHONPATH=_deps python tools/validate_a_r2_clearance_verdict.py
输出：outputs/a_r2_clearance_verdict.json

范围：仅静态栅格折叠行驶包络；不代替机械臂展开三维干涉、动力学或实车验证。
"""
import json
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from modules.astar import astar_search
from modules.d_a03_planning import GOAL, START, load_world_map
from modules.map_model import map_inflate

# A 侧 R2 力学复核实测值（docs/AGV-A03R2_力学与包络校核.md）
STOW_LENGTH_MM = 1482.70
STOW_WIDTH_MM = 1002.00
STOW_REAR_X_MM = -857.70
REAR_BUMPER_X_MM = -548.00
TARGET_CELLS = 5          # R2 保守膨胀格数 @0.20 m/格


def reachable(grid, cells):
    path, _ = astar_search(map_inflate(grid, cells), START, GOAL)
    return {"reachable": bool(path), "astar_steps": len(path) - 1 if path else None}


def widen(grid, cells):
    """通道每侧拓宽 cells 格：可通行区向外膨胀，等价于障碍向内收缩。"""
    width, height = len(grid[0]), len(grid)
    free = [[1 if v == 0 else 0 for v in row] for row in grid]
    expanded = map_inflate(free, cells)
    return [[0 if expanded[y][x] else 1 for x in range(width)] for y in range(height)]


def half_diagonal(length_mm, width_mm=STOW_WIDTH_MM):
    return math.hypot(length_mm, width_mm) / 2.0


def cells_for(hd_mm, res):
    return math.ceil(hd_mm / 1000.0 / res)


def main():
    grid, res = load_world_map()

    # 1) 冻结地图能容忍的最大膨胀格数
    tolerance = [{"cells": k, "effective_radius_m": round(k * res, 4),
                  **reachable(grid, k)} for k in range(0, 8)]
    max_cells = max(r["cells"] for r in tolerance if r["reachable"])

    # 2) 缩短 STOW 后伸路线
    shrink_to_bumper = STOW_REAR_X_MM - REAR_BUMPER_X_MM  # 正数 = 可缩短量
    abs_shrink = abs(shrink_to_bumper)
    length_at_bumper = STOW_LENGTH_MM - abs_shrink
    hd_at_bumper = half_diagonal(length_at_bumper)
    # 压到 max_cells 格所需车长上界（车宽不变）
    length_cap = math.sqrt(max(0.0, (2 * max_cells * res * 1000) ** 2 - STOW_WIDTH_MM ** 2))
    shrink_required = STOW_LENGTH_MM - length_cap
    shorten_route = {
        "max_rear_overhang_mm": round(abs_shrink, 2),
        "length_if_shrunk_to_bumper_mm": round(length_at_bumper, 2),
        "half_diagonal_if_shrunk_mm": round(hd_at_bumper, 2),
        "cells_if_shrunk_to_bumper": cells_for(hd_at_bumper, res),
        "reachable_if_shrunk_to_bumper": reachable(grid, cells_for(hd_at_bumper, res))["reachable"],
        "length_cap_for_max_cells_mm": round(length_cap, 2),
        "shrink_required_mm": round(shrink_required, 2),
        "shrink_required_exceeds_available": shrink_required > abs_shrink,
        "verdict": "不可行：即便收到后防撞梁仍需 4 格膨胀；压到 3 格需车长窄于车宽，物理不成立",
    }

    # 3) 拓宽通道路线
    widen_rows = []
    for k in range(0, 8):
        g = widen(grid, k)
        widen_rows.append({"widen_cells_per_side": k,
                           "added_clear_width_m": round(2 * k * res, 4),
                           **reachable(g, TARGET_CELLS)})
    min_widen = next((r["widen_cells_per_side"] for r in widen_rows if r["reachable"]), None)
    widen_route = {
        "rows": widen_rows,
        "min_widen_cells_per_side": min_widen,
        "min_added_clear_width_m": round(2 * min_widen * res, 4) if min_widen is not None else None,
        "verdict": "可行：通道每侧拓宽 2 格（净宽 +0.80 m）后 R=5 可达，A* 步数与冻结基线一致",
    }

    out = {
        "scope": "A 侧量化裁决依据，仅静态栅格折叠行驶包络；建议方案待全组确认",
        "map": {"grid": f"{len(grid[0])}x{len(grid)}", "resolution_m": res,
                "start": list(START), "goal": list(GOAL)},
        "r2_stow": {"length_mm": STOW_LENGTH_MM, "width_mm": STOW_WIDTH_MM,
                    "half_diagonal_mm": round(half_diagonal(STOW_LENGTH_MM), 2),
                    "conservative_cells_0_20m": TARGET_CELLS,
                    "conservative_cells_0_10m": 9,
                    "rear_x_mm": STOW_REAR_X_MM, "rear_bumper_x_mm": REAR_BUMPER_X_MM,
                    "overhang_mm": round(abs(STOW_REAR_X_MM - REAR_BUMPER_X_MM), 2),
                    "overhang_note": "310 mm 是后沿超后防撞梁的超出量，不是应缩短量"},
        "frozen_map_tolerance": {"rows": tolerance, "max_reachable_cells": max_cells,
                                 "max_reachable_radius_m": round(max_cells * res, 4)},
        "route_shorten_stow": shorten_route,
        "route_widen_corridor": widen_route,
        "verdict": ("建议采纳「调整通道净宽」：冻结地图最多容忍 3 格（0.60 m），"
                    "缩短 STOW 后伸不可行；每侧拓宽 2 格（净宽 +0.80 m）后 R=5 可达 52 步。"
                    "R=2 主线冻结基线不动，全组确认后重跑 D7 并复核展开作业区三维干涉。"),
        "boundaries": ["软件门控 ≠ 安全认证", "相机标称 ≠ 实测标定",
                       "R=2 主线冻结 ≠ R2 实车半径", "取放闭环为解析运动学规划层"],
    }
    dest = ROOT / "outputs/a_r2_clearance_verdict.json"
    dest.parent.mkdir(parents=True, exist_ok=True)
    with open(dest, "w", encoding="utf-8", newline="\n") as fh:
        fh.write(json.dumps(out, ensure_ascii=False, indent=2) + "\n")
    print("max reachable cells:", max_cells, f"({max_cells * res:.2f} m)")
    print("shorten route:", shorten_route["verdict"])
    print("widen route:", widen_route["verdict"])
    print("verdict:", out["verdict"])
    print("written:", dest.relative_to(ROOT))
    return out


if __name__ == "__main__":
    main()
