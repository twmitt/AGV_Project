"""生成 30 个教学假设订单，供多订单回归测试使用（非正式货物目的地表）。

运行：python tools/generate_d_orders_30.py
固定种子保证可复现；随机的是测试订单，不改变真实货物的目的地语义。
"""
import argparse
import json
import math
import random
import sys
from collections import deque
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from modules.d_a03_planning import (START, START_A03_IMAGE, a03_world_cell_to_image,
                                    load_world_map)
from modules.map_model import map_inflate


def reachable_cells(inflated, start):
    """四邻域 BFS 返回从起点可达的全部格点。"""
    height, width = len(inflated), len(inflated[0])
    sx, sy = start
    if not (0 <= sx < width and 0 <= sy < height and inflated[sy][sx] == 0):
        return set()
    queue = deque([(sx, sy)])
    seen = {(sx, sy)}
    while queue:
        x, y = queue.popleft()
        for nx, ny in ((x + 1, y), (x - 1, y), (x, y + 1), (x, y - 1)):
            if (0 <= nx < width and 0 <= ny < height
                    and inflated[ny][nx] == 0 and (nx, ny) not in seen):
                seen.add((nx, ny))
                queue.append((nx, ny))
    return seen


def dock_candidates(grid, inflated, start):
    """优先选取靠近货架/自提柜/墙体的可达停靠格。"""
    height, width = len(grid), len(grid[0])
    reachable = reachable_cells(inflated, start)
    adjacent, general = [], []
    for y in range(height):
        for x in range(width):
            if (x, y) not in reachable or inflated[y][x] != 0:
                continue
            near = any(grid[ny][nx] == 1
                       for nx, ny in ((x + 1, y), (x - 1, y), (x, y + 1), (x, y - 1))
                       if 0 <= nx < width and 0 <= ny < height)
            (adjacent if near else general).append((x, y))
    return adjacent or general


def generate(count=30, seed=20261229):
    rng = random.Random(seed)
    grid, res = load_world_map()
    height = len(grid)
    inflated = map_inflate(grid, 2)
    candidates = dock_candidates(grid, inflated, START)
    if len(candidates) < count:
        raise RuntimeError(f"可达停靠格不足：{len(candidates)} < {count}")

    # 目标码按 B 的 D6 规范统一为货物码（cargo）：到站核对的投放对象就是
    # 该订单货物码本身，与 config/d_delivery_example.json 演示口径一致。
    # 层高假设独立于码值，仍覆盖 A04-L 六层 0.3~1.8 m（Lift_Y -210..+1340 mm 已覆盖）。
    # 保留 35 项层高池并 shuffle，使固定种子下 rng.sample 的停靠格抽样与既有
    # 订单表完全一致，保证 goal_cell / height_m 分布不变、半径敏感性与多订单
    # 回归结论可复现；RACK-B3-L6 只作视觉漏检边界与异常注入素材，不进入订单。
    known_bad_shelf = "RACK-B3-L6"
    layer_heights = [round(0.3 * layer, 2)
                     for row in "AB" for col in range(1, 4) for layer in range(1, 7)
                     if f"RACK-{row}{col}-L{layer}" != known_bad_shelf]
    rng.shuffle(layer_heights)
    chosen_cells = rng.sample(candidates, count)
    orders = {}
    for i, ((x, y), height_m) in enumerate(zip(chosen_cells, layer_heights[:count]), 1):
        cargo = f"AGV-BIN-{i:03d}"
        # 候选为世界坐标（+y 向上），订单表按 A 交付格式存 A03 图像坐标；
        # 回写时用唯一换算函数，避免各处手写 height-1-y。
        orders[cargo] = {
            "goal_cell": list(a03_world_cell_to_image((x, y), height)),
            "target_qr": cargo,
            "goal_theta_rad": -math.pi / 2.0,
            "height_m": height_m,
        }
    return {
        "description": ("30 个教学假设订单，仅用于多订单回归测试。正式货物与目的地对应表"
                        "待组长与 A 确认；随机的是测试订单，不代表真实货物目的地。"
                        "到站目标码按 B 的 D6 规范统一为货物码 AGV-BIN-（cargo）；"
                        "height_m 的六层层高 0.30~1.80 m 依据 A_Cainiao_AGV/parameters.json"
                        " 的 shelf_system.layer_levels_m，A04-L Lift_Y 行程 -210..+1340 mm（含叉唇让位位）可达 >=1.80 m；"
                        "无真实单据与货物，仅作仿真测试。"),
        "scope": "simulation_only",
        "seed": seed,
        "source_map": "config/a03_map_raw.json（50x40 格，0.20 m/格）",
        "excluded_codes_note": "目标码统一为货物码（cargo）；RACK-B3-L6 在现有 version=1 标准图下被 OpenCV 确定性漏检，仅作视觉漏检边界与异常注入素材，不作投递目标",
        "_qr_category_source": "按 B 的 D6 规范，投递目标码为货物码 AGV-BIN-（cargo），到站目标码取各订单货物码本身；LMK- 定位、RACK- 货架对准均不作投递目标。expected_category 为本教学回归链路显式启用类别校验；A 已将库内 8 点投递码统一为 AGV-BIN-001~008（cargo，旧 STN- 码留 legacy_stn 追溯），8 点验证、30 单与演示链路全链路启用 cargo 门控。",
        "expected_category": "cargo",
        "start_cell_a03_image": list(START_A03_IMAGE),
        "dock_candidate_count": len(candidates),
        "mechanism_limits": {
            "min_m": 0.3, "max_m": 1.8,
            "note": "按 A04-L 六层货架层高暂设的假设范围，可达高度已由 Lift_Y -210..+1340 mm 覆盖",
        },
        "visual": {"max_offset_norm": 0.15,
                   "note": "图像层中心偏差阈值，待相机安装位置确定后与 C 联调"},
        "_parameter_source": "运动与地图参数统一读取根目录 parameters.json（A04-L 口径）；本文件 motion 仅作任务级覆盖槽，默认为空。",
        "motion": {},
        "orders": orders,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--count", type=int, default=30)
    parser.add_argument("--seed", type=int, default=20261229)
    parser.add_argument("--output", type=Path, default=ROOT / "config/d_orders_30.json")
    args = parser.parse_args()
    config = generate(args.count, args.seed)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(config, ensure_ascii=False, indent=2) + "\n",
                           encoding="utf-8")
    print(f"已生成 {len(config['orders'])} 个教学假设订单 -> {args.output}")
    print(f"停靠候选格 {config['dock_candidate_count']} 个，机构高度假设 "
          f"{config['mechanism_limits']['min_m']}~{config['mechanism_limits']['max_m']} m")


if __name__ == "__main__":
    raise SystemExit(main())
