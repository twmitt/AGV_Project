"""成员 A（结构与机构）正式地图模块：西邮雁塔校区校园末端配送场景。

对外接口（按任务书对 A 的要求）：
- load_map()               -> 原始栅格 grid[y][x]，0 可通行 / 1 永久障碍
- inflate_map(R=None)      -> 障碍膨胀后的栅格（复用全组 map_inflate）
- get_passable_mask(R=None)-> 通行掩码 bool[y][x]，True 可通行

场景约定（起终点位置按用户 D3 确认对调，沿用同一条手绘黑线反向行驶）：
- 起点 = 左下角南门交接点 (10,28)（蓝块）
- 终点 = 4号公寓快递站出货口 (17,18)（绿块）
- 正式仿真路线 = modules/simulation.py 在膨胀地图上调用 A* 自动规划
- 手绘路线 = config/hand_path.json 的连续有序路径，仅作参考与核对，不进入仿真闭环

参数来源：parameters.json（地图分辨率、膨胀半径），地图布局：config/campus_map.json。
"""
import json
from pathlib import Path

from .map_model import map_inflate

ROOT = Path(__file__).resolve().parents[1]
CFG_PATH = ROOT / "config" / "campus_map.json"
PARAMS_PATH = ROOT / "parameters.json"
HAND_PATH = ROOT / "config" / "hand_path.json"

# 地表类型
FREE = "campus"     # 校园绿地，可通行
OUT = "outside"     # 校外
RES = "resident"    # 居民区（非学校），障碍
BLD = "building"    # 建筑，障碍
SPORT = "sport"     # 操场/篮球场，障碍
START = "start"
GOAL = "goal"


def _read_json(path):
    return json.loads(Path(path).read_text(encoding="utf-8-sig"))


def load_config():
    """读取地图布局配置。"""
    return _read_json(CFG_PATH)


def load_parameters():
    """读取统一参数表。"""
    return _read_json(PARAMS_PATH)


def load_campus_meta():
    """读取官方校区图元信息（地址、快递口、地下通道、几何简化说明）。

    纯登记信息，不参与 build_surface / load_map 的栅格生成；老配置无此字段时返回 {}。
    """
    return load_config().get("campus_meta", {})


def build_surface(cfg=None):
    """按配置生成二维地表（每格是一个地表类型字符串）。"""
    cfg = cfg or load_config()
    n = cfg["size"]
    surf = [[OUT for _ in range(n)] for _ in range(n)]
    cr = cfg["campus_rect"]
    for y in range(cr["y0"], cr["y1"] + 1):
        for x in range(cr["x0"], cr["x1"] + 1):
            surf[y][x] = FREE
    for r in cfg["resident_rects"]:
        for y in range(r["y0"], r["y1"] + 1):
            for x in range(r["x0"], r["x1"] + 1):
                surf[y][x] = RES
    for f in cfg["features"]:
        for y in range(f["y0"], f["y1"] + 1):
            for x in range(f["x0"], f["x1"] + 1):
                surf[y][x] = f["type"]
    for e in cfg["ellipses"]:
        for y in range(n):
            for x in range(n):
                if ((x - e["cx"]) / e["rx"]) ** 2 + ((y - e["cy"]) / e["ry"]) ** 2 <= 1:
                    surf[y][x] = e["type"]
    for g in cfg["gates"]:
        for y in range(g["y0"], g["y1"] + 1):
            for x in range(g["x0"], g["x1"] + 1):
                surf[y][x] = FREE
    sx, sy = cfg["start"]
    gx, gy = cfg["goal"]
    surf[sy][sx] = START
    surf[gy][gx] = GOAL
    return surf


def load_map():
    """接口①：返回原始栅格。0 可通行，1 永久障碍。"""
    surf = build_surface()
    return [[0 if surf[y][x] in (FREE, START, GOAL) else 1
             for x in range(len(surf[y]))] for y in range(len(surf))]


def inflate_map(R=None):
    """接口②：障碍膨胀。R 为空时从 parameters.json 读取膨胀半径。"""
    if R is None:
        R = load_parameters()["inflation_radius_cells"]
    return map_inflate(load_map(), R)


def get_passable_mask(R=None):
    """接口③：通行掩码。True 表示可通行（膨胀后仍安全）。"""
    return [[cell == 0 for cell in row] for row in inflate_map(R)]


def start_goal():
    """返回 (起点, 终点)，来自地图配置。"""
    cfg = load_config()
    return tuple(cfg["start"]), tuple(cfg["goal"])


def load_hand_path():
    """读取用户手绘路径，返回 (起点, 终点, 连续有序路径, 原始格集合)。

    优先使用 hand_path.json 中已核对的 ordered_path（图搜索得到、逐格连续、
    终点收尾）。老配置无 ordered_path 时才回退到最近邻串联。
    """
    hand = _read_json(HAND_PATH)
    start, goal = tuple(hand["start"]), tuple(hand["goal"])
    cells = {tuple(p) for p in hand["path_cells"]}
    if "ordered_path" in hand:
        ordered = [tuple(p) for p in hand["ordered_path"]]
    else:  # 兼容老配置
        ordered = [start]
        rest = set(cells)
        rest.discard(start)
        cur = start
        while rest:
            nxt = min(rest, key=lambda p: abs(p[0] - cur[0]) + abs(p[1] - cur[1]))
            ordered.append(nxt)
            rest.discard(nxt)
            cur = nxt
    return start, goal, ordered, cells


def check_path_continuity():
    """校验有序路径：起点/终点一致、逐格相邻、落在手绘原始格内。"""
    start, goal, ordered, cells = load_hand_path()
    gaps = []
    for i in range(1, len(ordered)):
        a, b = ordered[i - 1], ordered[i]
        d = abs(a[0] - b[0]) + abs(a[1] - b[1])
        if d != 1:
            gaps.append({"index": i, "from": a, "to": b, "manhattan": d})
    return {"start_ok": bool(ordered) and ordered[0] == start,
            "goal_ok": bool(ordered) and ordered[-1] == goal,
            "gap_count": len(gaps), "gaps": gaps,
            "in_original_set": all(p in cells for p in ordered),
            "ordered_count": len(ordered), "original_count": len(cells)}


def check_start_goal(R=None):
    """校验膨胀后起点终点是否仍在可通行区。"""
    grid = inflate_map(R)
    start, goal = start_goal()
    return {"start": start, "goal": goal,
            "start_passable": grid[start[1]][start[0]] == 0,
            "goal_passable": grid[goal[1]][goal[0]] == 0}


def check_hand_path(R=None):
    """校验实际行驶路径（连续有序路径）与障碍/膨胀带的冲突。"""
    raw = load_map()
    inf = inflate_map(R)
    _, _, ordered, cells = load_hand_path()
    path = list(dict.fromkeys(ordered))  # 去重保序
    on_building = [p for p in path if raw[p[1]][p[0]] != 0]
    on_bubble = [p for p in path
                 if raw[p[1]][p[0]] == 0 and inf[p[1]][p[0]] != 0]
    return {"original_cells": len(cells),
            "ordered_cells": len(path),
            "on_building": len(on_building),
            "on_bubble": len(on_bubble),
            "fully_passable": len(path) - len(on_building) - len(on_bubble),
            "building_list": on_building,
            "bubble_list": on_bubble}


if __name__ == "__main__":
    g = load_map()
    print(f"load_map: {len(g)}x{len(g[0])}, 障碍格 {sum(v for row in g for v in row)}")
    print("check_start_goal:", check_start_goal())
    print("check_hand_path:", {k: v for k, v in check_hand_path().items()
                               if not k.endswith("_list")})
