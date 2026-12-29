"""成员 A（结构与机构）室内正式地图模块：菜鸟驿站室内场景。

对外接口沿用 D4 冻结契约（旧校园地图已删除，现由本模块承载）：
- load_map()                -> 原始栅格 grid[y][x]，0 可通行 / 1 障碍
- inflate_map(R=None)       -> 障碍膨胀后的栅格（复用全组冻结 map_inflate）
- get_passable_mask(R=None) -> 通行掩码 bool[y][x]，True 可通行
- start_goal()              -> (起点, 终点)

场景约定（全组统一室内口径）：
- 入口 = 南侧正中 3 格主门洞 (x=8..10, y=19)，膨胀后中心通道 x=9
- 起点 = 入库分拣打包台取货位 (10, 17)（蓝块）
- 终点 = 取件格口投递点 (12, 5)（绿块）
- 设施分工：storage_shelf(货架A/B/C, 上架暂存) / pickup_locker(取件格口, 末端交付)
           / workbench(入库分拣打包台, 合并原分拣台与打包工作台)
- 地图布局：config/station_map.json；历史 D4 驿站参数：config/station_params.json
"""
import json
from pathlib import Path

from .map_model import map_inflate

ROOT = Path(__file__).resolve().parents[1]
CFG_PATH = ROOT / "config" / "station_map.json"
PARAMS_PATH = ROOT / "config" / "station_params.json"

FLOOR = "floor"       # 室内地面，可通行
OUT = "outside"       # 站外
WALL = "wall"         # 外墙，障碍
BLD = "building"      # 货架 / 入库分拣打包台 / 取件格口，障碍
SPORT = "sport"       # 兼容保留地表类型（当前合并后无此设施）
START = "start"
GOAL = "goal"


def _read_json(path):
    return json.loads(Path(path).read_text(encoding="utf-8-sig"))


def load_config():
    """读取室内地图布局配置。"""
    return _read_json(CFG_PATH)


def load_parameters():
    """读取全组统一参数表。"""
    return _read_json(PARAMS_PATH)


def load_station_meta():
    """读取室内场景元信息（纯登记，不参与栅格生成）。"""
    return load_config().get("station_meta", {})


def build_surface(cfg=None):
    """按配置生成二维室内地表（每格为地表类型字符串）。"""
    cfg = cfg or load_config()
    n = cfg["size"]
    surf = [[OUT for _ in range(n)] for _ in range(n)]
    rr = cfg["room_rect"]
    for y in range(rr["y0"], rr["y1"] + 1):
        for x in range(rr["x0"], rr["x1"] + 1):
            surf[y][x] = FLOOR
    for f in cfg["features"]:
        for y in range(f["y0"], f["y1"] + 1):
            for x in range(f["x0"], f["x1"] + 1):
                surf[y][x] = f["type"]
    for e in cfg.get("ellipses", []):
        for y in range(n):
            for x in range(n):
                if ((x - e["cx"]) / e["rx"]) ** 2 + ((y - e["cy"]) / e["ry"]) ** 2 <= 1:
                    surf[y][x] = e["type"]
    for g in cfg["gates"]:
        for y in range(g["y0"], g["y1"] + 1):
            for x in range(g["x0"], g["x1"] + 1):
                surf[y][x] = FLOOR
    sx, sy = cfg["start"]
    gx, gy = cfg["goal"]
    surf[sy][sx] = START
    surf[gy][gx] = GOAL
    return surf


def load_map():
    """接口①：返回原始栅格。0 可通行，1 永久障碍。"""
    surf = build_surface()
    return [[0 if surf[y][x] in (FLOOR, START, GOAL) else 1
             for x in range(len(surf[y]))] for y in range(len(surf))]


def inflate_map(R=None):
    """接口②：障碍膨胀。R 为空时从 config/station_params.json 读取膨胀半径。"""
    if R is None:
        R = load_parameters()["inflation_radius_cells"]
    return map_inflate(load_map(), R)


def get_passable_mask(R=None):
    """接口③：通行掩码。True 表示可通行（膨胀后仍安全）。"""
    return [[cell == 0 for cell in row] for row in inflate_map(R)]


def start_goal():
    """返回 (起点, 终点)，来自室内地图配置。"""
    cfg = load_config()
    return tuple(cfg["start"]), tuple(cfg["goal"])


def check_start_goal(R=None):
    """校验膨胀后起点终点是否仍在可通行区。"""
    grid = inflate_map(R)
    start, goal = start_goal()
    return {"start": start, "goal": goal,
            "start_passable": grid[start[1]][start[0]] == 0,
            "goal_passable": grid[goal[1]][goal[0]] == 0}


if __name__ == "__main__":
    g = load_map()
    print(f"load_map: {len(g)}x{len(g[0])}, 障碍格 {sum(v for row in g for v in row)}")
    print("check_start_goal:", check_start_goal())
