"""成员 A（结构与机构）菜鸟驿站三维分层货架与多投递点模型。

在冻结的 2D 室内地图（modules/station_map.py）之上叠加高度维 z：
- 4 层货架 L1~L4，层高 0.25 m，投递高度 0.25 / 0.50 / 0.75 / 1.00 m；
- 8 个分层投递点，每点包含 AGV 停靠格 dock_cell、货架格口 shelf_cell、
  所属货架/层号/朝向与独立二维码；
- 三维占用体素 voxel[x][y][k]，k=0 为地面 AGV 通行层，k=1..4 为货架各层。

平面接口（load_map / inflate_map / get_passable_mask / start_goal）与
D4 冻结契约 map_inflate / astar_plan / track_step / decode_qr 均不改动。
"""
import json
import math
from pathlib import Path

from . import station_map as sm

ROOT = Path(__file__).resolve().parents[1]
CFG_3D = ROOT / "config" / "station_3d.json"

FACE_THETA = {
    "south": math.pi / 2,    # 货架在停靠点北侧(+y)，AGV 朝北对准格口
    "north": -math.pi / 2,   # 货架在停靠点南侧(-y)
    "west": 0.0,             # 货架在停靠点东侧(+x)
    "east": math.pi,         # 货架在停靠点西侧(-x)
}

# 跳过 AGV 通行层(k=0)之后的体素层数与名称
GROUND_K = 0


def load_config():
    return json.loads(CFG_3D.read_text(encoding="utf-8-sig"))


def vertical_info():
    """返回高度维配置（层数、层高、各层投递高度、举升参数）。"""
    return load_config()["vertical"]


def shelves():
    return load_config()["shelves"]


def delivery_points():
    """返回带 z_m 与 goal_theta_rad 的有序投递点列表。"""
    v = vertical_info()
    zs = v["layer_z_m"]
    pts = []
    for p in load_config()["delivery_points"]:
        item = dict(p)
        item["z_m"] = zs[p["layer"] - 1]
        item["goal_theta_rad"] = FACE_THETA[p["face"]]
        item["dock_cell"] = tuple(p["dock_cell"])
        item["shelf_cell"] = tuple(p["shelf_cell"])
        pts.append(item)
    return pts


def layer_z_m(layer):
    """层号(1..4) -> 投递高度(m)。"""
    zs = vertical_info()["layer_z_m"]
    if not 1 <= layer <= len(zs):
        raise ValueError(f"层号越界: {layer}")
    return zs[layer - 1]


def build_voxel_grid():
    """生成三维占用体素 voxel[x][y][k]（1=占用/障碍，0=自由）。

    k=0: 地面 AGV 通行层，直接取 2D 原始栅格 load_map()；
    k=1..4: 货架第 k 层的货物占用，仅货架 footprint 内为 1。
    高度带按 layer_height_m 划分：第 k 层对应 [(k-1)*h, k*h]。
    """
    cfg = load_config()
    n = sm.load_config()["size"]
    v = cfg["vertical"]
    n_layers = v["layers"]
    raw = sm.load_map()  # raw[y][x]
    voxel = [[[0] * (n_layers + 1) for _ in range(n)] for _ in range(n)]
    for y in range(n):
        for x in range(n):
            voxel[x][y][GROUND_K] = raw[y][x]
    for sh in cfg["shelves"]:
        kmax = min(sh.get("layers", n_layers), n_layers)
        for y in range(sh["y0"], sh["y1"] + 1):
            for x in range(sh["x0"], sh["x1"] + 1):
                for k in range(1, kmax + 1):
                    voxel[x][y][k] = 1
    return voxel


def _shelf_at(x, y):
    for sh in shelves():
        if sh["x0"] <= x <= sh["x1"] and sh["y0"] <= y <= sh["y1"]:
            return sh
    return None


def check_delivery_points(R=None):
    """校验每个投递点的停靠安全、格口归属、层号、高度与二维码唯一性。"""
    inf = sm.inflate_map(R)
    voxel = build_voxel_grid()
    v = vertical_info()
    pts = delivery_points()
    seen_qr, seen_id = set(), set()
    results = []
    for p in pts:
        dx, dy = p["dock_cell"]
        sx, sy = p["shelf_cell"]
        sh = _shelf_at(sx, sy)
        dock_safe = (0 <= dx < len(inf) and 0 <= dy < len(inf)
                     and inf[dy][dx] == 0 and voxel[dx][dy][GROUND_K] == 0)
        shelf_valid = sh is not None and sh["name"] == p["shelf"]
        cell_free = voxel[sx][sy][p["layer"]] == 1  # 该层格口应为货架占用格
        z_ok = abs(p["z_m"] - v["layer_z_m"][p["layer"] - 1]) < 1e-9
        lift_ok = p["z_m"] <= v["lift_stroke_m"] + 1e-9
        qr_ok = bool(p["qr"]) and p["qr"] not in seen_qr
        id_ok = p["id"] not in seen_id
        seen_qr.add(p["qr"])
        seen_id.add(p["id"])
        ok = all((dock_safe, shelf_valid, cell_free, z_ok, lift_ok, qr_ok, id_ok))
        results.append({
            "id": p["id"], "shelf": p["shelf"], "layer": p["layer"],
            "z_m": p["z_m"], "dock_cell": list(p["dock_cell"]),
            "shelf_cell": list(p["shelf_cell"]), "qr": p["qr"],
            "dock_safe": dock_safe, "shelf_valid": shelf_valid,
            "cell_in_layer": cell_free, "lift_reachable": lift_ok,
            "qr_unique": qr_ok, "pass": ok,
        })
    return results


def check_all(R=None):
    """汇总三维场景与多点投递配置的自检结果。"""
    checks = check_delivery_points(R)
    v = vertical_info()
    voxel = build_voxel_grid()
    n = len(voxel)
    return {
        "layers": v["layers"],
        "layer_z_m": v["layer_z_m"],
        "lift_stroke_m": v["lift_stroke_m"],
        "delivery_count": len(checks),
        "all_pass": all(c["pass"] for c in checks),
        "layer_distribution": {f"L{k}": sum(1 for c in checks if c["layer"] == k)
                               for k in range(1, v["layers"] + 1)},
        "voxel_shape": [n, n, v["layers"] + 1],
        "points": checks,
    }


if __name__ == "__main__":
    r = check_all()
    print(json.dumps(r, ensure_ascii=False, indent=2))
