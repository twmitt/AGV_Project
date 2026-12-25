"""按 config/station_map.json 生成菜鸟驿站室内地图实例与量化报告。

纯标准库，零依赖；膨胀与寻路复用全组冻结模块 map_model / astar。
运行：python tools/build_station_map.py
"""
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(Path(__file__).resolve().parent))

from modules import station_map as sm       # noqa: E402  成员A室内地图模块
from modules.astar import astar_plan        # noqa: E402
from build_campus_map import Canvas         # noqa: E402  复用纯标准库 PNG 画布

COLORS = {
    sm.FLOOR:   (236, 242, 248),
    sm.OUT:     (250, 250, 250),
    sm.WALL:    (78, 88, 100),
    sm.BLD:     (108, 132, 168),
    sm.SPORT:   (232, 158, 96),
    "storage_shelf": (108, 132, 168),   # 库内四层存储货架
    "pickup_locker": (79, 140, 130),    # 取件格口（末端交付柜）
    "workbench":     (232, 158, 96),    # 入库分拣打包台（合并工位）
    "wall":          (78, 88, 100),
    "inflate":  (248, 198, 198),
    "path":     (238, 116, 32),
    sm.START:   (54, 110, 226),
    sm.GOAL:    (46, 178, 74),
    "grid":     (214, 220, 228),
}

CELL = 24
PAD = 28


def px(cx, cy):
    return PAD + cx * CELL, PAD + cy * CELL


def draw(can, surf, cfg, infl_grid=None, path=None):
    n = len(surf)
    for y in range(n):
        for x in range(n):
            x0, y0 = px(x, y)
            c = COLORS["inflate"] if (
                infl_grid is not None and infl_grid[y][x] == 1
                and surf[y][x] in (sm.FLOOR, sm.START, sm.GOAL)) else COLORS.get(surf[y][x], COLORS[sm.OUT])
            can.rect(x0, y0, x0 + CELL, y0 + CELL, c)
            can.frame(x0, y0, x0 + CELL, y0 + CELL, COLORS["grid"])
    # 按设施类型着色，明确区分存储货架 / 取件交付柜 / 合并工位
    for f in cfg["features"]:
        ft = f.get("facility_type")
        if ft in COLORS:
            for y in range(f["y0"], f["y1"] + 1):
                for x in range(f["x0"], f["x1"] + 1):
                    x0, y0 = px(x, y)
                    can.rect(x0, y0, x0 + CELL, y0 + CELL, COLORS[ft])
                    can.frame(x0, y0, x0 + CELL, y0 + CELL, COLORS["grid"])
    if path:
        for (x, y) in path:
            cx, cy = px(x, y)
            can.disc(cx + CELL // 2, cy + CELL // 2, 5, COLORS["path"])
    sx, sy = cfg["start"]
    gx, gy = cfg["goal"]
    cx, cy = px(sx, sy)
    can.rect(cx + 3, cy + 3, cx + CELL - 3, cy + CELL - 3, COLORS[sm.START])
    cx, cy = px(gx, gy)
    can.rect(cx + 3, cy + 3, cx + CELL - 3, cy + CELL - 3, COLORS[sm.GOAL])


def main():
    cfg = sm.load_config()
    params = sm.load_parameters()
    n = cfg["size"]
    W = H = PAD * 2 + CELL * n
    surf = sm.build_surface(cfg)
    raw = sm.load_map()
    R = params["inflation_radius_cells"]
    inf = sm.inflate_map(R)
    start = tuple(cfg["start"])
    goal = tuple(cfg["goal"])

    path_raw = astar_plan(raw, start, goal)
    path_inf = astar_plan(inf, start, goal)

    c1 = Canvas(W, H)
    draw(c1, surf, cfg, path=path_raw)
    c1.save(ROOT / "outputs" / "station_raw.png")

    c2 = Canvas(W, H)
    draw(c2, surf, cfg, infl_grid=inf)
    c2.save(ROOT / "outputs" / "station_inflated.png")

    c3 = Canvas(W, H)
    draw(c3, surf, cfg, infl_grid=inf, path=path_inf)
    c3.save(ROOT / "outputs" / "station_path.png")

    raw_block = sum(v for row in raw for v in row)
    inf_block = sum(v for row in inf for v in row)
    lines = [
        "菜鸟驿站室内场景 · 地图实例量化报告",
        "=" * 52,
        f"栅格规模：{n}x{n}（对应 {n * cfg['resolution_m']:.1f}m x {n * cfg['resolution_m']:.1f}m）",
        f"场景：{cfg['scene']}",
        f"起点：{cfg['start_label']} {start}",
        f"终点：{cfg['goal_label']} {goal}",
        f"膨胀半径：R={R} 格（{R * cfg['resolution_m']:.2f}m = AGV 外接圆半径）",
        f"原始障碍格：{raw_block}  膨胀后禁行格：{inf_block}（新增 {inf_block - raw_block}）",
        f"膨胀后可通行格：{n * n - inf_block}",
        f"未膨胀 A* 路径点数：{len(path_raw)}",
        f"膨胀 R={R} 后 A* 路径点数：{len(path_inf)}，步数 {len(path_inf) - 1}，路长 {(len(path_inf) - 1) * cfg['resolution_m']:.2f} m",
        f"正式路线贴膨胀带格数：{sum(1 for x, y in path_inf if inf[y][x] != 0)}",
        f"膨胀后可达性：{'PASS 起点终点仍连通' if path_inf else 'FAIL 膨胀后被阻断'}",
        "",
        f"入口：{cfg['gates'][0]['name']} (x=8..10, y=19)，膨胀后中心通道 x=9",
        "颜色：浅蓝灰=室内地面 深灰=外墙 蓝灰=四层存储货架 青绿=取件格口(交付柜) 橙=入库分拣打包台",
        "      浅红=膨胀安全带 橙点=A* 正式路线 蓝块=起点 绿块=终点",
    ]
    txt = "\n".join(lines)
    (ROOT / "outputs" / "station_report.txt").write_text(txt, encoding="utf-8")
    print(txt)


if __name__ == "__main__":
    main()
