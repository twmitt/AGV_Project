"""按 config/campus_map.json 生成西邮雁塔校区校园配送地图实例。

纯标准库，零依赖；膨胀与寻路直接复用协作仓库的 modules.map_model / modules.astar。
运行：python tools/build_campus_map.py
"""
import sys
import json
import zlib
import struct
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from modules import campus_map as cm       # noqa: E402  成员A正式地图模块
from modules.astar import astar_plan       # noqa: E402

# 格类型
FREE = "campus"        # 校园绿地，可通行
OUT = "outside"        # 校外
RES = "resident"       # 居民区（非学校）
BLD = "building"       # 建筑
SPORT = "sport"        # 操场/篮球场
START = "start"
GOAL = "goal"

COLORS = {
    FREE:   (206, 233, 168),
    OUT:    (250, 250, 250),
    RES:    (232, 232, 228),
    BLD:    (96, 108, 120),
    SPORT:  (232, 158, 96),
    "inflate": (248, 198, 198),
    "path": (238, 116, 32),
    START:  (54, 110, 226),   # 蓝块 = 起点
    GOAL:   (46, 178, 74),    # 绿块 = 终点
    "grid": (222, 224, 220),
}

CELL = 20
PAD = 26


class Canvas:
    def __init__(self, w, h, bg=(244, 246, 242)):
        self.w, self.h = w, h
        self.buf = bytearray(bytes(bg) * (w * h))

    def set(self, x, y, c):
        if 0 <= x < self.w and 0 <= y < self.h:
            i = (y * self.w + x) * 3
            self.buf[i:i + 3] = bytes(c)

    def rect(self, x0, y0, x1, y1, c):
        for y in range(max(0, y0), min(self.h, y1)):
            base = y * self.w * 3
            for x in range(max(0, x0), min(self.w, x1)):
                i = base + x * 3
                self.buf[i:i + 3] = bytes(c)

    def frame(self, x0, y0, x1, y1, c, t=1):
        self.rect(x0, y0, x1, y0 + t, c)
        self.rect(x0, y1 - t, x1, y1, c)
        self.rect(x0, y0, x0 + t, y1, c)
        self.rect(x1 - t, y0, x1, y1, c)

    def disc(self, cx, cy, r, c):
        for y in range(cy - r, cy + r + 1):
            for x in range(cx - r, cx + r + 1):
                if (x - cx) ** 2 + (y - cy) ** 2 <= r * r:
                    self.set(x, y, c)

    def save(self, path):
        raw = b"".join(b"\x00" + bytes(self.buf[y * self.w * 3:(y + 1) * self.w * 3])
                       for y in range(self.h))

        def chunk(tag, data):
            return (struct.pack(">I", len(data)) + tag + data
                    + struct.pack(">I", zlib.crc32(tag + data) & 0xFFFFFFFF))

        png = (b"\x89PNG\r\n\x1a\n"
               + chunk(b"IHDR", struct.pack(">IIBBBBB", self.w, self.h, 8, 2, 0, 0, 0))
               + chunk(b"IDAT", zlib.compress(raw, 9))
               + chunk(b"IEND", b""))
        Path(path).write_bytes(png)


def load_cfg():
    return cm.load_config()


def build_surface(cfg):
    return cm.build_surface(cfg)


def to_grid(surf, radius, cfg=None):
    """0 可通行；非 0 障碍。start/goal 保持可通行。
    复用成员A正式模块：radius=0 用 load_map，否则用 inflate_map。"""
    if radius:
        return cm.inflate_map(radius)
    return cm.load_map()


def px(cx, cy):
    return PAD + cx * CELL, PAD + cy * CELL


def draw(can, surf, cfg, infl_grid=None, path=None):
    n = len(surf)
    for y in range(n):
        for x in range(n):
            x0, y0 = px(x, y)
            c = COLORS["inflate"] if (
                infl_grid is not None and infl_grid[y][x] == 1
                and surf[y][x] in (FREE, START, GOAL)) else COLORS.get(surf[y][x], COLORS[OUT])
            can.rect(x0, y0, x0 + CELL, y0 + CELL, c)
            can.frame(x0, y0, x0 + CELL, y0 + CELL, COLORS["grid"])
    if path:
        for (x, y) in path:
            cx, cy = px(x, y)
            can.disc(cx + CELL // 2, cy + CELL // 2, 5, COLORS["path"])
    sx, sy = cfg["start"]
    gx, gy = cfg["goal"]
    cx, cy = px(sx, sy)
    can.rect(cx + 3, cy + 3, cx + CELL - 3, cy + CELL - 3, COLORS[START])
    cx, cy = px(gx, gy)
    can.rect(cx + 3, cy + 3, cx + CELL - 3, cy + CELL - 3, COLORS[GOAL])


def main():
    cfg = load_cfg()
    n = cfg["size"]
    W = H = PAD * 2 + CELL * n
    surf = build_surface(cfg)
    raw = to_grid(surf, 0)
    inf = to_grid(surf, cfg.get("inflate_R", 1))
    start = tuple(cfg["start"])
    goal = tuple(cfg["goal"])

    path_raw = astar_plan(raw, start, goal)
    path_inf = astar_plan(inf, start, goal)

    c1 = Canvas(W, H)
    draw(c1, surf, cfg, path=path_raw)
    c1.save(ROOT / "outputs" / "campus_raw.png")

    c2 = Canvas(W, H)
    draw(c2, surf, cfg, infl_grid=inf)
    c2.save(ROOT / "outputs" / "campus_inflated.png")

    c3 = Canvas(W, H)
    draw(c3, surf, cfg, infl_grid=inf, path=path_inf)
    c3.save(ROOT / "outputs" / "campus_path.png")

    raw_block = sum(v for row in raw for v in row)
    inf_block = sum(v for row in inf for v in row)
    lines = [
        "西邮雁塔校区 · 校园末端配送地图实例 - 量化报告",
        "=" * 52,
        f"栅格规模：{n}x{n}（对应 {n * cfg['resolution_m']:.1f}m x {n * cfg['resolution_m']:.1f}m）",
        f"起点：{cfg['start_label']} {start}",
        f"终点：{cfg['goal_label']} {goal}",
        f"原始障碍格：{raw_block}  膨胀后禁行格：{inf_block}（新增 {inf_block - raw_block}）",
        f"未膨胀 A* 路径点数：{len(path_raw)}",
        f"膨胀 R=1 后 A* 路径点数：{len(path_inf)}",
        f"膨胀后可达性：{'PASS 起点终点仍连通' if path_inf else 'FAIL 膨胀后被阻断'}",
        "",
        "颜色：浅绿=校园(可通行) 白灰=居民区/校外(障碍) 深灰=建筑 橙=操场",
        "      浅红=膨胀安全带 橙点=路径 蓝块=快递站起点 绿块=南门终点",
    ]
    txt = "\n".join(lines)
    (ROOT / "outputs" / "campus_report.txt").write_text(txt, encoding="utf-8")
    print(txt)


if __name__ == "__main__":
    main()
