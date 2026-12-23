"""生成协作仓库的地图实例可视化（原始 / 原始+路径 / 膨胀）。

纯标准库，零依赖。运行：python tools/draw_map_instance.py
地图数据复刻 main.py 第20-23行的基线场景；膨胀用 modules.map_model.map_inflate。
"""
import sys
import zlib
import struct
import csv
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from modules.map_model import map_inflate  # noqa: E402

N = 20          # 20x20 栅格
CELL = 24       # 每格像素
PAD = 30        # 页边距
W = H = PAD * 2 + CELL * N

# 颜色
C_FREE = (255, 255, 255)
C_WALL = (72, 72, 78)
C_INFLATE = (255, 214, 214)
C_GRID = (226, 226, 226)
C_PATH = (245, 150, 40)
C_START = (46, 180, 74)
C_GOAL = (54, 110, 230)
C_TEXT = (40, 40, 44)


class Canvas:
    def __init__(self, w, h, bg=(245, 245, 245)):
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


def gx(x):
    return PAD + x * CELL


def gy(y):
    return PAD + y * CELL


def draw_grid(can, grid, inflate=None, path=None, start=(1, 1), goal=(18, 18)):
    for y in range(N):
        for x in range(N):
            x0, y0 = gx(x), gy(y)
            if grid[y][x] != 0:
                color = C_WALL
            elif inflate is not None and inflate[y][x] != 0:
                color = C_INFLATE
            else:
                color = C_FREE
            can.rect(x0, y0, x0 + CELL, y0 + CELL, color)
            can.frame(x0, y0, x0 + CELL, y0 + CELL, C_GRID)
    if path:
        for (x, y) in path:
            can.disc(gx(x) + CELL // 2, gy(y) + CELL // 2, 5, C_PATH)
    for (px, py), color in ((start, C_START), (goal, C_GOAL)):
        can.rect(gx(px) + 3, gy(py) + 3, gx(px) + CELL - 3, gy(py) + CELL - 3, color)


def build_base_grid():
    """复刻 main.py 第20-23行的基线地图。"""
    grid = [[0] * N for _ in range(N)]
    for y in range(3, 16):
        grid[y][9] = 1
    grid[10][9] = 0  # 门洞
    return grid


def load_path():
    p = ROOT / "outputs" / "path.csv"
    if not p.exists():
        return []
    with p.open(encoding="utf-8") as f:
        return [(int(r["x"]), int(r["y"])) for r in csv.DictReader(f)]


def main():
    out = ROOT / "outputs"
    out.mkdir(exist_ok=True)
    grid = build_base_grid()
    inflated = map_inflate(grid, 1)
    path = load_path()

    c1 = Canvas(W, H)
    draw_grid(c1, grid, path=path)
    c1.save(out / "map_raw_instance.png")

    c2 = Canvas(W, H)
    draw_grid(c2, grid, inflate=inflated)
    c2.save(out / "map_inflated_instance.png")

    # 门洞在膨胀后是否被封死：检查 (8,10)(9,10)(10,10)
    door_cells = [(x, 10) for x in (8, 9, 10)]
    door_blocked = all(inflated[y][x] != 0 for x, y in door_cells)

    walls = sum(v != 0 for row in grid for v in row)
    infl = sum(v != 0 for row in inflated for v in row)
    report = [
        "AGV 协作仓库 - 地图实例量化报告",
        "=" * 44,
        "地图来源：main.py 第20-23行（20x20 基线场景）",
        "膨胀算法：modules/map_model.py 的 map_inflate（含对角方形核, R=1格）",
        "起终点：起点(1,1) 绿色 / 终点(18,18) 蓝色",
        "",
        f"原始障碍格数：{walls}",
        f"膨胀后禁行格数：{infl}（新增膨胀带 {infl - walls} 格）",
        f"门洞(8~10, y=10)膨胀后状态：{'被完全封死（不可通行）' if door_blocked else '仍可通行'}",
        f"path.csv 路径点数：{len(path)}（基于未膨胀地图的基线路径）",
        "",
        "图：map_raw_instance.png（原始+路径） / map_inflated_instance.png（膨胀）",
    ]
    (out / "map_instance_report.txt").write_text("\n".join(report), encoding="utf-8")
    print("\n".join(report))


if __name__ == "__main__":
    main()
