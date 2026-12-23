"""诊断南门区域膨胀后为何不通：打印建模网格与膨胀网格。"""
import sys
from pathlib import Path
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from tools.build_campus_map import load_cfg, build_surface, to_grid  # noqa

cfg = load_cfg()
surf = build_surface(cfg)
raw = to_grid(surf, 0)
inf = to_grid(surf, cfg.get("inflate_R", 1))
n = cfg["size"]

def show(grid, title, y0=16, y1=29, x0=4, x1=20):
    print("\n" + title)
    print("    " + "".join(str(x // 10 or " ") for x in range(x0, x1 + 1)))
    print("    " + "".join(str(x % 10) for x in range(x0, x1 + 1)))
    for y in range(y0, y1 + 1):
        row = "".join("#" if grid[y][x] else "." for x in range(x0, x1 + 1))
        print("%2d  %s" % (y, row))

show(raw, "原始网格 (#=障碍 .=可通行)")
show(inf, "膨胀 R=1 后网格")

sx, sy = cfg["start"]; gx, gy = cfg["goal"]
print("\n起点(17,18) 膨胀后=%s | 终点(10,28) 膨胀后=%s" %
      ("障碍" if inf[sy][sx] else "可通行", "障碍" if inf[gy][gx] else "可通行"))
