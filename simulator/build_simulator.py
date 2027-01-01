# -*- coding: utf-8 -*-
"""由项目真实地图与订单数据生成单文件交互式仿真系统。"""
import json
import shutil
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
HERE = Path(__file__).resolve().parent
TEMPLATE = HERE / "template.html"
OUTPUT = HERE / "agv_a04_simulator.html"

grid = json.loads((ROOT / "config" / "a03_map_raw.json").read_text(encoding="utf-8"))["grid"]
orders = json.loads((ROOT / "config" / "d_orders_30.json").read_text(encoding="utf-8"))["orders"]
assert len(grid) == 40 and all(len(row) == 50 for row in grid)
assert len(orders) == 30

html = TEMPLATE.read_text(encoding="utf-8")
html = html.replace("__RAW_GRID__", json.dumps(grid, separators=(",", ":")))
html = html.replace("__ORDERS__", json.dumps(orders, ensure_ascii=False, separators=(",", ":")))
assert "__RAW_GRID__" not in html and "__ORDERS__" not in html
OUTPUT.write_text(html, encoding="utf-8")

desktop = Path(r"C:\Users\21545\Desktop\AGV-A04-L_交互式仿真系统.html")
shutil.copyfile(OUTPUT, desktop)
print(f"generated {OUTPUT} ({OUTPUT.stat().st_size} bytes), orders={len(orders)}")
print(f"desktop copy {desktop}")
