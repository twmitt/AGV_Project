# -*- coding: utf-8 -*-
"""由项目真实地图与订单数据生成单文件交互式仿真系统。

用法：
    python build_simulator.py                 # 仅生成 simulator/agv_a04_simulator.html
    python build_simulator.py --copy-to DIR   # 生成后额外拷贝一份到指定目录
"""
import argparse
import json
import shutil
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
HERE = Path(__file__).resolve().parent
TEMPLATE = HERE / "template.html"
OUTPUT = HERE / "agv_a04_simulator.html"


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--copy-to",
        type=Path,
        default=None,
        help="可选：生成后将 HTML 额外拷贝到该目录（目录不存在则跳过拷贝，不影响生成）",
    )
    args = parser.parse_args()

    grid = json.loads((ROOT / "config" / "a03_map_raw.json").read_text(encoding="utf-8"))["grid"]
    orders = json.loads((ROOT / "config" / "d_orders_30.json").read_text(encoding="utf-8"))["orders"]
    assert len(grid) == 40 and all(len(row) == 50 for row in grid)
    assert len(orders) == 30

    html = TEMPLATE.read_text(encoding="utf-8")
    html = html.replace("__RAW_GRID__", json.dumps(grid, separators=(",", ":")))
    html = html.replace(
        "__ORDERS__",
        json.dumps(orders, ensure_ascii=False, separators=(",", ":")),
    )
    assert "__RAW_GRID__" not in html and "__ORDERS__" not in html
    OUTPUT.write_text(html, encoding="utf-8")
    print(f"generated {OUTPUT} ({OUTPUT.stat().st_size} bytes), orders={len(orders)}")

    if args.copy_to is not None:
        dest_dir = args.copy_to
        if not dest_dir.is_dir():
            print(f"skip copy: directory not found {dest_dir}")
        else:
            dest = dest_dir / OUTPUT.name
            if dest.exists() and dest.samefile(OUTPUT):
                print(f"skip copy: {dest} is the output file itself")
            else:
                shutil.copyfile(OUTPUT, dest)
                print(f"copied to {dest}")


if __name__ == "__main__":
    main()
