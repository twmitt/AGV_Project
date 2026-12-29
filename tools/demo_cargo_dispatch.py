"""货物扫码派单演示。可用 --image 指定二维码图片，--orders 指定订单表。"""
import argparse
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from modules.d_cargo_dispatch import plan_cargo_delivery
from modules.vision_evaluation import standard_image


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--image", type=Path)
    parser.add_argument("--orders", type=Path, default=ROOT / "config/d_cargo_demo.json")
    args = parser.parse_args()
    orders = json.loads(args.orders.read_text(encoding="utf-8-sig"))["destinations"]
    image = args.image if args.image else standard_image("AGV-BIN-001")[0]
    result = plan_cargo_delivery(image, orders)
    print(json.dumps({k: v for k, v in result.items() if k != "path"},
                     ensure_ascii=False, indent=2))
    if result["ok"]:
        print("路径格点数", len(result["path"]))
    return 0 if result["ok"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
