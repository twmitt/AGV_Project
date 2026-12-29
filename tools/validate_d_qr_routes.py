"""复核 B 的图像及 D 的目标码校验。默认仅输出统计。"""
import argparse
import csv
import json
import sys
from collections import Counter
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from modules.vision import verify_qr


def validate(dataset):
    with (dataset / "labels.csv").open(encoding="utf-8-sig", newline="") as f:
        rows = list(csv.DictReader(f))
    if not rows:
        raise ValueError("标签表为空")
    counts, failures = Counter(), []
    for row in rows:
        result = verify_qr(dataset / row["filename"], row["expected"], row["category"])
        counts[(row["category"], result["success"])] += 1
        if not result["success"]:
            failures.append({"file": row["filename"], **result})
    return {"total": len(rows), "passed": len(rows) - len(failures),
            "by_category": {category: {"passed": counts[(category, True)],
                                       "failed": counts[(category, False)]}
                            for category in sorted({r["category"] for r in rows})},
            "failures": failures}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--dataset", type=Path, default=ROOT / "data/qr_dataset_three")
    parser.add_argument("--output", type=Path, help="可选 JSON 结果路径")
    args = parser.parse_args()
    result = validate(args.dataset)
    text = json.dumps(result, ensure_ascii=False, indent=2)
    print(text)
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(text + "\n", encoding="utf-8")
    return 0 if result["passed"] == result["total"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
