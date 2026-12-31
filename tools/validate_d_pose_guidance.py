"""D 侧位姿引导回归：用 B 的 100 帧带真值位姿集验证 estimate_pose()。

用法：
    python tools/validate_d_pose_guidance.py

输入：`data/b_sensor_spec.json:pose_guidance`、`data/qr_dataset_pose/labels_pose.csv` + 帧图
输出：`outputs/d_pose_guidance/summary.json`、`outputs/d_pose_guidance/report.md`

说明：这是纯软件仿真验证，相机参数为 AGV-A04-L 车头下视相机设计标称基线（镜高 0.30 m，内参 fx=457.0074 与 A03-R2 相同），非实物标定。
"""
import argparse
import csv
import json
import sys
from collections import Counter
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
DEFAULT_DATASET = ROOT / "data" / "qr_dataset_pose"
DEFAULT_OUT = ROOT / "outputs" / "d_pose_guidance"


def validate(dataset_dir=DEFAULT_DATASET, spec_file=None):
    from modules.d_pose_guidance import (estimate_pose, ideal_pose,
                                         is_pose_valid, load_pose_guidance,
                                         pose_error)

    dataset_dir = Path(dataset_dir)
    guidance = load_pose_guidance(spec_file) if spec_file else load_pose_guidance()
    with (dataset_dir / "labels_pose.csv").open(encoding="utf-8-sig") as f:
        labels = list(csv.DictReader(f))

    rows = []
    for row in labels:
        img = dataset_dir / row["filename"]
        got = estimate_pose(img, expected_payload=row["expected"],
                            expected_category="landmark", guidance=guidance)
        rvec_gt, tvec_gt = ideal_pose(row["type"], float(row["value"]), guidance)
        record = {
            "frame": int(row["frame"]),
            "filename": row["filename"],
            "expected": row["expected"],
            "b_decoded": row["decoded"] == "True",
            "d_decoded": bool(got["success"]),
            "b_reason": row["reason"],
            "d_reason": got["reason"],
            "b_pose_valid": row["pose_valid"],
        }
        b_pos_err = float(row["pos_err_m"]) if row["pos_err_m"] else None
        b_ang_err = float(row["ang_err_deg"]) if row["ang_err_deg"] else None
        if got["success"]:
            pos_err, ang_err = pose_error(rvec_gt, tvec_gt, got["rvec"], got["tvec"])
            record.update({
                "est_z_m": round(got["depth_m"], 4),
                "pos_err_m": round(pos_err, 4),
                "ang_err_deg": round(ang_err, 4),
                "pose_valid": is_pose_valid(pos_err, ang_err, guidance),
                "b_pos_err_m": b_pos_err,
                "b_ang_err_deg": b_ang_err,
            })
        else:
            record.update({"est_z_m": None, "pos_err_m": None,
                           "ang_err_deg": None, "pose_valid": False,
                           "b_pos_err_m": b_pos_err,
                           "b_ang_err_deg": b_ang_err})
        rows.append(record)

    decoded = sum(1 for r in rows if r["d_decoded"])
    valid = sum(1 for r in rows if r["pose_valid"])
    pos_errs = [r["pos_err_m"] for r in rows if r["pos_err_m"] is not None]
    ang_errs = [r["ang_err_deg"] for r in rows if r["ang_err_deg"] is not None]
    reason_match = sum(1 for r in rows if r["b_reason"] == r["d_reason"])
    # B 的 CSV 数值保留 3~4 位小数；允许 0.002 m / 0.01° 的舍入差
    value_match = sum(1 for r in rows if r["d_decoded"] and
                      abs(r["pos_err_m"] - r["b_pos_err_m"]) <= 0.002 and
                      abs(r["ang_err_deg"] - r["b_ang_err_deg"]) <= 0.01)

    checks = {
        "decoded_rate_consistent_with_b": decoded == sum(1 for r in rows if r["b_decoded"]),
        "reason_consistent_with_b": reason_match == len(rows),
        "pose_valid_consistent_with_b": valid == sum(1 for r in rows if r["b_pose_valid"] == "True"),
        "position_within_threshold": bool(pos_errs) and max(pos_errs) <= guidance["pose_error_threshold"]["position_m"],
        "angle_within_threshold": bool(ang_errs) and max(ang_errs) <= guidance["pose_error_threshold"]["angle_deg"],
        "error_values_consistent_with_b": value_match == decoded,
    }
    summary = {
        "scope": "D6 位姿引导｜D 侧 estimate_pose() 对 B 100 帧带真值位姿集的回归",
        "basis": guidance["basis"],
        "status": guidance["status"],
        "dataset": str(dataset_dir.relative_to(ROOT)) if dataset_dir.is_relative_to(ROOT) else str(dataset_dir),
        "frame_count": len(rows),
        "decoded": decoded,
        "pose_valid": valid,
        "decode_rate": round(decoded / len(rows), 4),
        "pose_valid_rate": round(valid / len(rows), 4),
        "max_position_error_m": round(max(pos_errs), 4) if pos_errs else None,
        "max_angle_error_deg": round(max(ang_errs), 4) if ang_errs else None,
        "reference_depth_m": guidance["reference_pose"]["tvec"][2],
        "reason_distribution": dict(Counter(r["d_reason"] for r in rows)),
        "reason_match_with_b": reason_match,
        "error_match_with_b": value_match,
        "checks": checks,
        "passed": all(checks.values()),
    }
    return summary, rows


def write_report(summary, rows, out_dir=DEFAULT_OUT):
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    (out_dir / "summary.json").write_text(
        json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8")
    lines = [
        "# D6 位姿引导｜D 侧 estimate_pose() 回归报告",
        "",
        f"> 数据集：`{summary['dataset']}`（{summary['frame_count']} 帧）；"
        f"参数源：`data/b_sensor_spec.json:pose_guidance`（{summary['status']}）。",
        "",
        "## 汇总",
        "",
        "| 指标 | D 侧实测 | B 侧标签 | 阈值 |",
        "|---|---:|---:|---:|",
        f"| 解码成功 | {summary['decoded']}/{summary['frame_count']}（{summary['decode_rate']:.1%}） | 98/100 | — |",
        f"| 位姿有效 | {summary['pose_valid']}/{summary['frame_count']}（{summary['pose_valid_rate']:.1%}） | 98/100 | — |",
        f"| 最大位置误差 | {summary['max_position_error_m']} m | 0.0022 m | ≤0.10 m |",
        f"| 最大角度误差 | {summary['max_angle_error_deg']}° | 3.522° | ≤5.0° |",
        f"| 参考深度 | {summary['reference_depth_m']} m | 0.3109 m | A 下视镜头高 0.30–0.35 m |",
        "",
        f"- 原因码逐帧一致：{summary['reason_match_with_b']}/{summary['frame_count']}；"
        f"误差数值一致：{summary['error_match_with_b']}/{summary['decoded']}。",
        f"- 结论：**{'PASS' if summary['passed'] else 'FAIL'}**"
        "（全部为合成二维码与标称相机仿真，非实机标定）。",
        "",
    ]
    (out_dir / "report.md").write_text("\n".join(lines), encoding="utf-8")


def main():
    parser = argparse.ArgumentParser(description="D 侧位姿引导回归")
    parser.add_argument("--dataset", default=str(DEFAULT_DATASET))
    parser.add_argument("--output", default=str(DEFAULT_OUT))
    args = parser.parse_args()
    summary, rows = validate(args.dataset)
    write_report(summary, rows, args.output)
    print(json.dumps(summary, ensure_ascii=False, indent=2))
    return 0 if summary["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
