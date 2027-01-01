"""D 侧位姿引导回归：用 B 的 100 帧带真值位姿集验证 estimate_pose()。

用法：
    python tools/validate_d_pose_guidance.py                      # 默认 h=0.30 当前口径集
    python tools/validate_d_pose_guidance.py --dataset data/qr_dataset_pose  # 历史 h≈0.32 对照集
    python tools/validate_d_pose_guidance.py --lens-height 0.30  # 显式指定镜头高
    python tools/validate_d_pose_guidance.py --legacy-box-px 7   # 显式按历史整数 box 重建真值

输入：`data/b_sensor_spec.json:pose_guidance`、`data/qr_dataset_pose_h030/labels_pose.csv` + 帧图
（历史对照集 `data/qr_dataset_pose/` 仍可显式指定）
输出：`outputs/d_pose_guidance/summary.json`、`outputs/d_pose_guidance/report.md`

真值几何：默认按数据集 `manifest.json` 自动判定——
- 含 `render` 字段（B 新版生成器）：按镜头高 h 的亚像素角点 `modules.d_pose_guidance.ideal_corners()`
  重建真值（h=0.30 时模块 7.254 px、总边长 210 px、数据区深度 0.3005 m）；
- 无 `render` 字段（历史整数 box=7 集）：回退整数像素/模块几何（深度 0.3109 m）。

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
DEFAULT_DATASET = ROOT / "data" / "qr_dataset_pose_h030"
LEGACY_DATASET = ROOT / "data" / "qr_dataset_pose"
DEFAULT_OUT = ROOT / "outputs" / "d_pose_guidance"


def _resolve_geometry(dataset_dir, guidance, lens_height_m=None, box_size_px=None):
    """判定真值几何口径：显式参数 > 数据集 manifest > 默认（镜头高 h）。

    Returns:
        dict: `lens_height_m`、`box_size_px`（二者只取其一）、`mode`、`source`、
        `manifest`（若有）与 `render` 几何信息。
    """
    from modules.d_pose_guidance import render_geometry

    manifest = None
    manifest_file = Path(dataset_dir) / "manifest.json"
    if manifest_file.exists():
        try:
            manifest = json.loads(manifest_file.read_text(encoding="utf-8-sig"))
        except (OSError, ValueError):
            manifest = None

    source = "cli_override"
    if lens_height_m is None and box_size_px is None:
        if manifest and isinstance(manifest.get("render"), dict):
            lens_height_m = manifest["render"].get(
                "lens_height_m", manifest.get("lens_height_above_ground_m"))
            source = "manifest.render.lens_height_m"
        else:
            box_size_px = guidance["qr_box_size_px"]
            source = "manifest_legacy_integer_box" if manifest else "guidance.qr_box_size_px"

    geom = render_geometry(guidance, lens_height_m=lens_height_m, box_size_px=box_size_px)
    return {
        "mode": geom["mode"],
        "source": source,
        "lens_height_m": geom["lens_height_m"],
        "box_size_px": box_size_px,
        "module_px_nominal": geom["module_px_nominal"],
        "module_px_effective": geom["module_px_effective"],
        "box_side_px": geom["box_side_px"],
        "origin_px": geom["origin_px"],
        "manifest_render": manifest.get("render") if isinstance(manifest, dict) else None,
    }


def validate(dataset_dir=DEFAULT_DATASET, spec_file=None,
             lens_height_m=None, box_size_px=None):
    from modules.d_pose_guidance import (estimate_pose, ideal_pose,
                                         is_pose_valid, load_pose_guidance,
                                         pose_error)

    dataset_dir = Path(dataset_dir)
    guidance = load_pose_guidance(spec_file) if spec_file else load_pose_guidance()
    dataset_geometry = _resolve_geometry(dataset_dir, guidance,
                                         lens_height_m=lens_height_m,
                                         box_size_px=box_size_px)
    gt_lens_height = dataset_geometry["lens_height_m"]
    gt_box_px = dataset_geometry["box_size_px"]
    with (dataset_dir / "labels_pose.csv").open(encoding="utf-8-sig") as f:
        labels = list(csv.DictReader(f))

    rows = []
    for row in labels:
        img = dataset_dir / row["filename"]
        got = estimate_pose(img, expected_payload=row["expected"],
                            expected_category="landmark", guidance=guidance)
        rvec_gt, tvec_gt = ideal_pose(row["type"], float(row["value"]), guidance,
                                      lens_height_m=gt_lens_height,
                                      box_size_px=gt_box_px)
        label_gt_z = (float(row["gt_z_m"])
                      if row.get("gt_z_m") not in (None, "") else None)
        gt_z_d = float(tvec_gt[2])
        record = {
            "frame": int(row["frame"]),
            "filename": row["filename"],
            "expected": row["expected"],
            "b_decoded": row["decoded"] == "True",
            "d_decoded": bool(got["success"]),
            "b_reason": row["reason"],
            "d_reason": got["reason"],
            "b_pose_valid": row["pose_valid"],
            "gt_z_d_m": round(gt_z_d, 4),
            "gt_z_label_m": label_gt_z,
            "gt_z_diff_m": (round(abs(gt_z_d - label_gt_z), 6)
                            if label_gt_z is not None else None),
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
    b_decoded = sum(1 for r in rows if r["b_decoded"])
    valid = sum(1 for r in rows if r["pose_valid"])
    b_valid = sum(1 for r in rows if r["b_pose_valid"] == "True")
    pos_errs = [r["pos_err_m"] for r in rows if r["pos_err_m"] is not None]
    ang_errs = [r["ang_err_deg"] for r in rows if r["ang_err_deg"] is not None]
    b_pos_errs = [r["b_pos_err_m"] for r in rows if r["b_pos_err_m"] is not None]
    b_ang_errs = [r["b_ang_err_deg"] for r in rows if r["b_ang_err_deg"] is not None]
    reason_match = sum(1 for r in rows if r["b_reason"] == r["d_reason"])
    # B 的 CSV 数值保留 3~4 位小数；允许 0.002 m / 0.01° 的舍入差
    value_match = sum(1 for r in rows if r["d_decoded"]
                      and r["b_pos_err_m"] is not None
                      and r["b_ang_err_deg"] is not None
                      and abs(r["pos_err_m"] - r["b_pos_err_m"]) <= 0.002
                      and abs(r["ang_err_deg"] - r["b_ang_err_deg"]) <= 0.01)
    gt_diffs = [r["gt_z_diff_m"] for r in rows if r["gt_z_diff_m"] is not None]
    max_gt_diff = max(gt_diffs) if gt_diffs else None
    gt_zs = [r["gt_z_d_m"] for r in rows]

    render_meta = dataset_geometry.get("manifest_render")
    geometry_matches_manifest = True
    if isinstance(render_meta, dict):
        eff = render_meta.get("module_px_rendered")
        side = render_meta.get("total_box_px")
        if eff is not None:
            geometry_matches_manifest &= (
                abs(float(eff) - dataset_geometry["module_px_effective"]) <= 0.001)
        if side is not None:
            geometry_matches_manifest &= (
                abs(float(side) - dataset_geometry["box_side_px"]) <= 0.01)

    checks = {
        "decoded_rate_consistent_with_b": decoded == b_decoded,
        "reason_consistent_with_b": reason_match == len(rows),
        "pose_valid_consistent_with_b": valid == b_valid,
        "position_within_threshold": bool(pos_errs) and max(pos_errs) <= guidance["pose_error_threshold"]["position_m"],
        "angle_within_threshold": bool(ang_errs) and max(ang_errs) <= guidance["pose_error_threshold"]["angle_deg"],
        "error_values_consistent_with_b": value_match == decoded,
        "gt_depth_consistent_with_b": bool(gt_diffs) and len(gt_diffs) == len(rows)
                                      and max_gt_diff <= 0.0002,
        "geometry_matches_manifest": bool(geometry_matches_manifest),
    }
    summary = {
        "scope": "D6 位姿引导｜D 侧 estimate_pose() 对 B 100 帧带真值位姿集的回归",
        "basis": guidance["basis"],
        "status": guidance["status"],
        "dataset": str(dataset_dir.relative_to(ROOT).as_posix()) if dataset_dir.is_relative_to(ROOT) else str(dataset_dir),
        "geometry": {
            "mode": dataset_geometry["mode"],
            "source": dataset_geometry["source"],
            "lens_height_m": dataset_geometry["lens_height_m"],
            "box_size_px": dataset_geometry["box_size_px"],
            "module_px_nominal": round(dataset_geometry["module_px_nominal"], 4),
            "module_px_effective": round(dataset_geometry["module_px_effective"], 4),
            "box_side_px": dataset_geometry["box_side_px"],
            "origin_px": dataset_geometry["origin_px"],
        },
        "frame_count": len(rows),
        "decoded": decoded,
        "b_decoded": b_decoded,
        "pose_valid": valid,
        "b_pose_valid": b_valid,
        "decode_rate": round(decoded / len(rows), 4),
        "pose_valid_rate": round(valid / len(rows), 4),
        "max_position_error_m": round(max(pos_errs), 4) if pos_errs else None,
        "max_angle_error_deg": round(max(ang_errs), 4) if ang_errs else None,
        "b_max_position_error_m": round(max(b_pos_errs), 4) if b_pos_errs else None,
        "b_max_angle_error_deg": round(max(b_ang_errs), 4) if b_ang_errs else None,
        "reference_depth_m": gt_zs[0] if gt_zs else None,
        "gt_depth_range_m": [min(gt_zs), max(gt_zs)] if gt_zs else None,
        "max_gt_depth_diff_vs_b_m": max_gt_diff,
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
    g = summary["geometry"]
    if g["mode"] == "lens_height_subpixel":
        geom_note = (f"按镜头高 h={g['lens_height_m']:.2f} m 亚像素角点重建真值"
                     f"（模块 {g['module_px_nominal']:.4f} px，总边长 {g['box_side_px']} px，"
                     f"真值深度 {summary['reference_depth_m']} m）")
    else:
        geom_note = (f"历史整数 box={g['box_size_px']:g} px 近似重建真值"
                     f"（真值深度 {summary['reference_depth_m']} m）")
    ref_line = f"{summary['frame_count']} 帧；{geom_note}"
    lines = [
        "# D6 位姿引导｜D 侧 estimate_pose() 回归报告",
        "",
        f"> 数据集：`{summary['dataset']}`（{ref_line}）；"
        f"参数源：`data/b_sensor_spec.json:pose_guidance`（{summary['status']}）。",
        "",
        "## 汇总",
        "",
        "| 指标 | D 侧实测 | B 侧标签 | 阈值 |",
        "|---|---:|---:|---:|",
        f"| 解码成功 | {summary['decoded']}/{summary['frame_count']}（{summary['decode_rate']:.1%}） | {summary['b_decoded']}/{summary['frame_count']} | — |",
        f"| 位姿有效 | {summary['pose_valid']}/{summary['frame_count']}（{summary['pose_valid_rate']:.1%}） | {summary['b_pose_valid']}/{summary['frame_count']} | — |",
        f"| 最大位置误差 | {summary['max_position_error_m']} m | {summary['b_max_position_error_m']} m | ≤0.10 m |",
        f"| 最大角度误差 | {summary['max_angle_error_deg']}° | {summary['b_max_angle_error_deg']}° | ≤5.0° |",
        f"| 真值深度（重建 vs B 标签） | {summary['reference_depth_m']} m（最大差 {summary['max_gt_depth_diff_vs_b_m']} m） | — | ≤0.0002 m |",
        "",
        f"- 原因码逐帧一致：{summary['reason_match_with_b']}/{summary['frame_count']}；"
        f"误差数值一致：{summary['error_match_with_b']}/{summary['decoded']}。",
        f"- 真值几何：{g['mode']}（{g['source']}）。",
        f"- 结论：**{'PASS' if summary['passed'] else 'FAIL'}**"
        "（全部为合成二维码与标称相机仿真，非实机标定）。",
        "",
    ]
    (out_dir / "report.md").write_text("\n".join(lines), encoding="utf-8")


def main():
    parser = argparse.ArgumentParser(description="D 侧位姿引导回归")
    parser.add_argument("--dataset", default=str(DEFAULT_DATASET))
    parser.add_argument("--output", default=str(DEFAULT_OUT))
    parser.add_argument("--lens-height", type=float, default=None,
                        help="按镜头高 h(m) 的亚像素角点重建真值（默认读数据集 manifest.render）")
    parser.add_argument("--legacy-box-px", type=float, default=None,
                        help="历史整数像素/模块近似（如 7），用于 h≈0.32 旧对照集")
    args = parser.parse_args()
    summary, rows = validate(args.dataset, lens_height_m=args.lens_height,
                             box_size_px=args.legacy_box_px)
    write_report(summary, rows, args.output)
    print(json.dumps(summary, ensure_ascii=False, indent=2))
    return 0 if summary["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
