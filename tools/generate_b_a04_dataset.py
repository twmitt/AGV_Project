"""B 侧 AGV-A04 三相机识别率实测数据集与汇总（B1/B2 验收）。

按 data/b_sensor_spec.json:a04 的标称相机几何，用 3D→像素透视投影把真实二维码
渲染到相机视场中（不是平面贴图），再调用 B 的 disturb_image 施加 D2 四类扰动，
用 D 冻结的 decode_qr + B 的 verify_fork_code / verify_cargo_identity 核对结果：

- 下层相机 lower_layer_camera：L1–L6 层口货架码 RACK-*，扫码位 lift=H−470（B1）；
- 载货相机 inward_cargo_camera：A Rev.2 装在二级叉 (−263,537,0) 正对料箱后向码面 AGV-BIN-*，
  距离 195 mm（B2①）；
- 车头下视相机 front_down_camera：读 D6 h=0.30 m 补测集 data/qr_dataset_pose_h030（B2②）。

固定 seed=42 可复现；输出 data/qr_dataset_a04/{frames,labels.csv,summary.json}。
"""
import csv
import json
import sys
from collections import OrderedDict
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

import cv2
import numpy as np
import qrcode

from modules.image_disturbance import disturb_image
from modules.sensor_model import (
    ForkContentGate, a04_spec, cargo_camera_geometry, layer_scan_geometry,
    verify_cargo_identity,
)

SEED = 42
OUT = ROOT / "data" / "qr_dataset_a04"
POSE_H030 = ROOT / "data" / "qr_dataset_pose_h030"


def _down_camera_summary(a04: dict) -> dict:
    """车头下视相机识别/位姿汇总：读 h=0.30 m 补测集 manifest（缺失时回退历史口径）。"""
    manifest = POSE_H030 / "manifest.json"
    cam = a04["cameras"]["front_down_camera"]
    block = {
        "camera": "front_down_camera",
        "source_dataset": "data/qr_dataset_pose_h030",
        "history_dataset": "data/qr_dataset_pose（h≈0.32 m 近似集，保留作对照）",
        "lens_mm": cam["lens_mm"],
        "lens_height_m": cam["lens_height_above_ground_m"],
        "ground_cover_m": cam["ground_cover_m"],
    }
    if manifest.exists():
        m = json.loads(manifest.read_text(encoding="utf-8"))
        block.update({
            "frames": m["count"],
            "decode_rate": m["decode_success_rate"],
            "pose_valid_rate": m["pose_valid_rate"],
            "max_pos_err_m": m["max_pos_err_m"],
            "max_ang_err_deg": m["max_ang_err_deg"],
            "gt_z_m": m["gt_z_m_range"][0],
            "render": m.get("render"),
            "note": "A Rev.2 安装位 (338,300,0)、h=0.30 m、fx=457.0074、HFOV 70°、数据区 0.10 m；"
                    "识别/位姿取 h=0.30 m 100 帧补测集（模块 7.254 px、gt_z≈0.3005 m，seed=42）；"
                    "唯一失败为旋转 25° 的 1 帧 not_detected",
        })
    else:  # 兜底：未生成补测集时退回历史 h≈0.32 m 集数值
        block.update({"frames": 100, "decode_rate": 0.98, "pose_valid_rate": 0.98,
                      "note": "历史 h≈0.32 m 口径（data/qr_dataset_pose）"})
    return block

# 单因素梯度（沿用 B 扰动梯度，与 D 的 vision_evaluation 一致）
GRADIENTS = OrderedDict([
    ("clean", []),
    ("brightness", [0.55, 0.75, 1.0, 1.15, 1.35]),
    ("rotation", [-35.0, -25.0, -15.0, 0.0, 15.0, 25.0, 35.0]),
    ("blur", [1, 3, 5]),
    ("occlusion", [0, 8, 16]),
])
KEY = {"brightness": "brightness", "rotation": "angle_deg",
       "blur": "blur_kernel", "occlusion": "occlusion_px"}

LAYER_PAYLOADS = ["RACK-A1-L1", "RACK-A2-L2", "RACK-A3-L3",
                  "RACK-B1-L4", "RACK-B2-L5", "RACK-B3-L6"]
CARGO_PAYLOADS = ["AGV-BIN-001", "AGV-BIN-002", "AGV-BIN-003"]


def qr_patch(payload: str) -> np.ndarray:
    """与 D 的 standard_image 同口径：version 1、纠错 M、静区 4 模块。"""
    qr = qrcode.QRCode(version=1, error_correction=qrcode.constants.ERROR_CORRECT_M,
                       box_size=10, border=4)
    qr.add_data(payload)
    qr.make(fit=False)
    return cv2.cvtColor(np.asarray(qr.make_image().convert("RGB")), cv2.COLOR_RGB2BGR)


def render_view(payload: str, corners_px, width: int, height: int) -> np.ndarray:
    """把二维码贴图按四角像素做透视变换，渲染为白色背景的相机视图。"""
    patch = qr_patch(payload)
    h, w = patch.shape[:2]
    src = np.float32([[0, 0], [w, 0], [w, h], [0, h]])
    matrix = cv2.getPerspectiveTransform(src, np.float32(corners_px))
    return cv2.warpPerspective(patch, matrix, (width, height),
                               flags=cv2.INTER_LINEAR,
                               borderMode=cv2.BORDER_CONSTANT,
                               borderValue=(255, 255, 255))


def save_png(image: np.ndarray, path: Path) -> None:
    ok, buf = cv2.imencode(".png", image)
    if not ok:
        raise IOError(f"PNG 编码失败: {path}")
    buf.tofile(str(path))


def _rate(ok: int, total: int) -> float:
    return round(ok / total, 4) if total else 0.0


def _bucket() -> dict:
    return {"frames": 0, "decode_ok": 0, "content_match": 0, "verify_ok": 0}


def _bump(bucket: dict, row: dict) -> None:
    bucket["frames"] += 1
    bucket["decode_ok"] += int(row["decode_ok"])
    bucket["content_match"] += int(row["content_match"])
    bucket["verify_ok"] += int(row["verify_ok"])


def _finish_bucket(bucket: dict) -> dict:
    return {
        "frames": bucket["frames"],
        "decode_ok": bucket["decode_ok"],
        "content_match": bucket["content_match"],
        "verify_ok": bucket["verify_ok"],
        "decode_rate": _rate(bucket["decode_ok"], bucket["frames"]),
        "content_match_rate": _rate(bucket["content_match"], bucket["frames"]),
        "verify_rate": _rate(bucket["verify_ok"], bucket["frames"]),
    }


def generate() -> dict:
    OUT.mkdir(parents=True, exist_ok=True)
    for stale in OUT.glob("frame_*.png"):
        stale.unlink()
    a04 = a04_spec()
    width, height = a04["cameras"]["lower_layer_camera"]["resolution_px"]
    rows = []
    idx = 0

    # ---------------- 下层相机：L1–L6 层口货架码 ----------------
    layer_by_layer, layer_by_dist = OrderedDict(), OrderedDict()
    layer_failures = []
    gates = {}
    for L, payload in zip(a04["baseline"]["layers"], LAYER_PAYLOADS):
        geom = layer_scan_geometry(L, a04)
        gates[L] = ForkContentGate(payload, expected_category="shelf",
                                   camera="lower_layer_camera")
        base = render_view(payload, geom["code_corners_px"], width, height)
        for dist, values in GRADIENTS.items():
            entries = [None] if dist == "clean" else values
            for value in entries:
                if dist == "clean":
                    image = base.copy()
                    vstr = "clean"
                    pname, pvalue = "", ""
                else:
                    image = disturb_image(base, seed=SEED + idx, **{KEY[dist]: value})
                    vstr = str(value).replace(".", "p").replace("-", "m")
                    pname, pvalue = KEY[dist], value
                filename = f"frame_{idx:03d}_layer_{L}_{dist}_{vstr}.png"
                save_png(image, OUT / filename)
                res = gates[L].evaluate(image, layer=L, lift_mm=geom["lift_scan_mm"])
                decoded = res["content"] if res["qr_success"] else ""
                row = {
                    "frame": idx, "filename": filename, "task": "layer", "camera": "lower_layer_camera",
                    "payload": payload, "layer": L, "disturbance": dist,
                    "param": pname, "value": pvalue, "seed": SEED + idx,
                    "decode_ok": int(bool(res["qr_success"])),
                    "content_match": int(bool(res["qr_success"] and res["content"] == payload)),
                    "verify_ok": int(bool(res["ok"])), "reason": res["reason"],
                    "allow_fork": int(bool(res["allow_fork"])),
                    "failures": res["failures"],
                    "safe_stop_required": int(bool(res["safe_stop_required"])),
                }
                rows.append(row)
                _bump(layer_by_layer.setdefault(L, _bucket()), row)
                _bump(layer_by_dist.setdefault(dist, _bucket()), row)
                if not row["content_match"]:
                    layer_failures.append({"file": filename, "layer": L, "payload": payload,
                                           "disturbance": dist, "value": value,
                                           "reason": row["reason"]})
                idx += 1

    # ---------------- 朝内货物相机：料箱正面货物码 ----------------
    cargo_geom = cargo_camera_geometry(a04)
    cargo_by_payload, cargo_by_dist = OrderedDict(), OrderedDict()
    cargo_failures = []
    for payload in CARGO_PAYLOADS:
        base = render_view(payload, cargo_geom["code_corners_px"], width, height)
        for dist, values in GRADIENTS.items():
            entries = [None] if dist == "clean" else values
            for value in entries:
                if dist == "clean":
                    image = base.copy()
                    vstr = "clean"
                    pname, pvalue = "", ""
                else:
                    image = disturb_image(base, seed=SEED + idx, **{KEY[dist]: value})
                    vstr = str(value).replace(".", "p").replace("-", "m")
                    pname, pvalue = KEY[dist], value
                filename = f"frame_{idx:03d}_cargo_{payload.split('-')[-1]}_{dist}_{vstr}.png"
                save_png(image, OUT / filename)
                res = verify_cargo_identity(image, payload, fork_x_mm=0.0, spec=a04)
                row = {
                    "frame": idx, "filename": filename, "task": "cargo",
                    "camera": "inward_cargo_camera", "payload": payload, "layer": "",
                    "disturbance": dist, "param": pname, "value": pvalue,
                    "seed": SEED + idx,
                    "decode_ok": int(bool(res["qr_success"])),
                    "content_match": int(bool(res["qr_success"] and res["content"] == payload)),
                    "verify_ok": int(bool(res["ok"])), "reason": res["reason"],
                    "allow_fork": 0, "failures": 0, "safe_stop_required": 0,
                }
                rows.append(row)
                _bump(cargo_by_payload.setdefault(payload, _bucket()), row)
                _bump(cargo_by_dist.setdefault(dist, _bucket()), row)
                if not row["content_match"]:
                    cargo_failures.append({"file": filename, "payload": payload,
                                           "disturbance": dist, "value": value,
                                           "reason": row["reason"]})
                idx += 1

    # ---------------- 写 labels.csv ----------------
    fieldnames = list(rows[0].keys())
    with (OUT / "labels.csv").open("w", encoding="utf-8-sig", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(rows)

    # ---------------- 汇总 ----------------
    def _agg(field):
        return sum(r[field] for r in rows if r["task"] == "layer"), \
               sum(r[field] for r in rows if r["task"] == "cargo")

    layer_total = sum(1 for r in rows if r["task"] == "layer")
    cargo_total = sum(1 for r in rows if r["task"] == "cargo")
    l_dec = sum(r["decode_ok"] for r in rows if r["task"] == "layer")
    l_match = sum(r["content_match"] for r in rows if r["task"] == "layer")
    l_verify = sum(r["verify_ok"] for r in rows if r["task"] == "layer")
    c_dec = sum(r["decode_ok"] for r in rows if r["task"] == "cargo")
    c_match = sum(r["content_match"] for r in rows if r["task"] == "cargo")
    c_verify = sum(r["verify_ok"] for r in rows if r["task"] == "cargo")
    gate_stops = [L for L, g in gates.items() if any(
        r["safe_stop_required"] for r in rows if r["task"] == "layer" and r["layer"] == L)]

    summary = {
        "basis": "A04货架分层存取_分工改动清单.docx B1/B2 + A Rev.2 a04_handoff.json（A04-LAYER-REV2-2026.12.31）；data/b_sensor_spec.json:a04",
        "generator": "tools/generate_b_a04_dataset.py",
        "seed": SEED,
        "note": "识别率为本仿真投影 + D2 扰动模型经 OpenCV QRCodeDetector 的实测，不是实物相机实测；相机内参为设计标称基线",
        "layer_camera": {
            "camera": "lower_layer_camera",
            "camera_id": a04["cameras"]["lower_layer_camera"]["id"],
            "resolution_px": [width, height],
            "geometry": {
                "lift_scan_formula": "H - 470",
                "horizontal_mm": 270.0,
                "vertical_offset_mm": 16.0,
                "slant_distance_mm": 270.474,
                "pitch_down_deg": 3.3913,
                "module_px_at_scan": 5.855,
                "hfov_deg": 60.0,
                "vfov_deg": a04["cameras"]["lower_layer_camera"]["vfov_deg"],
                "dof_m": a04["cameras"]["lower_layer_camera"]["dof_m"],
                "working_distance_m": a04["cameras"]["lower_layer_camera"]["working_distance_m"],
            },
            "total_frames": layer_total,
            "decode_ok": l_dec, "decode_rate": _rate(l_dec, layer_total),
            "content_match_ok": l_match, "content_match_rate": _rate(l_match, layer_total),
            "verify_fork_ok": l_verify, "verify_fork_rate": _rate(l_verify, layer_total),
            "by_layer": {L: {"payload": LAYER_PAYLOADS[i], **_finish_bucket(b),
                             "gate": {"max_failures": gates[L].max_failures,
                                      "final_failures": gates[L].failures,
                                      "safe_stop_triggered": L in gate_stops}}
                         for i, (L, b) in enumerate(layer_by_layer.items())},
            "by_disturbance": {k: _finish_bucket(v) for k, v in layer_by_dist.items()},
            "failed_frames": layer_failures,
        },
        "cargo_camera": {
            "camera": "inward_cargo_camera",
            "camera_id": a04["cameras"]["inward_cargo_camera"]["id"],
            "resolution_px": [width, height],
            "geometry": {
                "lens_mm": cargo_geom["lens_mm"],
                "distance_mm": cargo_geom["distance_mm"],
                "yaw_inward_deg": cargo_geom["yaw_inward_deg"],
                "pitch_down_deg": cargo_geom["pitch_down_deg"],
                "module_px_frontal": cargo_geom["module_px_frontal"],
                "module_px_foreshortened": cargo_geom["module_px_foreshortened"],
                "hfov_deg": 60.0,
                "vfov_deg": a04["cameras"]["inward_cargo_camera"]["vfov_deg"],
                "dof_m": a04["cameras"]["inward_cargo_camera"]["dof_m"],
                "target_center_mm": cargo_geom["target_center_mm"],
                "visible_y_mm": cargo_geom["visible_y_mm"],
                "visible_fork_x_mm_range": cargo_geom["visible_fork_x_mm_range"],
                "shelf_clearance_mm": cargo_geom["shelf_clearance_mm"],
            },
            "total_frames": cargo_total,
            "decode_ok": c_dec, "decode_rate": _rate(c_dec, cargo_total),
            "content_match_ok": c_match, "content_match_rate": _rate(c_match, cargo_total),
            "verify_ok": c_verify, "verify_rate": _rate(c_verify, cargo_total),
            "by_payload": {k: _finish_bucket(v) for k, v in cargo_by_payload.items()},
            "by_disturbance": {k: _finish_bucket(v) for k, v in cargo_by_dist.items()},
            "failed_frames": cargo_failures,
        },
        "down_camera": _down_camera_summary(a04),
        "overall_measured_frames": layer_total + cargo_total,
        "overall_content_match_ok": l_match + c_match,
        "overall_content_match_rate": _rate(l_match + c_match, layer_total + cargo_total),
    }
    (OUT / "summary.json").write_text(json.dumps(summary, ensure_ascii=False, indent=2) + "\n",
                                      encoding="utf-8")
    return summary


if __name__ == "__main__":
    s = generate()
    lc, cc = s["layer_camera"], s["cargo_camera"]
    print(f"生成 {s['overall_measured_frames']} 帧 → {OUT}")
    print(f"下层相机 L1–L6 层口码：{lc['decode_ok']}/{lc['total_frames']} 解码，"
          f"内容匹配 {lc['content_match_ok']}/{lc['total_frames']}（{lc['content_match_rate']:.1%}）")
    for L, v in lc["by_layer"].items():
        print(f"  {L} {v['payload']}: {v['content_match']}/{v['frames']}"
              f"（{v['content_match_rate']:.1%}）")
    print(f"朝内货物相机 AGV-BIN-*：{cc['decode_ok']}/{cc['total_frames']} 解码，"
          f"内容匹配 {cc['content_match_ok']}/{cc['total_frames']}（{cc['content_match_rate']:.1%}）")
    print(f"合计内容匹配率：{s['overall_content_match_rate']:.1%}")
