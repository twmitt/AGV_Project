"""D6 位姿引导改造(B 侧)：对齐 AGV-A04-L 车头下视相机标称参数，生成带真值位姿的扰动集并评估误差。

口径依据：
- A_Cainiao_AGV/parameters_tote.json cameras.ground_camera 与
  data/b_sensor_spec.json:a04.cameras.front_down_camera（AGV-A04-L Rev.2）：车头下视相机 640×480、fx=fy=457.0074、
  cx=320、cy=240、光轴垂直向下、镜头高 0.30m，读地面地标码 LMK-；
- 分工：B 负责相机内参/二维码物理边长(b_sensor_spec.json:pose_guidance)、
  带真值位姿的扰动测试集、位姿误差评估与扰动失效边界重定；
  D 负责 estimate_pose()(solvePnP) 主函数与视觉对准伺服对接；C 负责视觉对准控制。
- 参数全部取自 b_sensor_spec.json 的 pose_guidance，固定 seed=42 可复现。
  所有相机参数为设计标称基线，非实物标定。

用法：
    python tools/generate_b_pose_dataset.py                 # 默认 h=0.30 m → data/qr_dataset_pose_h030
    python tools/generate_b_pose_dataset.py --lens-height 0.30 --output-dir data/qr_dataset_pose_h030

说明：按镜头高 h 精确渲染模块像素 = fx·(qr_data_side_m/21)/h（h=0.30 m 时 7.254 px，非整数），
用 32× 超采样 + 最近邻缩放到目标像素得到，替代旧版整数 box_size=7（隐含深度 0.3109 m）的近似。
"""
import argparse
import csv
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

import cv2
import numpy as np
import qrcode
from modules.image_disturbance import disturb_image
from modules.vision import decode_qr
from modules.vision_evaluation import GRADIENTS

SPEC = json.loads((ROOT / "data" / "b_sensor_spec.json").read_text(encoding="utf-8"))
PG = SPEC["pose_guidance"]
CAM = PG["camera_matrix"]
K = np.array([[CAM["fx"], 0.0, CAM["cx"]],
              [0.0, CAM["fy"], CAM["cy"]],
              [0.0, 0.0, 1.0]], dtype=np.float64)
DIST = np.array(PG["distortion_coeffs"], dtype=np.float64)
OBJ = np.array(PG["object_points_m"], dtype=np.float64)
THR_POS = PG["pose_error_threshold"]["position_m"]
THR_ANG = PG["pose_error_threshold"]["angle_deg"]
W, H = PG["image_width_px"], PG["image_height_px"]
BORDER = PG["qr_border_modules"]
N_DATA_MODULES = 21          # QR version 1 数据区模块数
SEED = 42
SUPERSAMPLE = 32             # 超采样倍数：先 32 px/模块生成，再 INTER_AREA 缩到目标尺寸
DEFAULT_OUT = ROOT / "data" / "qr_dataset_pose_h030"

# 100 帧扰动配额与类型（D5 口径；因 tools/generate_b_100frames.py 已随旧场景清理删除，此处内联）
KEYS = {
    "P1": "brightness",
    "P2": "angle_deg",
    "P5_gaussian": "blur_kernel",
    "D2_center_occlusion": "occlusion_px",
}
NAMES = {
    "P1": "brightness",
    "P2": "rotation",
    "P5_gaussian": "blur",
    "D2_center_occlusion": "occlusion",
}
QUOTA = {
    "P1": 30,                    # 5 档 × 6
    "P2": 35,                    # 7 档 × 5
    "P5_gaussian": 20,           # 3 档（7/7/6）
    "D2_center_occlusion": 15,   # 3 档 × 5
}


def save_png(image, path):
    """imencode + tofile 写 PNG，兼容中文路径。"""
    ok, buf = cv2.imencode(".png", image)
    if not ok:
        raise IOError(f"编码失败: {path}")
    buf.tofile(str(path))


def build_plan():
    """按配额把每帧分配到具体扰动类型与梯度值，轮转覆盖全部梯度（确定性交错顺序）。"""
    plan = []
    for kind, total in QUOTA.items():
        values = GRADIENTS[kind]
        for i in range(total):
            plan.append((kind, values[i % len(values)]))
    order = []
    buckets = {kind: [p for p in plan if p[0] == kind] for kind in QUOTA}
    idx = {kind: 0 for kind in QUOTA}
    kinds = list(QUOTA)
    while len(order) < len(plan):
        for kind in kinds:
            if idx[kind] < len(buckets[kind]):
                order.append(buckets[kind][idx[kind]])
                idx[kind] += 1
    return order


def render_standard_image(payload, lens_height_m):
    """按镜头高 h 渲染 640×480 下视标准帧（QR 居中、静区 4 模块、正对）。

    模块像素 = fx · (qr_data_side_m / 21) / h（h=0.30 m → 7.254 px，非整数），
    先按 SUPERSAMPLE px/模块生成再 INTER_AREA 缩放；返回 (BGR 图, 数据区四角像素, 渲染元信息)。
    """
    data_side_px = CAM["fx"] * PG["qr_data_side_m"] / lens_height_m
    module_px = data_side_px / N_DATA_MODULES
    n_modules = N_DATA_MODULES + 2 * BORDER
    total_px = module_px * n_modules

    code = qrcode.QRCode(version=PG["qr_version"],
                         error_correction=qrcode.constants.ERROR_CORRECT_M,
                         box_size=SUPERSAMPLE, border=BORDER)
    code.add_data(payload)
    code.make(fit=False)
    qr = cv2.cvtColor(np.asarray(code.make_image().convert("RGB")), cv2.COLOR_RGB2BGR)
    side = int(round(total_px))
    # 用最近邻采样缩到目标尺寸：模块像素 7.254 非整数，最近邻保持黑白硬边（与旧整数渲染同类），
    # 避免双线性灰边使 QRCodeDetector 在个别帧漏检；多出的 0.25 px/模块体现为个别模块宽 8 px。
    qr = cv2.resize(qr, (side, side), interpolation=cv2.INTER_NEAREST)

    image = np.full((H, W, 3), 255, np.uint8)
    x0, y0 = int(round((W - side) / 2.0)), int(round((H - side) / 2.0))
    image[y0:y0 + side, x0:x0 + side] = qr

    # 实际贴入后的有效模块像素（因取整与超采样缩放，按实际边长回算）
    module_eff = side / float(n_modules)
    q = BORDER * module_eff
    corners = np.float32([[x0 + q, y0 + q],
                          [x0 + side - q, y0 + q],
                          [x0 + side - q, y0 + side - q],
                          [x0 + q, y0 + side - q]]).reshape(4, 2)
    meta = {
        "lens_height_m": float(lens_height_m),
        "module_px_nominal": round(module_px, 4),
        "module_px_rendered": round(module_eff, 4),
        "data_side_px": round(data_side_px, 2),
        "total_box_px": float(side),
        "supersample": SUPERSAMPLE,
        "method": "QR 32× 超采样后最近邻缩到目标像素（模块像素可为非整数，保持黑白硬边）",
    }
    return image, corners, meta


def pose_from_points(points):
    """四角点像素坐标 -> solvePnP 位姿 (rvec, tvec)。"""
    ok, rvec, tvec = cv2.solvePnP(OBJ, np.asarray(points, dtype=np.float64),
                                  K, DIST, flags=cv2.SOLVEPNP_ITERATIVE)
    return ok, rvec.ravel(), tvec.ravel()


def ideal_corners(kind, value, base_corners):
    """无扰动理想几何下的四角点：正对标准图，旋转扰动则绕图像中心旋转同角度。"""
    corners = np.asarray(base_corners, dtype=np.float32).reshape(-1, 1, 2)
    if kind == "P2":
        M = cv2.getRotationMatrix2D((W / 2, H / 2), value, 1)
        corners = cv2.transform(corners, M)
    return corners.reshape(4, 2)


def pose_error(rvec_gt, tvec_gt, rvec_est, tvec_est):
    """位置误差(m) = tvec 欧氏差；角度误差(deg) = 两旋转向量夹角。"""
    pos = float(np.linalg.norm(tvec_est - tvec_gt))
    R_gt, _ = cv2.Rodrigues(rvec_gt.astype(np.float64))
    R_est, _ = cv2.Rodrigues(rvec_est.astype(np.float64))
    angle = float(np.degrees(np.arccos(np.clip(
        (np.trace(R_gt.T @ R_est) - 1) / 2, -1.0, 1.0))))
    return pos, angle


def landmark_payload(i):
    """合法地标码 LMK-<区域><序号>，对应 classify_qr 的 landmark 类。"""
    return f"LMK-{chr(ord('A') + (i // 25) % 4)}{i % 25 + 1:02d}"


def main():
    parser = argparse.ArgumentParser(description="B 侧带真值位姿 100 帧扰动集生成")
    parser.add_argument("--lens-height", type=float,
                        default=float(PG["lens_height_above_ground_m"]),
                        help="下视镜头离地高 h（m），默认取 b_sensor_spec.pose_guidance（0.30）")
    parser.add_argument("--output-dir", type=Path, default=DEFAULT_OUT)
    parser.add_argument("--seed", type=int, default=SEED)
    args = parser.parse_args()
    out = Path(args.output_dir)
    out.mkdir(parents=True, exist_ok=True)

    plan = build_plan()
    det = cv2.QRCodeDetector()
    rows = []
    base_corners = None
    render_meta = None
    for i, (kind, value) in enumerate(plan):
        payload = landmark_payload(i)
        base, base_corners, render_meta = render_standard_image(payload, args.lens_height)
        key, name = KEYS[kind], NAMES[kind]
        image = disturb_image(base, seed=args.seed + i, **{key: value})
        vstr = str(value).replace(".", "p").replace("-", "m")
        filename = f"frame_{i:03d}_{name}_{vstr}.png"
        save_png(image, out / filename)

        _, rvec_gt, tvec_gt = pose_from_points(ideal_corners(kind, value, base_corners))
        result = decode_qr(image)
        decoded = bool(result["success"] and result["content"] == payload)
        content, points, _ = det.detectAndDecode(image)
        if points is not None:
            ok_p, rvec_est, tvec_est = pose_from_points(points)
            pos_err, ang_err = pose_error(rvec_gt, tvec_gt, rvec_est, tvec_est)
            pose_valid = bool(ok_p and pos_err <= THR_POS and ang_err <= THR_ANG)
        else:
            pos_err, ang_err, pose_valid = None, None, False
        rows.append({
            "frame": i, "filename": filename, "type": kind, "name": name,
            "param": key, "value": value, "seed": args.seed + i,
            "expected": payload, "decoded": decoded,
            "gt_z_m": round(float(tvec_gt[2]), 4),
            "est_z_m": round(float(tvec_est[2]), 4) if points is not None else "",
            "pos_err_m": "" if pos_err is None else round(pos_err, 4),
            "ang_err_deg": "" if ang_err is None else round(ang_err, 3),
            "pose_valid": pose_valid,
            "reason": result["reason"],
        })

    with (out / "labels_pose.csv").open("w", encoding="utf-8-sig", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)

    by_type, by_gradient = {}, {}
    for r in rows:
        by_type.setdefault(r["type"], []).append(r)
        by_gradient.setdefault((r["type"], r["value"]), []).append(r)
    valid_pos = [r["pos_err_m"] for r in rows if r["pos_err_m"] != ""]
    valid_ang = [r["ang_err_deg"] for r in rows if r["ang_err_deg"] != ""]
    gt_z = [r["gt_z_m"] for r in rows]
    summary = {
        "generator": "tools/generate_b_pose_dataset.py",
        "basis": PG["basis"],
        "camera_role": PG["camera_role"],
        "camera_status": PG["status"],
        "code_category": PG["code_category"],
        "resolution_px": [W, H],
        "lens_height_above_ground_m": float(args.lens_height),
        "render": render_meta,
        "gt_z_m_range": [min(gt_z), max(gt_z)],
        "seed": args.seed, "count": len(rows),
        "camera_matrix": CAM, "qr_data_side_m": PG["qr_data_side_m"],
        "threshold": PG["pose_error_threshold"],
        "decode_success_rate": sum(r["decoded"] for r in rows) / len(rows),
        "pose_valid_rate": sum(r["pose_valid"] for r in rows) / len(rows),
        "pose_valid_count": sum(r["pose_valid"] for r in rows),
        "max_pos_err_m": max(valid_pos) if valid_pos else None,
        "max_ang_err_deg": max(valid_ang) if valid_ang else None,
        "by_type": {
            k: {"count": len(v), "decode_rate": sum(r["decoded"] for r in v) / len(v),
                "pose_valid_rate": sum(r["pose_valid"] for r in v) / len(v)}
            for k, v in by_type.items()},
        "by_gradient": [
            {"type": k[0], "value": k[1], "count": len(v),
             "decode_rate": sum(r["decoded"] for r in v) / len(v),
             "pose_valid_rate": sum(r["pose_valid"] for r in v) / len(v),
             "max_pos_err_m": max([r["pos_err_m"] for r in v if r["pos_err_m"] != ""] or [None]),
             "max_ang_err_deg": max([r["ang_err_deg"] for r in v if r["ang_err_deg"] != ""] or [None])}
            for k, v in sorted(by_gradient.items())],
    }
    (out / "manifest.json").write_text(
        json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8")

    print(f"生成 {len(rows)} 帧带真值位姿样本（{W}x{H}, {PG['camera_role']}, h={args.lens_height} m）→ {out}")
    print(f"渲染：模块 {render_meta['module_px_nominal']} px（实际 {render_meta['module_px_rendered']} px）、"
          f"数据区 {render_meta['data_side_px']} px、整码 {render_meta['total_box_px']} px；真值深度 {min(gt_z)}–{max(gt_z)} m")
    print(f"解码成功率 {summary['decode_success_rate']:.1%}，位姿有效率 {summary['pose_valid_rate']:.1%}")
    print(f"最大位置误差 {summary['max_pos_err_m']}m，最大角度误差 {summary['max_ang_err_deg']}°")
    for kind, stat in summary["by_type"].items():
        print(f"  {kind} ({NAMES[kind]}): 解码{stat['decode_rate']:.1%} / 位姿有效{stat['pose_valid_rate']:.1%}")
    print("失效边界(位姿有效率<100%的梯度):")
    for g in summary["by_gradient"]:
        if g["pose_valid_rate"] < 1.0:
            print(f"  {g['type']} value={g['value']}: "
                  f"位姿有效{g['pose_valid_rate']:.1%}, 最大位置误差{g['max_pos_err_m']}m, "
                  f"最大角度误差{g['max_ang_err_deg']}°")


if __name__ == "__main__":
    main()
