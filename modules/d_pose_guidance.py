"""D 侧位姿引导（D6）：基于下视相机标称内参与 solvePnP 的二维码相对位姿解算。

分工依据：`docs/D6_位姿引导_B传感参数与位姿误差评估.md` §6
- B：提供 `data/b_sensor_spec.json:pose_guidance` 相机内参、二维码物理边长、
  到位精度阈值，以及 `data/qr_dataset_pose_h030/`（h=0.30 当前口径）与
  `data/qr_dataset_pose/`（h≈0.32 历史对照）两套 100 帧带真值位姿扰动集；
- D：本模块主责 `estimate_pose()`（solvePnP）与视觉对准伺服对接接口；
- C：视觉对准控制；A：已锁定 AGV-A04-L Rev.2 三相机安装与标称内参（下层层口 / 朝内货物 / 车头下视；本模块用 `a04.cameras.front_down_camera` 读 LMK-）。

冻结约束：`modules/vision.decode_qr` 的 D4 返回结构 `{success, content, reason}`
保持不变；本模块独立调用 `cv2.QRCodeDetector.detectAndDecode` 取四角点 `points`，
并在其上叠加 D6 类别校验，不修改 B 的唯一分类入口 `classify_qr`。

语义说明：单帧 `estimate_pose` 给出的是「相机坐标系下二维码相对位姿」，
`distance_m` 是相机到码中心的斜距（h=0.30 标称约 0.3005 m；历史整数 box=7
近似集约 0.311 m）；位姿是否有效
（位置误差 ≤0.10 m 且角度误差 ≤5°）需由 `pose_error()` 与参考/真值位姿比较，
用 `is_pose_valid()` 判定，不能直接拿 `distance_m` 与 0.10 m 误差阈值比较。

理想角点几何：`ideal_corners()` / `render_geometry()` 默认按镜头高
`lens_height_above_ground_m`（A04 h=0.30 m）精确渲染：模块像素 =
fx·(qr_data_side_m/21)/h（h=0.30 时 7.254 px，非整数），总边长取整后回算
有效模块像素，得到亚像素角点，与 B 的 `tools/generate_b_pose_dataset.py`
默认生成口径一致；传 `box_size_px=7` 则回退到历史整数像素/模块近似。
"""
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SPEC_FILE = ROOT / "data" / "b_sensor_spec.json"
DEFAULT_DATASET = ROOT / "data" / "qr_dataset_pose_h030"
N_DATA_MODULES = 21  # QR version 1 数据区模块数


def load_pose_guidance(spec_file=SPEC_FILE):
    """读取 B 入库的位姿引导标称参数（设计基线，非实物标定）。"""
    path = Path(spec_file)
    spec = json.loads(path.read_text(encoding="utf-8-sig"))
    return spec["pose_guidance"]


def camera_matrix(guidance=None):
    """3x3 相机内参矩阵 K。"""
    pg = guidance or load_pose_guidance()
    c = pg["camera_matrix"]
    import numpy as np
    return np.array([[c["fx"], 0.0, c["cx"]],
                     [0.0, c["fy"], c["cy"]],
                     [0.0, 0.0, 1.0]], dtype=np.float64)


def object_points(guidance=None):
    """二维码数据区四角 3D 点（TL, TR, BR, BL，与 detectAndDecode 顺序一致）。"""
    import numpy as np
    pg = guidance or load_pose_guidance()
    return np.array(pg["object_points_m"], dtype=np.float64)


def distortion_coeffs(guidance=None):
    """畸变系数（A04 设计零基线，沿用 A03-R2 零畸变假设）。"""
    import numpy as np
    pg = guidance or load_pose_guidance()
    return np.array(pg["distortion_coeffs"], dtype=np.float64)


def _read_image(image):
    """兼容 BGR ndarray、灰度图、以及 Windows 中文路径字符串/Path。"""
    try:
        import cv2
        import numpy as np
    except ImportError:
        return None, "opencv_unavailable"
    if isinstance(image, (str, Path)):
        try:
            data = np.frombuffer(Path(image).read_bytes(), dtype=np.uint8)
            img = cv2.imdecode(data, cv2.IMREAD_COLOR) if data.size else None
        except (OSError, ValueError, cv2.error):
            img = None
        if img is None:
            return None, "image_read_failed"
        return img, None
    if image is None or getattr(image, "size", 0) == 0:
        return None, "empty_image"
    return image, None


def detect_qr_corners(image):
    """返回 `(content, points)`；`points` 为 detectAndDecode 的四角像素坐标。

    不改动 `decode_qr` 的冻结返回结构，供位姿解算独立使用。
    """
    import cv2
    img, err = _read_image(image)
    if err is not None:
        return None, None
    content, points, _ = cv2.QRCodeDetector().detectAndDecode(img)
    return (content or None), (points if points is not None else None)


def estimate_pose(image, expected_payload=None, expected_category="landmark",
                  guidance=None, spec_file=SPEC_FILE):
    """从单帧图像解算二维码相对位姿（供 C 视觉对准伺服使用）。

    Args:
        image: BGR ndarray 或图像路径。
        expected_payload: 可选，非空时要求解码内容与之完全一致。
        expected_category: 可选，默认 `"landmark"`（下视相机只读地面地标码）；
            传 `None` 关闭类别门控。
        guidance: 可选，B 的 `pose_guidance` 字典；默认从 `spec_file` 读取。
        spec_file: `data/b_sensor_spec.json` 路径。

    Returns:
        dict: `{success, reason, content, category, rvec, tvec, distance_m,
                depth_m, lateral_m, vertical_m}`。失败时位姿字段为 None。
    """
    import cv2
    import numpy as np

    pg = guidance if guidance is not None else load_pose_guidance(spec_file)
    fail = {"success": False, "reason": None, "content": None, "category": None,
            "rvec": None, "tvec": None, "distance_m": None,
            "depth_m": None, "lateral_m": None, "vertical_m": None}

    img, err = _read_image(image)
    if err is not None:
        return {**fail, "reason": err}

    detector = cv2.QRCodeDetector()
    content, points, _ = detector.detectAndDecode(img)
    if not content:
        return {**fail, "reason": "not_detected" if points is None else "decode_failed"}

    from .vision import classify_qr
    category = classify_qr(content)
    if expected_category is not None and category != expected_category:
        return {**fail, "reason": "category_mismatch",
                "content": content, "category": category}
    if expected_payload and content != expected_payload:
        return {**fail, "reason": "payload_mismatch",
                "content": content, "category": category}

    ok, rvec, tvec = cv2.solvePnP(
        object_points(pg), np.asarray(points, dtype=np.float64),
        camera_matrix(pg), distortion_coeffs(pg), flags=cv2.SOLVEPNP_ITERATIVE)
    if not ok:
        return {**fail, "reason": "solve_pnp_failed",
                "content": content, "category": category}

    rvec = rvec.ravel()
    tvec = tvec.ravel()
    return {
        "success": True,
        "reason": "ok",
        "content": content,
        "category": category,
        "rvec": rvec,
        "tvec": tvec,
        "distance_m": float(np.linalg.norm(tvec)),
        "depth_m": float(tvec[2]),
        "lateral_m": float(tvec[0]),
        "vertical_m": float(tvec[1]),
    }


def pose_error(rvec_gt, tvec_gt, rvec_est, tvec_est):
    """位置误差(m) = ‖t_est − t_gt‖；角度误差(°) = 两旋转矩阵夹角。

    口径与 B 的 `tools/generate_b_pose_dataset.py` 完全一致。
    """
    import cv2
    import numpy as np
    pos = float(np.linalg.norm(np.asarray(tvec_est, dtype=np.float64)
                               - np.asarray(tvec_gt, dtype=np.float64)))
    R_gt, _ = cv2.Rodrigues(np.asarray(rvec_gt, dtype=np.float64))
    R_est, _ = cv2.Rodrigues(np.asarray(rvec_est, dtype=np.float64))
    angle = float(np.degrees(np.arccos(np.clip(
        (np.trace(R_gt.T @ R_est) - 1) / 2, -1.0, 1.0))))
    return pos, angle


def reference_pose(guidance=None):
    """B 标称参考位姿 `(rvec_gt, tvec_gt)`，来自 `pose_guidance.reference_pose`。"""
    import numpy as np
    ref = (guidance or load_pose_guidance())["reference_pose"]
    return (np.array(ref["rvec"], dtype=np.float64),
            np.array(ref["tvec"], dtype=np.float64))


def render_geometry(guidance=None, lens_height_m=None, box_size_px=None):
    """标准地标图（正对、居中、静区 4 模块）的理想几何参数与四角点。

    与 B 的 `tools/generate_b_pose_dataset.py` 对齐：
    - 默认（`box_size_px=None`）：按镜头高 `h` 精确渲染，h 默认取
      `pose_guidance.lens_height_above_ground_m`（A04 为 0.30 m）。
      模块像素 = fx·(qr_data_side_m/21)/h（h=0.30 时约 7.254 px，非整数），
      总边长取整得 `box_side_px`，再回算有效模块像素并得亚像素角点；
    - 历史近似（传 `box_size_px`，如 7）：整数像素/模块渲染，总边长
      = (21+2·border)·box，对应 `data/qr_dataset_pose`（h≈0.311 m）旧集。

    Returns:
        dict: `mode`、`lens_height_m`、`module_px_nominal`、
        `module_px_effective`、`box_side_px`、`origin_px`、`corners`(4×2 float32，
        TL,TR,BR,BL 对应数据区四角)。
    """
    import numpy as np
    pg = guidance or load_pose_guidance()
    w_px, h_px = pg["image_width_px"], pg["image_height_px"]
    border = pg["qr_border_modules"]
    n_modules = N_DATA_MODULES + 2 * border
    if box_size_px is not None:
        box = float(box_size_px)
        side_px = int(round(n_modules * box))
        x0 = int((w_px - side_px) // 2)
        y0 = int((h_px - side_px) // 2)
        module_nominal = module_eff = box
        lens_h = None
        mode = "legacy_integer_box"
    else:
        if lens_height_m is None:
            lens_height_m = pg["lens_height_above_ground_m"]
        lens_h = float(lens_height_m)
        fx = pg["camera_matrix"]["fx"]
        module_nominal = fx * pg["qr_data_side_m"] / N_DATA_MODULES / lens_h
        side_px = int(round(module_nominal * n_modules))
        x0 = int(round((w_px - side_px) / 2.0))
        y0 = int(round((h_px - side_px) / 2.0))
        module_eff = side_px / float(n_modules)
        mode = "lens_height_subpixel"
    q = border * module_eff
    corners = np.float32([
        [x0 + q, y0 + q],
        [x0 + side_px - q, y0 + q],
        [x0 + side_px - q, y0 + side_px - q],
        [x0 + q, y0 + side_px - q],
    ])
    return {
        "mode": mode,
        "lens_height_m": lens_h,
        "module_px_nominal": float(module_nominal),
        "module_px_effective": float(module_eff),
        "box_side_px": int(side_px),
        "origin_px": [int(x0), int(y0)],
        "corners": corners,
    }


def ideal_corners(perturbation_type="none", value=0.0, guidance=None,
                  lens_height_m=None, box_size_px=None):
    """标准图（或旋转扰动 P2）下二维码数据区四角像素坐标。

    默认按镜头高渲染（A04 h=0.30 m，模块 7.254 px，亚像素角点），与 B
    `tools/generate_b_pose_dataset.py` 默认生成口径几何等价；传
    `box_size_px=7` 回退到历史整数 box 近似（h≈0.311 m 旧集）。
    用于带真值位姿集回归时逐帧重建理想位姿，不依赖 qrcode 生成图。
    """
    import cv2
    import numpy as np
    pg = guidance or load_pose_guidance()
    w_px, h_px = pg["image_width_px"], pg["image_height_px"]
    corners = render_geometry(pg, lens_height_m=lens_height_m,
                              box_size_px=box_size_px)["corners"]
    if perturbation_type == "P2":
        matrix = cv2.getRotationMatrix2D((w_px / 2, h_px / 2), float(value), 1)
        corners = cv2.transform(corners.reshape(-1, 1, 2), matrix)
    return np.asarray(corners).reshape(4, 2)


def ideal_pose(perturbation_type="none", value=0.0, guidance=None,
               lens_height_m=None, box_size_px=None):
    """逐帧理想真值位姿 `(rvec_gt, tvec_gt)`，供带真值位姿集误差评估使用。"""
    import cv2
    import numpy as np
    pg = guidance or load_pose_guidance()
    ok, rvec, tvec = cv2.solvePnP(
        object_points(pg),
        ideal_corners(perturbation_type, value, pg,
                      lens_height_m=lens_height_m, box_size_px=box_size_px),
        camera_matrix(pg), distortion_coeffs(pg), flags=cv2.SOLVEPNP_ITERATIVE)
    if not ok:
        raise RuntimeError("ideal_pose solvePnP 失败，请核对 pose_guidance 参数")
    return rvec.ravel(), tvec.ravel()


def is_pose_valid(position_m, angle_deg, guidance=None):
    """按任务书到位精度判定位姿是否有效（位置 ≤0.10 m 且 角度 ≤5°）。"""
    thr = (guidance or load_pose_guidance())["pose_error_threshold"]
    return (position_m <= thr["position_m"] + 1e-9
            and angle_deg <= thr["angle_deg"] + 1e-9)


def alignment_error(pose, target_pose=None, guidance=None):
    """将 `estimate_pose()` 结果转成供 C 视觉对准伺服使用的偏差量。

    `delta_tvec_m = t_est - t_gt` 位于下视相机坐标系，方向到车体坐标的符号映射
    由 C 按 AGV-A04-L 安装位置（`a04.cameras.front_down_camera`）处理；本函数不做车体运动学解算，也不臆断物理方向。
    """
    import numpy as np
    pg = guidance or load_pose_guidance()
    if not pose or not pose.get("success"):
        return {"valid": False, "reason": (pose or {}).get("reason", "no_pose")}
    # 默认目标用标准图 solvePnP 理想位姿，与 estimate_pose 同四角顺序/旋转约定；
    # B 的 reference_pose(rvec=0) 是标称正对深度参考，直接比对会得到 180° 翻转。
    rvec_gt, tvec_gt = target_pose if target_pose is not None else ideal_pose("none", 0.0, pg)
    pos_err, ang_err = pose_error(rvec_gt, tvec_gt, pose["rvec"], pose["tvec"])
    return {
        "valid": is_pose_valid(pos_err, ang_err, pg),
        "position_error_m": pos_err,
        "angle_error_deg": ang_err,
        "delta_tvec_m": (np.asarray(pose["tvec"], dtype=np.float64)
                         - np.asarray(tvec_gt, dtype=np.float64)).tolist(),
    }
