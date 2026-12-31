"""B 负责虚拟传感器检测边界与 AGV-A04 传感/码校验接口。

保留旧接口的导入方式：
- 虚拟激光 ``detect_obstacles`` / ``obstacle_detected`` 与 ``perturb_image`` 兼容包装不变；
- AGV-A04 新增（清单 B1–B4）：
  * 下层相机层口码标定（逐层 lift/镜头高度/俯角/斜距/FOV/景深/模块像素）；
  * 三相机分工与安装包络审计（下层相机、朝内货物相机、车头下视相机）；
  * 伸叉前目标格口码内容校验 ``verify_fork_code``（success && content == 目标码，
    并给出错码/未检测/不在扫码位/串码标志）与累计失败计数门 ``ForkContentGate``。

参数统一来自 ``data/b_sensor_spec.json:a04``，不修改 D4 冻结的 ``decode_qr`` 返回结构。
"""
import json
import math
from functools import lru_cache
from pathlib import Path

from .actuator import limit_velocity
from .image_disturbance import disturb_image

_SPEC_PATH = Path(__file__).resolve().parent.parent / "data" / "b_sensor_spec.json"
_FLAG_NAMES = ("wrong_code", "not_detected", "not_at_scan_position",
               "category_mismatch", "camera_role_mismatch")


@lru_cache(maxsize=1)
def _load_laser_params():
    """从 parameters.json 读取虚拟激光参数，文件缺失时用方案基准值。"""
    path = Path(__file__).resolve().parent.parent / "parameters.json"
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
        laser = data["virtual_laser"]
        return {
            "fov_min_deg": float(laser["fov_min_deg"]),
            "fov_max_deg": float(laser["fov_max_deg"]),
            "ray_count": int(laser["ray_count"]),
            "step_m": float(laser["step_m"]),
            "safe_distance_m": float(laser["safe_distance_m"]),
        }
    except (OSError, KeyError, ValueError, TypeError):
        return {
            "fov_min_deg": -60.0,
            "fov_max_deg": 60.0,
            "ray_count": 9,
            "step_m": 0.05,
            "safe_distance_m": 0.20,
        }


def perturb_image(image, *, seed: int, brightness: float = 1.0,
                  angle_deg: float = 0.0):
    return disturb_image(image, seed=seed, brightness=brightness, angle_deg=angle_deg)


def _position_to_world_m(position, resolution_m):
    """把格坐标元组或 Pose 统一换算为世界米坐标（格中心）。"""
    if hasattr(position, "x_m") and hasattr(position, "y_m"):
        return float(position.x_m), float(position.y_m)
    return (position[0] + 0.5) * resolution_m, (position[1] + 0.5) * resolution_m


def detect_obstacles(grid, position, heading_rad: float, range_m: float,
                     resolution_m: float, laser_params=None) -> dict:
    """扇形射线法检测，返回每条射线距离、最近距离及危险判定。

    激光视场、射线数、步长、安全阈值从 parameters.json 读取（可通过
    laser_params 覆盖），修改配置后自动生效，不再写死在代码里。

    返回字段
    --------
    rays : list[float]
        各射线探测到的障碍距离，未命中记为 range_m。
    min_dist_m : float
        最近障碍距离。
    bearing_rad : float
        最近障碍相对航向的方位角（弧度）。
    hit : bool
        是否存在任意障碍（min_dist_m < range_m）。
    danger : bool
        最近障碍是否小于安全距离（min_dist_m < safe_distance_m）。
    """
    if range_m <= 0 or resolution_m <= 0:
        raise ValueError("检测距离与分辨率必须为正")
    if not grid or not grid[0]:
        return {"rays": [], "min_dist_m": range_m, "bearing_rad": 0.0,
                "hit": False, "danger": False}

    lp = laser_params if laser_params is not None else _load_laser_params()
    rows, cols = len(grid), len(grid[0])
    x0_m, y0_m = _position_to_world_m(position, resolution_m)
    fov_min = math.radians(lp["fov_min_deg"])
    fov_max = math.radians(lp["fov_max_deg"])
    n = max(1, int(lp["ray_count"]))
    step = float(lp["step_m"])
    safe = float(lp["safe_distance_m"])
    if step <= 0:
        raise ValueError("射线步长必须为正")

    offsets = ([(fov_min + fov_max) / 2.0] if n == 1 else
               [fov_min + (fov_max - fov_min) * k / (n - 1) for k in range(n)])

    rays = []
    best_dist, best_bearing = range_m, 0.0
    for offset in offsets:
        theta = heading_rad + offset
        dx, dy = math.cos(theta), math.sin(theta)
        dist = range_m
        s = step
        while s <= range_m + 1e-9:
            gx = int((x0_m + s * dx) / resolution_m)
            gy = int((y0_m + s * dy) / resolution_m)
            if gx < 0 or gy < 0 or gx >= cols or gy >= rows:
                break  # 射线穿出地图，该方向结束
            if grid[gy][gx] == 1:
                dist = s
                break
            s += step
        rays.append(dist)
        if dist < best_dist:
            best_dist, best_bearing = dist, offset

    return {
        "rays": rays,
        "min_dist_m": best_dist,
        "bearing_rad": best_bearing,
        "hit": best_dist < range_m,
        "danger": best_dist < safe,
    }


def obstacle_detected(grid, position, heading_rad: float, range_m: float,
                      resolution_m: float, laser_params=None) -> bool:
    """兼容旧接口：检测范围内存在任意障碍则返回 True。

    坐标约定：position 可为格坐标 (x, y) 或带 x_m/y_m 的 Pose，
    两者先统一换算为世界米坐标（格中心）再采样，结果一致。
    """
    return detect_obstacles(grid, position, heading_rad, range_m,
                            resolution_m, laser_params)["hit"]


# =============================================================================
# AGV-A04 传感与码校验（B1–B4）
# =============================================================================
def load_sensor_spec(spec_file=None) -> dict:
    """读取 ``data/b_sensor_spec.json``（含 pose_guidance 与 a04 两段）。"""
    path = Path(spec_file) if spec_file else _SPEC_PATH
    return json.loads(path.read_text(encoding="utf-8-sig"))


@lru_cache(maxsize=1)
def sensor_spec() -> dict:
    """默认路径规格的缓存版本。"""
    return load_sensor_spec()


def a04_spec(spec=None) -> dict:
    """取 A04 规格段；``spec`` 可为完整规格或已取出的 a04 段。"""
    data = spec if spec is not None else sensor_spec()
    return data["a04"] if "a04" in data else data


# ---- 纯数学 3D→像素投影（无 opencv 依赖，供标定/数据集/测试共用）-----------
def _dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _sub(a, b):
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def _norm(v):
    n = math.sqrt(_dot(v, v))
    if n <= 1e-12:
        raise ValueError("零向量无法归一化")
    return (v[0] / n, v[1] / n, v[2] / n)


def _cross(a, b):
    return (a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0])


def project_point(point_mm, lens_mm, forward, up, matrix) -> tuple:
    """把车体坐标点投影到像素 ``(u, v, depth_mm)``；在相机后方返回 ``(None, None, depth)``。"""
    fwd = _norm(tuple(float(x) for x in forward))
    right = _norm(_cross(fwd, tuple(float(x) for x in up)))
    true_up = _cross(right, fwd)
    d = _sub(tuple(float(x) for x in point_mm), tuple(float(x) for x in lens_mm))
    depth = _dot(d, fwd)
    if depth <= 1e-9:
        return None, None, depth
    u = float(matrix["cx"]) + float(matrix["fx"]) * _dot(d, right) / depth
    v = float(matrix["cy"]) - float(matrix["fy"]) * _dot(d, true_up) / depth
    return u, v, depth


def depth_of_field_m(focus_mm: float, focal_mm: float, f_number: float,
                     coc_mm: float) -> dict:
    """薄透镜景深估算（mm 入、m 出），仅作设计标称依据，非实测 MTF。"""
    if min(focus_mm, focal_mm, f_number, coc_mm) <= 0:
        raise ValueError("景深参数必须为正")
    hyper = focal_mm * focal_mm / (f_number * coc_mm) + focal_mm
    near = focus_mm * (hyper - focal_mm) / (hyper + focus_mm - 2.0 * focal_mm)
    far = (focus_mm * (hyper - focal_mm) / (hyper - focus_mm)
           if focus_mm < hyper else math.inf)
    return {"near_m": round(near / 1000.0, 4),
            "far_m": round(far / 1000.0, 4) if math.isfinite(far) else math.inf,
            "hyperfocal_mm": round(hyper, 2)}


# ---- B1 下层相机层口码标定 ---------------------------------------------------
def layer_scan_geometry(layer: str, spec=None) -> dict:
    """按清单 §0.3/B1 计算某层扫码位的相机几何（不读取表内预计算值）。

    lift_scan = H + 20 − 490 = H − 470 mm；镜头 y = 486 + lift = H + 16 mm；
    层口码中心 H、前距 270 mm，因此下俯 atan(16/270)≈3.39°、斜距≈270.47 mm。
    """
    a04 = a04_spec(spec)
    base = a04["baseline"]
    cam = a04["cameras"]["lower_layer_camera"]
    key = str(layer).upper()
    if key not in base["layer_height_mm"]:
        raise ValueError(f"未知层位 {layer}，应为 {base['layers']}")
    H = float(base["layer_height_mm"][key])
    lift_scan = H + float(base["drop_clearance_mm"]) - float(base["tote_bottom_initial_mm"])
    lens_x, lens_y0, lens_z = (float(v) for v in cam["lens_initial_mm"])
    lens_y = lens_y0 + lift_scan
    code_x = float(a04["code_placement"]["RACK-"].get(
        "center_x_mm", 480.0))
    horizontal = code_x - lens_x
    vertical = lens_y - H
    slant_mm = math.hypot(horizontal, vertical)
    pitch_down = math.degrees(math.atan2(vertical, horizontal))
    qr = cam["qr"]
    module_px = float(cam["camera_matrix"]["fx"]) * (float(qr["data_side_mm"]) / 21.0) / slant_mm
    matrix = cam["camera_matrix"]
    corners_mm = layer_code_corners_mm(key, a04)
    corners_px = [project_point(p, (lens_x, lens_y, lens_z), (1.0, 0.0, 0.0),
                                (0.0, 1.0, 0.0), matrix)[:2]
                  for p in corners_mm["corners_mm"]]
    width_px, height_px = cam["resolution_px"]
    in_fov = all(u is not None and 0.0 <= u < width_px and 0.0 <= v < height_px
                 for u, v in corners_px)
    wd = [float(v) * 1000.0 for v in cam["working_distance_m"]]
    dof = cam["dof_m"]
    return {
        "layer": key,
        "layer_height_mm": H,
        "lift_scan_mm": round(lift_scan, 3),
        "lift_release_mm": round(lift_scan - float(base["drop_clearance_mm"]), 3),
        "lens_y_mm": round(lens_y, 3),
        "lens_mm": [lens_x, round(lens_y, 3), lens_z],
        "code_center_mm": [code_x, H, lens_z],
        "vertical_offset_mm": round(vertical, 3),
        "horizontal_mm": round(horizontal, 3),
        "slant_distance_mm": round(slant_mm, 3),
        "pitch_down_deg": round(pitch_down, 4),
        "within_working_distance": bool(wd[0] <= slant_mm <= wd[1]),
        "within_depth_of_field": bool(dof["near_m"] * 1000.0 <= slant_mm <= dof["far_m"] * 1000.0),
        "module_px": round(module_px, 3),
        "module_px_ok": bool(module_px >= float(qr["min_module_px"])),
        "in_fov": bool(in_fov),
        "code_corners_px": [[round(u, 2), round(v, 2)] if u is not None else None
                            for u, v in corners_px],
    }


def lower_camera_calibration(spec=None) -> dict:
    """B1 交付：下层相机标定参数 + L1–L6 逐层扫码位几何表。"""
    a04 = a04_spec(spec)
    cam = a04["cameras"]["lower_layer_camera"]
    layers = {name: layer_scan_geometry(name, a04) for name in a04["baseline"]["layers"]}
    return {
        "camera": "lower_layer_camera",
        "camera_id": cam["id"],
        "camera_matrix": dict(cam["camera_matrix"]),
        "resolution_px": list(cam["resolution_px"]),
        "hfov_deg": cam["hfov_deg"],
        "vfov_deg": cam["vfov_deg"],
        "lens_model": dict(cam["lens_model"]),
        "working_distance_m": list(cam["working_distance_m"]),
        "dof_m": dict(cam["dof_m"]),
        "nominal_pitch_down_deg": cam["nominal_pitch_down_deg"],
        "nominal_slant_distance_mm": cam["nominal_slant_distance_mm"],
        "coverage_at_scan_mm": dict(cam["coverage_at_scan_mm"]),
        "qr": dict(cam["qr"]),
        "layers": layers,
    }


def layer_code_corners_mm(layer: str, spec=None) -> dict:
    """层口码平面（竖直、法向 −X）四角车体坐标 TL,TR,BR,BL（mm）。"""
    a04 = a04_spec(spec)
    key = str(layer).upper()
    base = a04["baseline"]
    if key not in base["layer_height_mm"]:
        raise ValueError(f"未知层位 {layer}")
    cam = a04["cameras"]["lower_layer_camera"]
    H = float(base["layer_height_mm"][key])
    center = [480.0, H, float(cam["lens_initial_mm"][2])]
    total = float(cam["qr"]["total_side_mm"])
    half = total / 2.0
    # 面向 +X 方向观察：右 = +Z，上 = +Y
    right, up = (0.0, 0.0, 1.0), (0.0, 1.0, 0.0)
    corners = [
        [center[0], center[1] + half, center[2] - half],  # TL
        [center[0], center[1] + half, center[2] + half],  # TR
        [center[0], center[1] - half, center[2] + half],  # BR
        [center[0], center[1] - half, center[2] - half],  # BL
    ]
    return {"layer": key, "center_mm": center, "right": right, "up": up,
            "total_side_mm": total, "corners_mm": corners}


def cargo_code_corners_mm(spec=None) -> dict:
    """料箱后向货物码（竖直、法向 −X，朝二级叉载货相机）四角车体坐标 TL,TR,BR,BL（mm）。

    A Rev.2：码面在料箱后壁 x=−68，相机在镜头 (−263,537,0) 沿 +X 正对；坐标为叉 0 时
    车体系，随叉平移时整体 +fork_x。四角按相机 forward/up 生成，投影后不镜像。
    """
    a04 = a04_spec(spec)
    cam = a04["cameras"]["inward_cargo_camera"]
    lens = [float(v) for v in cam["lens_mm"]]
    center = [float(v) for v in cam["target_face_center_mm"]]
    total = float(cam["qr"]["total_side_mm"])
    half = total / 2.0
    forward = _norm(_sub(center, lens))
    up_hint = tuple(float(v) for v in cam.get("face_up", (0.0, 1.0, 0.0)))
    right = _norm(_cross(forward, up_hint))
    true_up = _cross(right, forward)
    c = tuple(center)

    def _pt(su, sr):
        return [c[i] + true_up[i] * half * su + right[i] * half * sr
                for i in range(3)]

    corners = [_pt(1.0, -1.0), _pt(1.0, 1.0), _pt(-1.0, 1.0), _pt(-1.0, -1.0)]
    return {"center_mm": center, "right": list(right), "up": list(true_up),
            "forward": list(forward), "total_side_mm": total,
            "corners_mm": corners}


def cargo_camera_geometry(spec=None) -> dict:
    """B2① 载货相机几何（A Rev.2）：装在二级叉 (−263,537,0)，+X 正对料箱后向码面 195 mm。"""
    a04 = a04_spec(spec)
    cam = a04["cameras"]["inward_cargo_camera"]
    lens = [float(v) for v in cam["lens_mm"]]
    center = [float(v) for v in cam["target_face_center_mm"]]
    forward = _norm(_sub(center, lens))
    right = _norm(_cross(forward, (0.0, 1.0, 0.0)))
    true_up = _cross(right, forward)
    dx, dy, dz = center[0] - lens[0], center[1] - lens[1], center[2] - lens[2]
    distance = math.sqrt(dx * dx + dy * dy + dz * dz)
    yaw = math.degrees(math.atan2(abs(dz), abs(dx)))
    pitch = math.degrees(math.atan2(abs(dy), math.hypot(dx, dz)))
    matrix = cam["camera_matrix"]
    corners_mm = cargo_code_corners_mm(a04)
    corners_px = [project_point(p, lens, forward, (0.0, 1.0, 0.0), matrix)[:2]
                  for p in corners_mm["corners_mm"]]
    width_px, height_px = cam["resolution_px"]
    in_fov = all(u is not None and 0.0 <= u < width_px and 0.0 <= v < height_px
                 for u, v in corners_px)
    qr = cam["qr"]
    module_px = float(matrix["fx"]) * (float(qr["data_side_mm"]) / 21.0) / distance
    vw = cam["visible_when"]
    fork_range = [float(v) for v in vw.get("fork_x_mm_range", [0.0, 0.0])]
    shelf_front = float(a04["baseline"].get("docking_face_distance_mm", 500.0))
    lens_x_full = lens[0] + fork_range[1]
    half_v_mm = distance * float(matrix["cy"]) / float(matrix["fy"])
    return {
        "camera": "inward_cargo_camera",
        "lens_mm": lens,
        "target_center_mm": center,
        "forward": [round(v, 6) for v in forward],
        "right": [round(v, 6) for v in right],
        "true_up": [round(v, 6) for v in true_up],
        "distance_mm": round(distance, 3),
        "yaw_inward_deg": round(yaw, 3),
        "pitch_down_deg": round(pitch, 3),
        "coverage_mm": {
            "horizontal": round(2.0 * distance * math.tan(math.radians(float(cam["hfov_deg"]) / 2.0)), 1),
            "vertical": round(2.0 * distance * float(matrix["cy"]) / float(matrix["fx"]), 1),
        },
        "visible_y_mm": [round(center[1] - half_v_mm, 1), round(center[1] + half_v_mm, 1)],
        "module_px_frontal": round(module_px, 3),
        "module_px_foreshortened": round(module_px * math.cos(math.radians(yaw)), 3),
        "in_fov": bool(in_fov),
        "code_corners_px": [[round(u, 2), round(v, 2)] if u is not None else None
                            for u, v in corners_px],
        "visible_fork_x_mm_range": fork_range,
        "tote_on_fork_required": bool(vw.get("tote_on_fork", True)),
        "lens_x_at_fork_full_mm": round(lens_x_full, 1),
        "shelf_clearance_mm": {
            "nominal": round(shelf_front - lens_x_full, 1),
            "overshoot_75": round(shelf_front - lens_x_full - 75.0, 1),
        },
    }


def down_camera_geometry(spec=None) -> dict:
    """B2② 车头下视相机几何（A Rev.2）：镜头 (338,300,0)、h=0.30 m、俯角 90°、地面覆盖与足迹。"""
    a04 = a04_spec(spec)
    cam = a04["cameras"]["front_down_camera"]
    h_m = float(cam["lens_height_above_ground_m"])
    fx = float(cam["camera_matrix"]["fx"])
    fy = float(cam["camera_matrix"]["fy"])
    half_fore = h_m * float(cam["camera_matrix"]["cy"]) / fy
    half_lat = h_m * float(cam["camera_matrix"]["cx"]) / fx
    lens = [float(v) for v in cam["lens_mm"]]
    qr = cam["qr"]
    module_px = fx * (float(qr["data_side_mm"]) / 21.0) / (h_m * 1000.0)
    qr_total_px = float(qr["total_side_mm"]) * fx / (h_m * 1000.0)
    return {
        "camera": "front_down_camera",
        "lens_mm": lens,
        "lens_height_m": h_m,
        "pitch_down_deg": float(cam["pitch_down_deg"]),
        "hfov_deg": cam["hfov_deg"],
        "vfov_deg": cam["vfov_deg"],
        "ground_cover_m": {"across": round(2.0 * half_lat, 4),
                           "fore_aft": round(2.0 * half_fore, 4)},
        "ground_footprint_mm": {
            "fore_aft": [round(lens[0] - half_fore * 1000.0, 2),
                          round(lens[0] + half_fore * 1000.0, 2)],
            "lateral": [round(lens[2] - half_lat * 1000.0, 2),
                         round(lens[2] + half_lat * 1000.0, 2)],
        },
        "max_corner_slant_m": round(math.sqrt(h_m * h_m + half_fore ** 2 + half_lat ** 2), 4),
        "qr_module_px_at_center": round(module_px, 3),
        "qr_total_px_at_center": round(qr_total_px, 1),
        "qr_fits_fov": bool(qr_total_px < min(640.0, 480.0)),
        "working_distance_m": list(cam["working_distance_m"]),
    }


# ---- B2/B3 相机分工与安装包络审计 -------------------------------------------
def a04_camera_roles(spec=None) -> dict:
    """A04 三相机分工：相机 → 允许类别（top_camera 预留，无读码任务）。"""
    a04 = a04_spec(spec)
    return {name: list(cam["allowed_categories"])
            for name, cam in a04["cameras"].items()}


def camera_for_payload(content, spec=None):
    """按码内容前缀返回应读该码的相机名；未知码或预留相机返回 None。"""
    from .vision import classify_qr

    category = classify_qr(content)
    for name, allowed in a04_camera_roles(spec).items():
        if category in allowed:
            return name
    return None


def _clearance_to_box(point, box) -> float:
    """点到轴对齐盒的欧氏距离（盒内为 0）。"""
    sq = 0.0
    for val, (lo, hi) in zip(point, box):
        if val < lo:
            sq += (lo - val) ** 2
        elif val > hi:
            sq += (val - hi) ** 2
    return math.sqrt(sq)


def a04_camera_envelope_audit(spec=None) -> dict:
    """B2 验收：相机安装包络审计（A Rev.2 口径）。

    - ``envelope_role == "on_fork_stage2"``（载货相机）：装在二级叉随叉运动，属于运动包络
      本体，不做“包络外净距”判定；改为校核收拢位在收拢外廓内、全伸位镜头到层板前缘
      在名义/前冲 75 mm 工况下不碰（>0）。
    - 其余（下层/顶部在托台系、下视在车架固定）：镜头须在运动包络外且净距 ≥
      ``min_clearance_mm``，并在收拢外廓内。
    """
    a04 = a04_spec(spec)
    env = a04["camera_envelope"]
    swept = env["swept_volume_mm"]
    stowed = env["stowed_envelope_mm"]
    min_clearance = float(env["min_clearance_mm"])
    swept_box = [tuple(swept[k]) for k in ("x", "y", "z")]
    stowed_box = [tuple(stowed[k]) for k in ("x", "y", "z")]
    checks = {}
    for name, cam in a04["cameras"].items():
        lens = cam.get("lens_mm") or cam.get("lens_initial_mm")
        lens = tuple(float(v) for v in lens)
        inside_stowed = all(lo - 1e-9 <= v <= hi + 1e-9
                            for v, (lo, hi) in zip(lens, stowed_box))
        role = cam.get("envelope_role", "outside_swept")
        if role == "on_fork_stage2":
            fork_hi = float(cam["visible_when"]["fork_x_mm_range"][1])
            full_x = lens[0] + fork_hi
            shelf_front = float(a04["baseline"].get("docking_face_distance_mm", 500.0))
            nominal_clr = shelf_front - full_x
            overshoot_clr = nominal_clr - 75.0
            checks[name] = {
                "lens_mm": list(lens),
                "envelope_role": role,
                "part_of_swept_body": True,
                "outside_swept_volume": False,
                "clearance_to_fork_tote_swept_mm": 0.0,
                "clearance_ok": bool(nominal_clr >= min_clearance),
                "within_stowed_envelope": bool(inside_stowed),
                "full_extension_lens_x_mm": round(full_x, 1),
                "shelf_front_clearance_mm": {"nominal": round(nominal_clr, 1),
                                             "overshoot_75": round(overshoot_clr, 1)},
                "shelf_clearance_ok": bool(overshoot_clr > 0.0),
                "ok": bool(inside_stowed and nominal_clr >= min_clearance
                           and overshoot_clr > 0.0),
            }
            continue
        clearance = _clearance_to_box(lens, swept_box)
        checks[name] = {
            "lens_mm": list(lens),
            "envelope_role": role,
            "part_of_swept_body": False,
            "clearance_to_fork_tote_swept_mm": round(clearance, 2),
            "outside_swept_volume": bool(clearance > 0.0),
            "clearance_ok": bool(clearance >= min_clearance),
            "within_stowed_envelope": bool(inside_stowed),
            "ok": bool(clearance >= min_clearance and inside_stowed),
        }
    return {
        "min_clearance_mm": min_clearance,
        "swept_volume_mm": {k: list(swept[k]) for k in ("x", "y", "z")},
        "stowed_envelope_mm": {k: list(stowed[k]) for k in ("x", "y", "z")},
        "cameras": checks,
        "all_ok": all(item["ok"] for item in checks.values()),
    }


# ---- B4 伸叉前目标格口码内容校验 ---------------------------------------------
def _default_decode(image):
    try:
        from .vision import decode_qr
        return decode_qr(image)
    except Exception:  # noqa: BLE001 - 解码器异常统一映射为可重试失败
        return {"success": False, "content": None, "reason": "image_unavailable"}


def _classify(content):
    from .vision import classify_qr
    return classify_qr(content)


def _new_check_result(expected_code, expected_category, camera) -> dict:
    return {
        "ok": False, "reason": None,
        "expected_code": expected_code, "expected_category": expected_category,
        "camera": camera,
        "qr_success": False, "decoded": False,
        "content": None, "category": None,
        "wrong_code": False, "not_detected": False,
        "not_at_scan_position": False, "category_mismatch": False,
        "camera_role_mismatch": False,
    }


def _finalize(res: dict) -> dict:
    res["flags"] = {k: bool(res[k]) for k in _FLAG_NAMES}
    return res


def verify_code(image, expected_code, *, expected_category="shelf",
                camera="lower_layer_camera", spec=None, decode_fn=None) -> dict:
    """核对单帧码：``success && content == expected_code && category == expected_category``。

    返回字段：
    - ``ok`` / ``reason``：是否放行及原因码（ok / wrong_code / not_detected /
      decode_failed / category_mismatch / camera_role_mismatch / empty_expected …）；
    - ``wrong_code``（错码）、``not_detected``（未检测/无法解码）、
      ``category_mismatch``（串码）、``camera_role_mismatch``（相机分工不符）；
    - ``flags``：上述布尔标志汇总字典；``content`` / ``category`` / ``qr_success``。
    """
    a04 = a04_spec(spec)
    cameras = a04["cameras"]
    res = _new_check_result(expected_code, expected_category, camera)
    if camera not in cameras or not cameras[camera].get("allowed_categories"):
        res["reason"] = "unknown_camera" if camera not in cameras else "camera_role_mismatch"
        if camera in cameras:
            res["camera_role_mismatch"] = True
        return _finalize(res)
    allowed = cameras[camera]["allowed_categories"]
    if expected_category is not None and expected_category not in allowed:
        res["camera_role_mismatch"] = True
        res["reason"] = "camera_role_mismatch"
        return _finalize(res)
    if not isinstance(expected_code, str) or not expected_code:
        res["reason"] = "empty_expected"
        return _finalize(res)
    decoded = (decode_fn or _default_decode)(image)
    if not isinstance(decoded, dict):
        decoded = {"success": False, "content": None, "reason": "image_unavailable"}
    res["qr_success"] = bool(decoded.get("success"))
    if not res["qr_success"]:
        res["not_detected"] = True
        res["reason"] = str(decoded.get("reason") or "not_detected")
        return _finalize(res)
    content = decoded.get("content")
    res["decoded"] = True
    res["content"] = content
    category = _classify(content)
    res["category"] = category
    if expected_category is not None and category != expected_category:
        res["category_mismatch"] = True
        res["wrong_code"] = bool(content != expected_code)
        res["reason"] = "category_mismatch"
        return _finalize(res)
    if content != expected_code:
        res["wrong_code"] = True
        res["reason"] = "wrong_code"
        return _finalize(res)
    res["ok"] = True
    res["reason"] = "ok"
    return _finalize(res)


def verify_fork_code(image, expected_code, *, expected_category="shelf",
                     camera="lower_layer_camera", layer=None, lift_mm=None,
                     at_scan_position=None, spec=None, decode_fn=None) -> dict:
    """B4 伸叉前内容校验：先校验「在扫码位」，再校验目标格口码内容。

    - 给出 ``layer`` 与 ``lift_mm`` 时按 ``lift = H − 470`` 判定扫码位（容差 ±5 mm）；
    - 或显式传 ``at_scan_position``；
    - 不在扫码位直接返回 ``not_at_scan_position=True``、``ok=False``，禁止伸叉；
    - 通过后才解码并核对 ``success && content == expected_code`` 与类别（默认 shelf，
      即层口货架码 RACK-*）；错码、未检测、串码均 ``ok=False``，对应标志置位。
    """
    a04 = a04_spec(spec)
    fc = a04["fork_content_check"]
    res = _new_check_result(expected_code, expected_category, camera)
    res.update({"in_scan_position": None, "position_checked": False,
                "required_lift_mm": None, "lift_mm": None})
    if layer is not None and lift_mm is not None:
        geom = layer_scan_geometry(layer, a04)
        required = geom["lift_scan_mm"]
        tol = float(fc["scan_position_tolerance_mm"])
        in_pos = abs(float(lift_mm) - required) <= tol
        res.update({"position_checked": True, "in_scan_position": bool(in_pos),
                    "required_lift_mm": required, "lift_mm": float(lift_mm)})
    elif at_scan_position is not None:
        in_pos = bool(at_scan_position)
        res.update({"position_checked": True, "in_scan_position": in_pos,
                    "lift_mm": None if lift_mm is None else float(lift_mm)})
    else:
        in_pos = True  # 未给出位置信息时不阻断内容校验，但 position_checked=False
    if not in_pos:
        res["not_at_scan_position"] = True
        res["reason"] = "not_at_scan_position"
        return _finalize(res)
    checked = verify_code(image, expected_code, expected_category=expected_category,
                          camera=camera, spec=a04, decode_fn=decode_fn)
    for key in ("ok", "reason", "expected_code", "expected_category", "camera",
                "qr_success", "decoded", "content", "category",
                "wrong_code", "not_detected", "category_mismatch",
                "camera_role_mismatch"):
        res[key] = checked[key]
    return _finalize(res)


def verify_layer_code(image, expected_code, *, layer=None, lift_mm=None,
                      at_scan_position=None, spec=None, decode_fn=None) -> dict:
    """下层相机读层口货架码 RACK-*（默认类别 shelf）的便捷封装。"""
    return verify_fork_code(image, expected_code, expected_category="shelf",
                            camera="lower_layer_camera", layer=layer, lift_mm=lift_mm,
                            at_scan_position=at_scan_position, spec=spec,
                            decode_fn=decode_fn)


def verify_cargo_identity(image, expected_code, *, fork_x_mm=0.0, tote_on_fork=True,
                          spec=None, decode_fn=None) -> dict:
    """载货相机读货物码 AGV-BIN-*（cargo）。

    A Rev.2：相机装在二级叉随叉平移，料箱在叉上时任意叉位 0..670 镜头到料箱后向码面
    恒 195 mm；料箱落箱留在层板（``tote_on_fork=False``）或叉位越界时不在视场。
    """
    a04 = a04_spec(spec)
    cam = a04["cameras"]["inward_cargo_camera"]
    vw = cam["visible_when"]
    tol = float(vw.get("fork_tolerance_mm", 2.0))
    lo, hi = (float(v) for v in vw.get("fork_x_mm_range", [0.0, 0.0]))
    in_range = (lo - tol) <= float(fork_x_mm) <= (hi + tol)
    on_fork = bool(tote_on_fork) if vw.get("tote_on_fork", True) else True
    res = verify_code(image, expected_code, expected_category="cargo",
                      camera="inward_cargo_camera", spec=a04, decode_fn=decode_fn)
    if not (in_range and on_fork):
        res.update({"ok": False, "reason": "cargo_not_in_view",
                    "cargo_in_view": False, "fork_x_mm": float(fork_x_mm),
                    "tote_on_fork": bool(tote_on_fork)})
        res["flags"] = {k: bool(res.get(k, False)) for k in _FLAG_NAMES}
        return res
    res.update({"cargo_in_view": True, "fork_x_mm": float(fork_x_mm),
                "tote_on_fork": bool(tote_on_fork)})
    return res


def verify_landmark_code(image, expected_code=None, *, spec=None,
                         decode_fn=None) -> dict:
    """车头下视相机读地面地标码 LMK-*（landmark）；未给目标码时只要求读到合法地标码。"""
    a04 = a04_spec(spec)
    if expected_code is not None:
        return verify_code(image, expected_code, expected_category="landmark",
                           camera="front_down_camera", spec=a04, decode_fn=decode_fn)
    res = _new_check_result(None, "landmark", "front_down_camera")
    decoded = (decode_fn or _default_decode)(image)
    if not isinstance(decoded, dict):
        decoded = {"success": False, "content": None, "reason": "image_unavailable"}
    res["qr_success"] = bool(decoded.get("success"))
    if not res["qr_success"]:
        res["not_detected"] = True
        res["reason"] = str(decoded.get("reason") or "not_detected")
        return _finalize(res)
    res["decoded"] = True
    res["content"] = decoded.get("content")
    res["category"] = _classify(res["content"])
    if res["category"] != "landmark":
        res["category_mismatch"] = True
        res["reason"] = "category_mismatch"
        return _finalize(res)
    res["ok"] = True
    res["reason"] = "ok"
    return _finalize(res)


class ForkContentGate:
    """B4 伸叉前校验门 + 失败计数：连续失败达到 ``max_failures`` 要求 SAFE_STOP。

    ``evaluate`` 返回 ``allow_fork``（仅在内容校验通过时为 True）与
    ``safe_stop_required``（累计失败 ≥3）；成功后失败计数清零。
    对接顺序：C 先 RAISE 到扫码位 → 调 ``evaluate(image, layer=..., lift_mm=...)`` →
    ``allow_fork`` 为 True 才允许 FORK；为 False 计一次失败，累计 3 次进 SAFE_STOP。
    """

    def __init__(self, expected_code, *, expected_category="shelf",
                 camera="lower_layer_camera", max_failures=None, spec=None):
        a04 = a04_spec(spec)
        self.a04 = a04
        self.expected_code = expected_code
        self.expected_category = expected_category
        self.camera = camera
        self.max_failures = int(max_failures if max_failures is not None
                                else a04["fork_content_check"]["max_failures"])
        self.failures = 0
        self.last_result = None

    def evaluate(self, image, *, layer=None, lift_mm=None,
                 at_scan_position=None, decode_fn=None) -> dict:
        res = verify_fork_code(
            image, self.expected_code, expected_category=self.expected_category,
            camera=self.camera, layer=layer, lift_mm=lift_mm,
            at_scan_position=at_scan_position, spec=self.a04, decode_fn=decode_fn)
        if res["ok"]:
            self.failures = 0
        else:
            self.failures += 1
        res["allow_fork"] = bool(res["ok"])
        res["failures"] = self.failures
        res["max_failures"] = self.max_failures
        res["safe_stop_required"] = bool(self.failures >= self.max_failures)
        self.last_result = res
        return res

    def reset(self) -> None:
        self.failures = 0
        self.last_result = None
