# -*- coding: utf-8 -*-
"""AGV-A03-R2 相机标称参数：锁死2个相机模块（腕部+车头下视），LiDAR不计入。

输出为设计标称基线：内参由名义FOV和分辨率按理想针孔计算，畸变系数取零基线，
不是棋盘格实测标定结果。最终以实物镜头/模组标定为准。
"""
from __future__ import annotations
import json
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def fov_to_intrinsics(width: int, height: int, hfov_deg: float) -> dict:
    fx = (width / 2.0) / math.tan(math.radians(hfov_deg / 2.0))
    fy = fx
    vfov = 2.0 * math.degrees(math.atan((height / 2.0) / fy))
    dfov = 2.0 * math.degrees(math.atan(math.hypot(width / 2.0, height / 2.0) / fy))
    return {
        "fx_px": round(fx, 4),
        "fy_px": round(fy, 4),
        "cx_px": width / 2.0,
        "cy_px": height / 2.0,
        "vfov_deg": round(vfov, 4),
        "dfov_deg": round(dfov, 4),
    }


def nadir_geometry(height_m: float, hfov_deg: float, vfov_deg: float) -> dict:
    z_span = 2.0 * height_m * math.tan(math.radians(hfov_deg / 2.0))
    x_span = 2.0 * height_m * math.tan(math.radians(vfov_deg / 2.0))
    corner = math.sqrt(height_m ** 2 + (z_span / 2.0) ** 2 + (x_span / 2.0) ** 2)
    return {
        "lens_height_m": round(height_m, 3),
        "center_working_distance_m": round(height_m, 4),
        "ground_footprint_lateral_z_m": round(z_span, 4),
        "ground_footprint_forward_x_m": round(x_span, 4),
        "far_corner_slant_range_m": round(corner, 4),
    }


def forward_tilt_geometry(height_m: float, hfov_deg: float, vfov_deg: float, tilt_deg: float) -> dict:
    """Optical axis tilted from straight-down toward robot +X; worst case = forward/lateral corner."""
    beta = math.radians(tilt_deg)
    a = math.tan(math.radians(hfov_deg / 2.0))
    b = math.tan(math.radians(vfov_deg / 2.0))
    # Unit ray to the forward-most/lateral-most corner, world x forward, y up, z lateral.
    nx, nz = math.sin(beta), 0.0
    ny = -math.cos(beta)
    # camera-down direction in the vertical plane
    dx, dy = -math.cos(beta), -math.sin(beta)
    rx, ry, rz = nx + (-b) * dx, ny + (-b) * dy, (-b) * 0.0
    rx, ry, rz = rx, ry, a  # lateral corner
    norm = math.sqrt(rx * rx + ry * ry + rz * rz)
    down_cos = abs(ry) / norm
    ray_len = height_m / down_cos
    center_shift = height_m * math.tan(beta)
    center_slant = height_m / math.cos(beta)
    return {
        "lens_height_m": round(height_m, 3),
        "forward_tilt_from_vertical_down_deg": tilt_deg,
        "ground_center_forward_shift_x_m": round(center_shift, 4),
        "center_slant_range_m": round(center_slant, 4),
        "far_corner_slant_range_m": round(ray_len, 4),
        "worst_corner_angle_from_vertical_down_deg": round(math.degrees(math.acos(down_cos)), 3),
    }


WRIST_HFOV = 80.0
DOWN_HFOV = 70.0
WRIST_IN = fov_to_intrinsics(640, 480, WRIST_HFOV)
DOWN_IN = fov_to_intrinsics(640, 480, DOWN_HFOV)
WRIST_VFOV = WRIST_IN["vfov_deg"]
DOWN_VFOV = DOWN_IN["vfov_deg"]

# R2主模型：腕部相机头沿用A03-R光学件，安装到R2概念高位姿态。
# 用户确认臂整体后移90mm：腕轴(305,2250,0) mm，主镜头按+Z侧z=+48 mm -> 镜头(462,2105,48) mm；光轴+X。
WRIST_AXIS_REF = [305.0, 2250.0, 0.0]
WRIST_OFFSET = [157.0, -145.0, 48.0]
WRIST_LENS_REF = [round(a + b, 4) for a, b in zip(WRIST_AXIS_REF, WRIST_OFFSET)]

DOWN_H_NOMINAL = 0.32
DOWN_H_RANGE = [0.30, 0.35]

data = {
    "schema_version": "A03R2-CAMERA-NOMINAL-2026.12.29",
    "project": "项目B 视觉引导AGV抓取/投递机器人",
    "variant": "AGV-A03-R2",
    "owner": "成员A｜结构与机构",
    "status": "design_nominal_baseline_not_measured",
    "status_cn": "设计标称基线，不是实测标定；拿到真实模组后需棋盘格标定并更新",
    "measured": False,
    "counts": {
        "camera_modules": 2,
        "lidar_modules": 1,
        "lidar_is_camera": False,
        "counting_rule": "按独立相机模块计数（相机总数=2）；一个相机模块内部可含双目/IR光学件；LiDAR雷达不计入摄像头。",
    },
    "conventions": {
        "world_units": "m（另注明mm的除外）",
        "robot_frame": {"x": "车头前向", "y": "竖直向上，地面 y=0", "z": "车体横向，z=0为居中对称面"},
        "image_frame": "u向右、v向下；内参像素单位；相机光轴为相机系+z",
        "angle": "俯角相对水平面；下视相机另给相对竖直向下的前倾角，避免90°/0°歧义",
        "lens_reference": "以主成像镜头光学中心为准；腕部双目取 z=+48 mm 侧镜头，中央IR不作为主成像相机",
        "working_distance_team_range_m": [0.15, 0.50],
        "intrinsics_method": "按名义分辨率640×480、正方形像素、名义HFOV用理想针孔模型计算；主点取图像中心",
        "distortion_method": "设计零基线（理想针孔），不是实测畸变；实物标定前不得当作真值",
    },
    "cameras": {
        "wrist_camera": {
            "id": "WristCameraHead",
            "display_name": "腕部相机头",
            "module_count": 1,
            "role": "随臂读取货物标签 AGV-BIN- 与货架标签 RACK-",
            "mounting": {
                "attached_to": "WristCameraHead（腕部相机头）",
                "follows_arm": True,
                "world_fixed": False,
                "reference_pose": "AGV-A03-R2主模型概念姿态（臂整体后移90mm）：腕部工具朝下，夹爪中心x=355mm位于货箱上方",
                "reference_wrist_axis_world_mm": WRIST_AXIS_REF,
                "primary_lens_offset_from_wrist_axis_tool_down_mm": WRIST_OFFSET,
                "reference_primary_lens_world_mm": WRIST_LENS_REF,
                "reference_primary_lens_height_m": round(WRIST_LENS_REF[1] / 1000.0, 4),
                "primary_lens_side": "z=+48 mm侧（双目中的一侧）",
                "height_when_operating": "随肩/肘/腕与回转台变化；2.105 m只是展开高位基准，不是恒定安装高度",
            },
            "optical_axis": {
                "reference_world_vector_xyz": [1.0, 0.0, 0.0],
                "reference_pitch_down_from_horizontal_deg": 0.0,
                "note": "工具朝下基准姿态下名义水平朝前(+X)；腕关节转动时随动，不固定下俯。",
            },
            "resolution_px": [640, 480],
            "aspect_ratio": "4:3",
            "pixel_format": "BGR8",
            "fov_deg": {"horizontal": WRIST_HFOV, "vertical": WRIST_VFOV, "diagonal": WRIST_IN["dfov_deg"]},
            "intrinsics_px": {
                "model": "ideal_pinhole_square_pixels",
                "fx": WRIST_IN["fx_px"],
                "fy": WRIST_IN["fy_px"],
                "cx": WRIST_IN["cx_px"],
                "cy": WRIST_IN["cy_px"],
                "skew": 0.0,
            },
            "distortion": {
                "model": "opencv_plumb_bob_brown_conrady",
                "k1": 0.0, "k2": 0.0, "p1": 0.0, "p2": 0.0, "k3": 0.0,
                "measured": False,
                "note": "理想针孔零畸变基线，不是实测畸变系数",
            },
            "working_distance_m": {
                "team_assumption": [0.15, 0.50],
                "note": "沿用团队近距识别口径；本表未验证高位臂位对RACK-/AGV-BIN-的识别距离与清晰度。",
            },
        },
        "front_down_camera": {
            "id": "DownCamera",
            "display_name": "车头下视相机",
            "module_count": 1,
            "role": "读地面地标标签 LMK-",
            "mounting": {
                "position": "车头前防撞梁前方，横向z居中；避开回转台和四轮",
                "z_m": 0.0,
                "lens_height_above_ground_m": DOWN_H_NOMINAL,
                "lens_height_range_above_ground_m": DOWN_H_RANGE,
                "x_m": 0.595,
                "x_status": "R2总装CAD：x=+595 mm，前移到前防撞梁(x=470..548)前方；z=0；光学参考点y=320 mm。仍非实物外参实测值。",
                "lens_front_glass_height_above_ground_m": 0.30,
                "clearance_note": "R2总装CAD复核：相机机身x=565..625与前饰条x<=553留12mm间隙，组件对前饰条最小间隙7mm；垂直光轴与0.32m标称地面视场(x=427..763mm)无车体/防撞梁遮挡；相机前伸约69mm，接近障碍需留安全余量。镜头设计高0.32 m（前玻璃面y=0.30 m），允许调节0.30–0.35 m。",
            },
            "optical_axis": {
                "nominal_world_vector_xyz": [0.0, -1.0, 0.0],
                "nominal_pitch_down_from_horizontal_deg": 90.0,
                "nominal_tilt_from_vertical_down_deg": 0.0,
                "allowed_forward_tilt_from_vertical_down_deg": [0.0, 10.0],
                "tilt_meaning": "0°=光轴垂直朝下；正前倾=光轴绕横向轴朝车头+X偏转，最多10°；外参需随所选前倾角更新",
            },
            "resolution_px": [640, 480],
            "aspect_ratio": "4:3",
            "pixel_format": "BGR8",
            "fov_deg": {"horizontal": DOWN_HFOV, "vertical": DOWN_VFOV, "diagonal": DOWN_IN["dfov_deg"]},
            "intrinsics_px": {
                "model": "ideal_pinhole_square_pixels",
                "fx": DOWN_IN["fx_px"],
                "fy": DOWN_IN["fy_px"],
                "cx": DOWN_IN["cx_px"],
                "cy": DOWN_IN["cy_px"],
                "skew": 0.0,
            },
            "distortion": {
                "model": "opencv_plumb_bob_brown_conrady",
                "k1": 0.0, "k2": 0.0, "p1": 0.0, "p2": 0.0, "k3": 0.0,
                "measured": False,
                "note": "理想针孔零畸变基线，不是实测畸变系数",
            },
            "working_distance_m": {
                "team_assumption": [0.15, 0.50],
                "nominal_center_distance_m": DOWN_H_NOMINAL,
                "geometry_at_zero_tilt": [
                    nadir_geometry(0.30, DOWN_HFOV, DOWN_VFOV),
                    nadir_geometry(0.32, DOWN_HFOV, DOWN_VFOV),
                    nadir_geometry(0.35, DOWN_HFOV, DOWN_VFOV),
                ],
                "geometry_examples_with_forward_tilt": [
                    forward_tilt_geometry(0.32, DOWN_HFOV, DOWN_VFOV, 10.0),
                    forward_tilt_geometry(0.35, DOWN_HFOV, DOWN_VFOV, 10.0),
                ],
                "boundary_note": "0°下视且h≤0.35 m时最远角点斜距<0.50 m；若h=0.35 m同时前倾10°，最远角点约0.521 m，超出0.50 m上限。若必须满足全视场≤0.50 m且前倾10°，请把镜头高度限制在约0.336 m以下（推荐标称0.32 m），或减小前倾角。",
            },
        },
    },
    "other_sensors": {
        "lidar": {
            "id": "LiDAR",
            "count": 1,
            "counted_as_camera": False,
            "decision": "保留；不占用2个相机模块名额",
            "note": "本文件只给相机标称参数；LiDAR的具体型号、位置与外参不在本次标定范围。",
        }
    },
    "calibration_plan": {
        "procedure_doc": "docs/AGV-A03R2_相机标定规程.md",
        "status": "pending_physical_modules",
        "required_steps": [
            "棋盘格内参+畸变标定（≥15视角，重投影RMS≤0.5 px目标/≤1.0 px上限）",
            "下视相机外参PnP复核（位置偏差≤5 mm，地面LMK-定位≤0.05 m）",
            "腕部相机在STOW/展开/L1–L6各姿态的外参一致性复核（平移≤2 mm，旋转≤1°）",
            "用D6三类码复测解码后回填measured=true与实测参数",
        ],
    },
    "verification_boundary": [
        "这是设计标称基线，不是实测标定：fx/fy/cx/cy由名义FOV+640×480计算，k1..k3=0是设计零基线。",
        "需在真实相机模组/镜头选定后做棋盘格内参+畸变标定，并在R2总装完成后测外参（腕部随臂、下视相对车体/地面）；详见docs/AGV-A03R2_相机标定规程.md。",
        "R2下视相机的设计安装位置已按总装定为x=+595 mm、z=0、y=320 mm（前移到前防撞梁前方以避免遮挡）；模型光轴竖直向下（前倾0°），待实物标定后回填最终外参。",
        "FOV/分辨率/像素格式按团队口径锁定；实际模组若不同，先更新本文件再用于识别/坐标换算。",
    ],
}

json_path = ROOT / "parameters_A03R2_cameras.json"
json_path.write_text(json.dumps(data, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")

# Compact two-column markdown for handoff.
def f(x):
    return f"{x:.4f}" if isinstance(x, float) else str(x)

w = data["cameras"]["wrist_camera"]
d = data["cameras"]["front_down_camera"]
md = f"""# AGV-A03-R2 相机标称参数（腕部 + 车头下视）

> 状态：**设计标称基线，不是实测标定**。相机总数锁死 **2 个模块**；LiDAR 保留，但不计入摄像头。  
> 内参由名义 FOV 与 640×480 按理想针孔计算；畸变为设计零基线，不是实测结果。实物模组到位后必须做棋盘格标定。

## 两套参数对照

| 项目 | 腕部相机 WristCameraHead | 车头下视相机 DownCamera |
|---|---|---|
| 模块数 | 1（随臂，现有腕部相机头不动） | 1（原车头前向相机删除，改为前缘下视） |
| 任务 | 读货物 `AGV-BIN-` 与货架 `RACK-` | 读地面地标 `LMK-` |
| 安装位置 | 腕部相机头，随肩/肘/腕运动；R2模型腕轴(305,2250,0) mm | 车头前防撞梁前方，`x=+595 mm`、横向`z=0`，避开回转台和四轮 |
| 安装高度 | 随臂变化；R2概念基准位主镜头高 **{f(w['mounting']['reference_primary_lens_height_m'])} m**（腕轴高 2.25 m，镜头偏移 +157/−145/+48 mm） | 设计光学参考点 **0.32 m**、前玻璃面0.30 m（允许0.30–0.35 m） |
| 光轴/俯角 | 工具朝下时水平朝前 `+X`，相对水平俯角 **0°**（基准位，随腕动） | 名义垂直向下 `[0,-1,0]`，相对水平俯角 **90°**；允许相对竖直向下前倾 **0–10°** |
| 分辨率/格式 | 640×480，4:3，BGR8 | 640×480，4:3，BGR8 |
| HFOV / VFOV / DFOV | 80.0° / {f(w['fov_deg']['vertical'])}° / {f(w['fov_deg']['diagonal'])}° | 70.0° / {f(d['fov_deg']['vertical'])}° / {f(d['fov_deg']['diagonal'])}° |
| fx, fy (px) | **{f(w['intrinsics_px']['fx'])}, {f(w['intrinsics_px']['fy'])}** | **{f(d['intrinsics_px']['fx'])}, {f(d['intrinsics_px']['fy'])}** |
| cx, cy (px) | **320.0, 240.0** | **320.0, 240.0** |
| 畸变 k1/k2/p1/p2/k3 | 0 / 0 / 0 / 0 / 0（设计零基线） | 0 / 0 / 0 / 0 / 0（设计零基线） |

## 下视相机地面覆盖（0°垂直下视）

| 镜头高 h | 中心工作距离 | 地面横向覆盖(z) | 地面纵向覆盖(x) | 最远角点斜距 |
|---|---|---|---|---|
"""
for row in d["working_distance_m"]["geometry_at_zero_tilt"]:
    md += (
        f"| {row['lens_height_m']:.2f} m | {row['center_working_distance_m']:.4f} m | "
        f"{row['ground_footprint_lateral_z_m']:.4f} m | {row['ground_footprint_forward_x_m']:.4f} m | "
        f"{row['far_corner_slant_range_m']:.4f} m |\n"
    )
tilt32 = d["working_distance_m"]["geometry_examples_with_forward_tilt"][0]
tilt35 = d["working_distance_m"]["geometry_examples_with_forward_tilt"][1]
md += f"""
前倾示例：
- h=0.32 m、前倾10°：地面中心前移 **{tilt32['ground_center_forward_shift_x_m']:.4f} m**，中心斜距 **{tilt32['center_slant_range_m']:.4f} m**，最远角点斜距 **{tilt32['far_corner_slant_range_m']:.4f} m**。
- h=0.35 m、前倾10°：最远角点斜距约 **{tilt35['far_corner_slant_range_m']:.4f} m**，**超过 0.50 m**。要全视场保持 ≤0.50 m，若前倾10°，镜头高度须限制在约0.336 m以下；推荐标称0.32 m，或减小前倾角。

## 使用边界

- 以上为**设计标称，不是实测**：腕部相机主镜头按 `z=+48 mm` 侧镜头；腕部相机头作为一个模块，内部双目/IR不另计摄像头。
- 车头下视设计位置按R2总装取 `x=+595 mm、z=0、y=320 mm`（前移到前防撞梁前方，消除光轴遮挡），光轴竖直向下；本表不冒充实物标定外参。
- 腕部相机的工作距离、高位读取 `RACK-`、下视读取 `LMK-` 均需在真实模组上联调；本次只定参数口径。
- JSON 文件：`parameters_A03R2_cameras.json`。
"""
md_path = ROOT / "docs" / "AGV-A03R2_相机标称参数_腕部与下视.md"
md_path.write_text(md, encoding="utf-8")

print("wrote", json_path)
print("wrote", md_path)
print("wrist", WRIST_IN)
print("down", DOWN_IN)
print("down geometry", d["working_distance_m"]["geometry_at_zero_tilt"])
print("tilt examples", d["working_distance_m"]["geometry_examples_with_forward_tilt"])
