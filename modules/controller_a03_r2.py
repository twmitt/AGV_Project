"""C 控制模块：成员 A「AGV-A03-R2 实机落地模型」的载货姿态与低重心控制适配层。

依据（2026-12-30 更新，成员 A 已用 SolidWorks 2022 建模并确认追加方案）：
- A_Cainiao_AGV/docs/AGV-A03R2_概念落地说明.md（用户确认：转台/两段臂/腕部相机头/两指
  整体沿 -X 后移 90 mm，货台扩大到 400×320 mm）；
- A_Cainiao_AGV/outputs/solidworks_r2/design_checks.json 与 assembly_inventory.json
  （模型实测包围盒与位置，不是概念草图）。

关键实测口径：
- 货箱 260×220×160 mm 平放在机器人自己的前甲板货台 CargoPlatform（400×320 mm，
  x=210..610 mm、z=±160 mm、上表面 y=505 mm），货箱 bbox x=225..485 mm、
  y=505..666 mm、z=±110 mm，前端留约 115 mm 空余区；货物不再悬吊在臂端；
- 新夹爪：440×52 mm 圆角掌座 + 两片 255 mm 直指收尖 CleanFinger_R/L + 橙色胶垫，
  开口 380 mm、夹爪中心 x=355 mm 正对货箱中心；两指开启、不接触货箱；
- 臂整体后移 90 mm：展开角 103.414619°/52.674052°/−90°，腕轴 (305,2250,0) mm；
  STOW 角 140°/45°/−90°；整机最高 2368.08 mm；
- 相机锁死 2 台：腕部 WristCameraHead 主镜头 (462,2105,48) mm 读 AGV-BIN-/RACK-，
  车头下视 DownCamera (595,320,0) mm 竖直向下读 LMK-（0.32 m 工作距离，前防撞梁净空 7 mm）；
  LiDAR 位于 (380,548,−230) mm，低于货台底面 z=−160 mm 共 70 mm，保留但不计入相机；
- 动作链与层位角（AGV-A03R2_动作链与层位关节角.md / r2_layer_angles.json）：
  STOW 140°/45°/−90°，腕轴 (−116.7,1861.69) mm；STOW→展开 Motion 4.0 s、41 帧；
  L1–L6 层板 0.30..1.80 m 对应工具 TCP x=700 mm / 腕轴 x=650 mm，腕轴→TCP 偏移
  (+50,−497) mm；世界肩 (10,650) mm，C 按层号调用、站位变化须用 ik_angles(腕轴x, 腕轴y) 重算；
- 力学与包络校核（AGV-A03R2_力学与包络校核.md / mechanical_check.json）：
  工程折算总质量 302.85 kg（实心质量上界 1283.03 kg 不作工程依据），STOW 倾覆加速度
  下限 4.561 m/s²；STOW 外廓 1482.70×1002.00 mm、半对角线 894.78 mm，后伸至
  x=−857.70 mm（超后防撞梁 x=−548 mm 约 310 mm；310 mm 是超出量，不是应缩短量），
  故 **R=0.40 m 对 R2 不保守**；按 STOW 半对角线 0.89478 m 向上取整，保守值为
  5 格（1.00 m @0.20 m/格）或 9 格（0.90 m @0.10 m/格），须在主线冻结配置外单独做可达性复核。

控制侧落实（只改 C 控制模块，不动 parameters.json 与 A/B/D 文件）：
1. 低重心载货行驶姿态门控 check_cargo_stow()：臂收拢 STOW + 双爪张开 + 货箱落在
   400×320 mm 货台承载区 + LiDAR 位于货台下方无遮挡 + 满载速度/加速度限幅，
   任一不满足禁止载货行驶并由状态机进入 SAFE_STOP；
2. 布局净空核算 gripper_clearance()：夹爪开口 380 mm 对 220 mm 货箱宽余量、货台前端
   115 mm 空余、LiDAR 相对货台底 70 mm 下沉净空；行驶安全圆仍保守沿用 R=0.40 m；
3. 运动学护栏 r2_motion_guard()：按 0.30 m/s² 加速度上限与 0.50 m/s 限速对每拍限幅；
4. 双相机读码分工 camera_roles() 与成员 B 三类码分类口径对齐；8 点投递码已由 A
   统一为 AGV-BIN-001..008，R2 任务启用 D 的 expected_category="cargo" 类别门控；
5. 层位关节角与 IK layer_joint_angles() / ik_angles()、4.0 s STOW↔展开动作链
   arm_motion_timeline()，以及 STOW 包络对 R=2/R=5 膨胀半径的可达性审计
   inflation_audit()；
6. A 的取放闭环动作链（r2_pickplace_plan.json，9 相位 / 8.0 s / 81 帧 /
   6 事件 / 4 货箱状态 / L1–L6 变体）：pickplace_plan() / pickplace_phases() /
   pickplace_phase_at() / check_pickplace_gate() / pickplace_audit()，把
   GRASP_COMPLETE→LIFT、RELEASE_COMPLETE→RETRACT、RESTOW_COMPLETE→DRIVE
   落成 C 侧状态切换门控（解析运动学规划层，不含接触/力控/碰撞求解）。

注意：本模块是软件演示层约束，SolidWorks 静态总装无 Motion 算例、无机械互锁/失电保持，
不得当作安全功能认证；相机参数均为设计标称值，非实物标定。
"""
import math
import sys
from dataclasses import dataclass
from pathlib import Path as _FsPath

try:
    from .contracts import Pose
except ImportError:  # PyCharm 直接右键运行时无父包，回退为绝对导入
    sys.path.insert(0, str(_FsPath(__file__).resolve().parent.parent))
    from modules.contracts import Pose


@dataclass(frozen=True)
class A03R2Structure:
    """AGV-A03-R2 落地模型结构与机构口径（单位 m / kg / s / rad）。"""
    # 沿用 A03 底盘与场景主线（parameters.json 已切至 A03 口径）
    map_width_cells: int = 50
    map_height_cells: int = 40
    resolution_m: float = 0.20
    inflation_radius_cells: int = 2
    design_radius_m: float = 0.40
    wheel_base_m: float = 0.370
    track_width_m: float = 0.350
    mass_full_kg: float = 33.0
    payload_kg: float = 3.0
    design_accel_mps2: float = 0.30
    side_tilt_threshold_mps2: float = 5.34
    max_service_speed_mps: float = 0.50
    max_angular_speed_radps: float = 1.0
    dt_s: float = 0.05
    # 成员 A 力学与包络校核（mechanical_check.json，工程折算非 FEA）
    engineering_mass_kg: float = 302.85
    solid_upper_bound_mass_kg: float = 1283.03
    tipping_accel_stow_mps2: float = 4.561
    tipping_accel_deploy_mps2: float = 5.078
    stow_envelope_x_m: float = 1.48270
    stow_envelope_z_m: float = 1.00200
    stow_rear_overhang_m: float = -0.85770
    stow_half_diagonal_m: float = 0.89478
    required_inflation_cells_0_20m: int = 5     # ceil(894.78/200)，A 复核结论
    required_inflation_cells_0_10m: int = 9     # ceil(894.78/100)，0.90 m @0.10 m/格
    radius_conservative_for_r2: bool = False    # R=2/0.40 m 仅适用旧 A03 小底盘
    # 世界坐标终点朝北（+y 向上，A 的官方地图经 d_a03_planning.load_world_map 翻转）
    goal_theta_rad: float = math.pi / 2.0

    # A03-R 改装前（高位悬吊方案）
    legacy_cargo_height_m: float = 1.940      # 货物悬在臂端，离地 1940 mm
    legacy_deploy_height_m: float = 2.250     # 展开高位举杆 2250 mm

    # A03-R2 落地模型：臂与转台后移 90 mm、前甲板货台扩大到 400×320 mm
    arm_shift_x_m: float = -0.090             # 转台/两段臂/腕部相机头/两指整体沿 -X 后移
    arm_deploy_angles_deg: tuple = (103.414619, 52.674052, -90.0)
    arm_stow_angles_deg: tuple = (140.0, 45.0, -90.0)
    arm_motion_duration_s: float = 4.0         # STOW→展开 Motion 时间轴（41 帧 @10 fps）
    arm_shift_to_stow_deg: tuple = (-36.585381, 44.259433, -7.674052)
    wrist_axis_deploy_m: tuple = (0.305, 2.250, 0.0)
    wrist_axis_stow_m: tuple = (-0.1167, 1.86169, 0.0)
    shoulder_world_xy_mm: tuple = (10.0, 650.0)  # 世界肩：B2.S=(100,650) 随臂后移 90 mm → (10,650)
    upper_arm_mm: float = 950.0
    forearm_mm: float = 850.0
    finger_tip_drop_below_wrist_mm: float = 497.0
    tool_tcp_offset_from_wrist_mm: tuple = (50.0, -497.0)  # 腕轴→两指指尖中点 TCP
    docking_tcp_x_mm: float = 700.0            # 工具 TCP / 货架面 x=700 mm（货台前缘 610+90）
    docking_wrist_axis_x_mm: float = 650.0     # 对应腕轴 x=650 mm（TCP 偏移 +50 mm）
    arm_reach_limit_mm: float = 1800.0         # 上臂 950 + 前臂 850
    pickplace_duration_s: float = 8.0          # A 取放闭环 9 相位 / 81 帧 @10 fps
    pickplace_frame_count: int = 81
    pickplace_fps: float = 10.0
    max_height_m: float = 2.36808             # 模型包围盒 max_y

    platform_length_m: float = 0.400          # CargoPlatform x=210..610 mm
    platform_x_min_m: float = 0.210
    platform_x_max_m: float = 0.610
    platform_width_m: float = 0.320           # CargoPlatform z=±160 mm
    platform_top_y_m: float = 0.505           # 托盘上表面 y=505 mm
    platform_bottom_z_m: float = -0.160       # 货台下沿 z=-160 mm
    platform_front_margin_m: float = 0.115    # 货箱前端留约 115 mm 空余区

    cargo_length_m: float = 0.260             # 货箱 x=225..485 mm
    cargo_width_m: float = 0.220              # 货箱 z=±110 mm
    cargo_height_m: float = 0.160             # 货箱 y=505..666 mm
    cargo_x_min_m: float = 0.225
    cargo_x_max_m: float = 0.485

    palm_length_m: float = 0.440              # 新掌座 440×52 mm 圆角横梁
    palm_height_m: float = 0.052
    finger_length_m: float = 0.255            # 每片 CleanFinger 255 mm（直指收尖+胶垫）
    gripper_opening_m: float = 0.380          # 两指开启开口 380 mm（z=±190 mm）
    gripper_closed_inner_m: float = 0.110     # 滑移收拢后内侧 220 mm 间距（夹持 220 mm 货箱）
    jaw_stroke_per_finger_mm: float = 80.0    # 单指 Z 向滑移行程 80 mm（jaw_slide_test 通过）
    gripper_center_x_m: float = 0.355         # 正对货箱中心 x=355 mm
    arm_stow_mode: str = "stowed"             # 载货行驶：臂收拢 STOW 待命
    gripper_stow_mode: str = "open"           # 载货行驶：双爪张开、不夹货

    # 双相机 + LiDAR（LiDAR 保留但不计入相机）
    camera_module_count: int = 2
    wrist_camera_main_lens_m: tuple = (0.462, 2.105, 0.048)
    down_camera_ref_m: tuple = (0.595, 0.320, 0.0)  # A 干涉修复后前移到前防撞梁前方
    down_camera_front_bumper_clearance_m: float = 0.007
    turret_rear_deck_clearance_m: float = 0.020
    down_camera_working_distance_m: float = 0.320
    lidar_ref_m: tuple = (0.380, 0.548, -0.230)
    lidar_is_camera: bool = False
    lidar_below_platform_required: bool = True  # LiDAR 须低于货台底，避免货台遮挡扫描面

    # 兼容字段：旧草案中的内嵌槽尺寸与货箱一致，保留供外部只读引用
    shelf_slot_length_m: float = 0.260
    shelf_slot_width_m: float = 0.220
    lidar_tray_shift_required: bool = False   # 落地方案为固定前甲板货台，非后移托盘


A03R2_SPEC = A03R2Structure()


@dataclass(frozen=True)
class CargoStowState:
    """载货行驶姿态快照（由机构/传感状态给出，C 侧门控统一判定）。"""
    arm_mode: str = "stowed"           # "stowed" 收拢 STOW / "deployed" 展开高位
    gripper_mode: str = "open"         # "open" 双爪张开 / "closed" 夹持
    cargo_on_board: bool = True        # 货物是否平放在前甲板货台上
    cargo_in_slot: bool = True         # 货物是否位于货台 400×320 mm 承载区内
    lidar_clear: bool = True           # LiDAR 是否位于货台下方、扫描面无遮挡
    speed_mps: float = 0.0
    accel_mps2: float = 0.0


def gripper_clearance(spec: A03R2Structure = A03R2_SPEC) -> dict:
    """落地模型布局净空核算（货台、货箱、夹爪开口与 LiDAR 相对高度）。"""
    lidar_below_m = spec.platform_bottom_z_m - spec.lidar_ref_m[2]
    return {
        "arm_shift_x_m": spec.arm_shift_x_m,
        "platform_size_m": [spec.platform_length_m, spec.platform_width_m],
        "platform_top_y_m": spec.platform_top_y_m,
        "cargo_size_m": [spec.cargo_length_m, spec.cargo_width_m, spec.cargo_height_m],
        "platform_front_margin_m": spec.platform_front_margin_m,
        "gripper_opening_m": spec.gripper_opening_m,
        "finger_length_m": spec.finger_length_m,
        "gripper_cargo_margin_m": round(spec.gripper_opening_m - spec.cargo_width_m, 4),
        "gripper_closed_inner_m": spec.gripper_closed_inner_m,
        "jaw_stroke_per_finger_mm": spec.jaw_stroke_per_finger_mm,
        "gripper_center_x_m": spec.gripper_center_x_m,
        "lidar_z_m": spec.lidar_ref_m[2],
        "platform_bottom_z_m": spec.platform_bottom_z_m,
        "lidar_clearance_below_platform_m": round(lidar_below_m, 4),
        "down_camera_ref_m": list(spec.down_camera_ref_m),
        "down_camera_front_bumper_clearance_m": spec.down_camera_front_bumper_clearance_m,
        "turret_rear_deck_clearance_m": spec.turret_rear_deck_clearance_m,
        "camera_module_count": spec.camera_module_count,
        "lidar_is_camera": spec.lidar_is_camera,
        "stow_envelope_x_m": spec.stow_envelope_x_m,
        "stow_envelope_z_m": spec.stow_envelope_z_m,
        "stow_half_diagonal_m": spec.stow_half_diagonal_m,
        "stow_rear_overhang_m": spec.stow_rear_overhang_m,
        "required_inflation_cells_0_20m": spec.required_inflation_cells_0_20m,
        "required_inflation_cells_0_10m": spec.required_inflation_cells_0_10m,
        "docking_tcp_x_mm": spec.docking_tcp_x_mm,
        "docking_wrist_axis_x_mm": spec.docking_wrist_axis_x_mm,
        "tool_tcp_offset_from_wrist_mm": list(spec.tool_tcp_offset_from_wrist_mm),
        "arm_reach_limit_mm": spec.arm_reach_limit_mm,
        "pickplace_duration_s": spec.pickplace_duration_s,
        "engineering_mass_kg": spec.engineering_mass_kg,
        "tipping_accel_stow_mps2": spec.tipping_accel_stow_mps2,
        "radius_conservative_for_r2": spec.radius_conservative_for_r2,
        "design_radius_m": spec.design_radius_m,  # 冻结主线仿真基线，非 R2 实车保守值
    }


def cargo_within_platform(spec: A03R2Structure = A03R2_SPEC) -> bool:
    """校验 260×220×160 mm 货箱完全落在 400×320 mm 前甲板货台承载区内。"""
    return (spec.cargo_x_min_m >= spec.platform_x_min_m
            and spec.cargo_x_max_m <= spec.platform_x_max_m
            and spec.cargo_x_max_m - spec.cargo_x_min_m <= spec.platform_length_m
            and spec.cargo_width_m <= spec.platform_width_m
            and spec.cargo_height_m > 0.0
            and spec.gripper_opening_m >= spec.cargo_width_m
            and spec.platform_front_margin_m > 0.0)


def camera_roles(spec: A03R2Structure = A03R2_SPEC) -> list:
    """R2 锁定的两台相机分工与三类码口径（LiDAR 不计入相机模块）。"""
    return [
        {
            "name": "WristCameraHead",
            "main_lens_m": list(spec.wrist_camera_main_lens_m),
            "codes": ["AGV-BIN-*", "RACK-*"],
            "task": "读货物码与货架码（随臂，工具朝下时水平朝前 +X）",
        },
        {
            "name": "DownCamera",
            "ref_m": list(spec.down_camera_ref_m),
            "working_distance_m": spec.down_camera_working_distance_m,
            "codes": ["LMK-*"],
            "task": "车头前缘下视 90° 读地面地标码",
        },
    ]


_R2_ANGLES_FILE = (_FsPath(__file__).resolve().parents[1]
                   / "A_Cainiao_AGV" / "outputs" / "solidworks_r2" / "r2_layer_angles.json")

# 内置兜底层位角表（与 A 的 r2_layer_angles.json 同源；脱离 A 资产时仍可自检）
_FALLBACK_LAYER_ANGLES = {
    "L1": (300.0, 73.602876, -64.059540, -66.397124, -42.662417, 109.059540, 656.67),
    "L2": (600.0, 92.776082, -36.189167, -47.223918, -33.965249, 81.189167, 780.65),
    "L3": (900.0, 101.529786, -12.490072, -38.470214, -19.019859, 57.490072, 983.67),
    "L4": (1200.0, 102.256717, 8.024298, -37.743283, 0.767581, 36.975702, 1227.11),
    "L5": (1500.0, 96.545273, 28.316617, -43.454727, 26.771343, 16.683383, 1491.31),
    "L6": (1800.0, 79.154503, 57.136239, -60.845497, 72.981736, -12.136239, 1766.98),
}


def layer_angle_table() -> dict:
    """读取 A 的 L1–L6 层位关节角表（机器可读 JSON 优先，内置同源表兜底）。"""
    import json
    if _R2_ANGLES_FILE.is_file():
        data = json.loads(_R2_ANGLES_FILE.read_text(encoding="utf-8"))
        return {row["layer"]: row for row in data.get("layers", [])}
    return {
        layer: {
            "layer": layer,
            "shelf_surface_y_mm": h,
            "wrist_axis_target_mm": [650.0, h + 497.0, 0.0],
            "finger_tip_target_mm": [700.0, h, 0.0],
            "reach_r_mm": r,
            "absolute_angles_deg": {"J2_shoulder": j2, "J3_forearm": j3, "J4_wrist": -90.0},
            "relative_delta_from_stow_deg": {"J2_shoulder": dj2, "J3_elbow": dj3, "J4_wrist": dj4},
        }
        for layer, (h, j2, j3, dj2, dj3, dj4, r) in _FALLBACK_LAYER_ANGLES.items()
    }


def layer_joint_angles(layer: str, spec: A03R2Structure = A03R2_SPEC) -> dict:
    """按层号 L1–L6 返回 A 的关节目标角；停靠站位变化时应用 ik_angles 重算。"""
    table = layer_angle_table()
    key = layer.upper() if isinstance(layer, str) else str(layer)
    if key not in table:
        raise ValueError(f"未知层号 {layer!r}，仅支持 {sorted(table)}")
    row = dict(table[key])
    row["docking_tcp_x_mm"] = spec.docking_tcp_x_mm
    row["docking_wrist_axis_x_mm"] = spec.docking_wrist_axis_x_mm
    row["note"] = "运动学目标角，不含碰撞/动力学/力控校验；实际站位变化用 ik_angles(tx, ty) 重算"
    return row


def _wrap_deg(angle_deg: float) -> float:
    return (angle_deg + 180.0) % 360.0 - 180.0


def ik_angles(tx_mm: float, ty_mm: float,
              spec: A03R2Structure = A03R2_SPEC) -> tuple:
    """与 A 的 build_r2_motion.ik_angles 同源的肘下分支逆解。

    输入腕轴目标 (tx, ty) mm，返回 ((J2, J3, J4) 绝对角°, 臂长 r mm)。
    """
    sx, sy = spec.shoulder_world_xy_mm
    dx, dy = tx_mm - sx, ty_mm - sy
    r = math.hypot(dx, dy)
    l1, l2 = spec.upper_arm_mm, spec.forearm_mm
    c = (r * r - l1 * l1 - l2 * l2) / (2.0 * l1 * l2)
    if abs(c) > 1.0:
        raise ValueError(f"层位目标不可达: (tx={tx_mm:.1f}, ty={ty_mm:.1f}) mm, r={r:.1f} mm")
    th2 = -math.acos(c)
    alpha = math.atan2(dy, dx)
    th1 = alpha - math.atan2(l2 * math.sin(th2), l1 + l2 * math.cos(th2))
    return (math.degrees(th1), math.degrees(th1 + th2), -90.0), r


def arm_motion_timeline(spec: A03R2Structure = A03R2_SPEC) -> list:
    """A 的 4.0 s STOW→展开 Motion 时间轴；反向 STOW 用 t'=4.0-t 反序播放。"""
    return [
        {"t_s": [0.00, 0.20], "phase": "STOW 运输态",
         "angles_deg": list(spec.arm_stow_angles_deg),
         "wrist_axis_mm": [round(v * 1000.0, 2) for v in spec.wrist_axis_stow_m],
         "action": "臂收拢、货箱在货台、夹爪开启 380 mm"},
        {"t_s": [0.20, 3.60], "phase": "STOW→展开",
         "relative_delta_deg": list(spec.arm_shift_to_stow_deg),
         "action": "3 个旋转马达同步运转，工具始终朝下（J4 补偿 J2+J3）"},
        {"t_s": [3.60, spec.arm_motion_duration_s], "phase": "展开保持",
         "angles_deg": list(spec.arm_deploy_angles_deg),
         "wrist_axis_mm": [round(v * 1000.0, 2) for v in spec.wrist_axis_deploy_m],
         "action": "高位定点作业，不是行驶包络；行驶前须反序回 STOW"},
    ]


_R2_PICKPLACE_FILE = (_FsPath(__file__).resolve().parents[1]
                      / "A_Cainiao_AGV" / "outputs" / "solidworks_r2" / "r2_pickplace_plan.json")

# 内置兜底：与 A 的 r2_pickplace_plan.json 同源（默认 L3），脱离 A 资产时仍可自检
_FALLBACK_PICKPLACE = {
    "default_layer": "L3", "duration_s": 8.0, "fps": 10.0, "frame_count": 81,
    "coordinate_frame": {
        "shoulder_world_xy_mm": [10.0, 650.0],
        "upper_arm_mm": 950.0, "forearm_mm": 850.0,
        "tool_tcp_definition": "两指指尖中点 = 腕轴 + (50, -497) mm；J4 恒 −90°，工具恒朝 −Y",
        "jaw_open_inner_mm": 380.0, "jaw_closed_inner_mm": 220.0,
        "finger_stroke_per_side_mm": 80.0,
    },
    "phases": [
        {"phase": "STOW_HOLD", "start_s": 0.0, "end_s": 0.5},
        {"phase": "APPROACH_DECK", "start_s": 0.5, "end_s": 1.5},
        {"phase": "DESCEND", "start_s": 1.5, "end_s": 2.2},
        {"phase": "GRASP", "start_s": 2.2, "end_s": 2.6},
        {"phase": "LIFT", "start_s": 2.6, "end_s": 3.4},
        {"phase": "TRANSFER", "start_s": 3.4, "end_s": 5.0},
        {"phase": "RELEASE", "start_s": 5.0, "end_s": 5.4},
        {"phase": "RETRACT", "start_s": 5.4, "end_s": 6.8},
        {"phase": "RESTOW", "start_s": 6.8, "end_s": 8.0},
    ],
    "events": [
        {"t_s": 2.2, "event": "JAW_CLOSE_START"},
        {"t_s": 2.6, "event": "GRASP_COMPLETE"},
        {"t_s": 3.4, "event": "DECK_CLEAR"},
        {"t_s": 5.0, "event": "SHELF_ARRIVED"},
        {"t_s": 5.4, "event": "RELEASE_COMPLETE"},
        {"t_s": 8.0, "event": "RESTOW_COMPLETE"},
    ],
    "cargo_state_machine": [
        {"state": "ON_DECK", "start_s": 0.0, "end_s": 2.6},
        {"state": "GRASPED", "start_s": 2.6, "end_s": 3.4},
        {"state": "IN_TRANSIT", "start_s": 3.4, "end_s": 5.4},
        {"state": "ON_SHELF", "start_s": 5.4, "end_s": 8.0},
    ],
    "waypoints": [
        {"t_s": 0.0, "phase": "STOW_HOLD", "absolute_angles_deg": [140.0, 45.0, -90.0],
         "tool_tcp_mm": [-66.7, 1364.7, 0.0], "reach_r_mm": 1218.30, "jaw_open_mm": 380.0, "cargo_state": "ON_DECK"},
        {"t_s": 0.5, "phase": "STOW_HOLD", "absolute_angles_deg": [140.0, 45.0, -90.0],
         "tool_tcp_mm": [-66.7, 1364.7, 0.0], "reach_r_mm": 1218.30, "jaw_open_mm": 380.0, "cargo_state": "ON_DECK"},
        {"t_s": 1.5, "phase": "APPROACH_DECK", "absolute_angles_deg": [124.373, -12.027, -90.0],
         "tool_tcp_mm": [355.0, 760.0, 0.0], "reach_r_mm": 674.89, "jaw_open_mm": 380.0, "cargo_state": "ON_DECK"},
        {"t_s": 2.2, "phase": "DESCEND", "absolute_angles_deg": [113.419, -37.695, -90.0],
         "tool_tcp_mm": [355.0, 505.0, 0.0], "reach_r_mm": 459.27, "jaw_open_mm": 380.0, "cargo_state": "ON_DECK"},
        {"t_s": 2.6, "phase": "GRASP", "absolute_angles_deg": [113.419, -37.695, -90.0],
         "tool_tcp_mm": [355.0, 505.0, 0.0], "reach_r_mm": 459.27, "jaw_open_mm": 220.0, "cargo_state": "GRASPED"},
        {"t_s": 3.4, "phase": "LIFT", "absolute_angles_deg": [122.995, 17.120, -90.0],
         "tool_tcp_mm": [355.0, 1200.0, 0.0], "reach_r_mm": 1087.77, "jaw_open_mm": 220.0, "cargo_state": "GRASPED"},
        {"t_s": 5.0, "phase": "TRANSFER", "absolute_angles_deg": [101.530, -12.490, -90.0],
         "tool_tcp_mm": [700.0, 900.0, 0.0], "reach_r_mm": 983.67, "jaw_open_mm": 220.0, "cargo_state": "IN_TRANSIT"},
        {"t_s": 5.4, "phase": "RELEASE", "absolute_angles_deg": [101.530, -12.490, -90.0],
         "tool_tcp_mm": [700.0, 900.0, 0.0], "reach_r_mm": 983.67, "jaw_open_mm": 380.0, "cargo_state": "ON_SHELF"},
        {"t_s": 6.8, "phase": "RETRACT", "absolute_angles_deg": [122.995, 17.120, -90.0],
         "tool_tcp_mm": [355.0, 1200.0, 0.0], "reach_r_mm": 1087.77, "jaw_open_mm": 380.0, "cargo_state": "ON_SHELF"},
        {"t_s": 8.0, "phase": "RESTOW", "absolute_angles_deg": [140.0, 45.0, -90.0],
         "tool_tcp_mm": [-66.7, 1364.7, 0.0], "reach_r_mm": 1218.30, "jaw_open_mm": 380.0, "cargo_state": "ON_SHELF"},
    ],
    "layer_variants": {
        layer: {
            "shelf_surface_y_mm": h,
            "frame_reach_margin_mm": margin,
            "all_frames_reachable": True,
        }
        for layer, h, margin in (
            ("L1", 300.0, 581.70), ("L2", 600.0, 581.70), ("L3", 900.0, 581.70),
            ("L4", 1200.0, 572.89), ("L5", 1500.0, 308.69), ("L6", 1800.0, 33.02),
        )
    },
    "checks": {"all_frames_reachable": True, "max_reach_r_mm": 1218.30,
               "arm_reach_limit_mm": 1800.0, "ik_fk_max_error_mm": 0.0},
}

# A 文档 §5 第 4 条：状态切换门控（事件未达成禁止进入下一动作）
_PICKPLACE_GATE_PREREQ = {
    "LIFT": ("GRASP_COMPLETE", "未收到 GRASP_COMPLETE（夹爪未闭合 220 mm），禁止举升"),
    "TRANSFER": ("DECK_CLEAR", "未收到 DECK_CLEAR（货箱未离开货台），禁止转运"),
    "RETRACT": ("RELEASE_COMPLETE", "未收到 RELEASE_COMPLETE（尚未松爪放箱），禁止回收"),
    "DRIVE": ("RESTOW_COMPLETE", "未收到 RESTOW_COMPLETE（臂未回 STOW），禁止载货行驶"),
}


def pickplace_plan(layer: str = None) -> dict:
    """读取 A 的取放闭环计划 r2_pickplace_plan.json；缺失时用内置同源兜底。"""
    import json
    if layer is not None:
        key = layer.upper() if isinstance(layer, str) else str(layer)
        if key not in {f"L{i}" for i in range(1, 7)}:
            raise ValueError(f"未知层号 {layer!r}，仅支持 L1–L6")
    if _R2_PICKPLACE_FILE.is_file():
        plan = dict(json.loads(_R2_PICKPLACE_FILE.read_text(encoding="utf-8")))
        plan["source"] = str(_R2_PICKPLACE_FILE.name)
    else:
        plan = dict(_FALLBACK_PICKPLACE)
        plan["source"] = "builtin_fallback"
    plan["selected_layer"] = (layer.upper() if isinstance(layer, str) else layer) or plan.get("default_layer")
    return plan


def pickplace_phases(plan: dict = None) -> list:
    """A 取放闭环 9 相位时间轴（0.0–8.0 s）。"""
    return list((plan or pickplace_plan()).get("phases", []))


def pickplace_events(plan: dict = None) -> list:
    """A 取放闭环 6 个关键事件（含 t_s 与 event 名）。"""
    return list((plan or pickplace_plan()).get("events", []))


def pickplace_cargo_states(plan: dict = None) -> list:
    """货箱状态机：ON_DECK → GRASPED → IN_TRANSIT → ON_SHELF。"""
    return list((plan or pickplace_plan()).get("cargo_state_machine", []))


def pickplace_waypoints(plan: dict = None) -> list:
    """A 取放闭环 10 个关键帧（默认 L3，关节角/夹爪开口/货箱状态）。"""
    return list((plan or pickplace_plan()).get("waypoints", []))


def pickplace_phase_at(t_s: float, plan: dict = None) -> dict:
    """按时间查取放闭环当前相位、事件与货箱状态（C 侧调度用）。"""
    plan = plan or pickplace_plan()
    t = max(0.0, min(float(t_s), float(plan.get("duration_s", 8.0))))
    for row in plan.get("phases", []):
        if float(row["start_s"]) <= t < float(row["end_s"]) or (
                abs(t - float(plan.get("duration_s", 8.0))) < 1e-9
                and abs(float(row["end_s"]) - float(plan.get("duration_s", 8.0))) < 1e-9):
            phase = dict(row)
            break
    else:
        raise ValueError(f"时间 {t_s} 超出取放闭环 0–{plan.get('duration_s', 8.0)} s")
    events_here = [e["event"] for e in plan.get("events", [])
                   if abs(float(e["t_s"]) - t) <= 1e-6]
    states = [s for s in plan.get("cargo_state_machine", [])
              if float(s["start_s"]) <= t < float(s["end_s"])
              or (abs(t - float(plan.get("duration_s", 8.0))) < 1e-9
                  and abs(float(s["end_s"]) - float(plan.get("duration_s", 8.0))) < 1e-9)]
    phase["time_s"] = t
    phase["events"] = events_here
    phase["cargo_state"] = states[-1]["state"] if states else "UNKNOWN"
    return phase


def check_pickplace_gate(completed_events, action: str,
                         spec: A03R2Structure = A03R2_SPEC) -> tuple:
    """取放闭环状态切换门控：返回 (ok, reason)。

    仅接受 A 定义的事件集合，未达成前置事件即拒绝下一动作；
    用于防止未夹持就举升、未放箱就回收、臂未回 STOW 就行驶。
    """
    done = set(completed_events)
    known = {e["event"] for e in pickplace_events()}
    unknown = done - known
    if unknown:
        return False, f"取放闭环出现未知事件 {sorted(unknown)}，门控拒绝"
    key = str(action).upper()
    if key not in _PICKPLACE_GATE_PREREQ:
        return False, f"未知取放动作 {action!r}，仅支持 {sorted(_PICKPLACE_GATE_PREREQ)}"
    need, reason = _PICKPLACE_GATE_PREREQ[key]
    if need not in done:
        return False, reason
    return True, f"前置事件 {need} 已确认，允许 {key}"


def pickplace_audit(spec: A03R2Structure = A03R2_SPEC) -> dict:
    """核对 A 的取放闭环计划与 C 侧结构/坐标/门控口径一致性。"""
    plan = pickplace_plan()
    cf = plan.get("coordinate_frame", {})
    variants = plan.get("layer_variants", {})
    margins = {k: v.get("frame_reach_margin_mm") for k, v in variants.items()}
    checks = plan.get("checks", {})
    import re
    shoulders = cf.get("shoulder_world_xy_mm", [])
    tcp_off = cf.get("tool_tcp_offset_from_wrist_mm")
    if not tcp_off:
        m = re.search(r"\(\s*([+-]?\d+(?:\.\d+)?)\s*,\s*([+-]?\d+(?:\.\d+)?)\s*\)",
                      cf.get("tool_tcp_definition", ""))
        if m:
            tcp_off = [float(m.group(1)), float(m.group(2))]
    tcp_off = list(tcp_off or [])
    consistent = (
        len(plan.get("phases", [])) == 9
        and len(plan.get("events", [])) == 6
        and len(plan.get("cargo_state_machine", [])) == 4
        and len(plan.get("waypoints", [])) == 10
        and abs(float(plan.get("duration_s", 0.0)) - spec.pickplace_duration_s) < 1e-9
        and int(plan.get("frame_count", 0)) == spec.pickplace_frame_count
        and list(shoulders) == list(spec.shoulder_world_xy_mm)
        and list(tcp_off) == list(spec.tool_tcp_offset_from_wrist_mm)
        and abs(float(cf.get("finger_stroke_per_side_mm", 0.0)) - spec.jaw_stroke_per_finger_mm) < 1e-9
        and abs(float(cf.get("jaw_open_inner_mm", 0.0)) - spec.gripper_opening_m * 1000.0) < 1e-9
        and abs(float(cf.get("jaw_closed_inner_mm", 0.0)) - spec.gripper_closed_inner_m * 2000.0) < 1e-9
        and sorted(variants) == [f"L{i}" for i in range(1, 7)]
        and all(v.get("all_frames_reachable") for v in variants.values())
        and bool(checks.get("all_frames_reachable"))
        and float(checks.get("ik_fk_max_error_mm", 1e9)) < 1e-6
        and float(checks.get("arm_reach_limit_mm", 0.0)) == spec.arm_reach_limit_mm
        and all(v is not None and v > 0 for v in margins.values())
    )
    return {
        "source": plan.get("source"),
        "phases": len(plan.get("phases", [])),
        "events": len(plan.get("events", [])),
        "cargo_states": len(plan.get("cargo_state_machine", [])),
        "waypoints": len(plan.get("waypoints", [])),
        "duration_s": plan.get("duration_s"),
        "frame_count": plan.get("frame_count"),
        "shoulder_world_xy_mm": list(shoulders),
        "tool_tcp_offset_from_wrist_mm": list(tcp_off),
        "min_frame_reach_margin_mm": min(v for v in margins.values() if v is not None),
        "tightest_layer": min(margins, key=lambda k: margins[k]),
        "ik_fk_max_error_mm": checks.get("ik_fk_max_error_mm"),
        "gate_prerequisites": {k: v[0] for k, v in _PICKPLACE_GATE_PREREQ.items()},
        "consistent": consistent,
        "boundary": "解析运动学规划层：无接触/摩擦/重力/力控/碰撞求解；低层位轨迹可能接近车体与货台，须 C/D 复核避让",
    }


def required_inflation_cells(resolution_m: float,
                             spec: A03R2Structure = A03R2_SPEC) -> int:
    """按 A 的 STOW 半对角线计算保守膨胀格数（0.20 m/格 → 5 格）。"""
    if resolution_m <= 0:
        raise ValueError("分辨率必须为正")
    return math.ceil(spec.stow_half_diagonal_m / resolution_m)


def inflation_audit(grid, spec: A03R2Structure = A03R2_SPEC,
                    start=(14, 4), goal=(37, 33)) -> dict:
    """复核冻结主线 R=2 与 A 要求的 R=5 在官方地图上的可达性。

    不改变冻结配置与主线仿真基线，仅作 R2 实车包络风险审计并输出证据。
    """
    try:
        from .astar import astar_plan
        from .map_model import map_inflate
    except ImportError:  # PyCharm 直接右键运行
        from modules.astar import astar_plan
        from modules.map_model import map_inflate
    res = spec.resolution_m
    required = required_inflation_cells(res, spec)
    out = {
        "baseline_radius_cells": spec.inflation_radius_cells,
        "baseline_radius_m": spec.inflation_radius_cells * res,
        "required_radius_cells": required,
        "required_radius_m": round(required * res, 4),
        "stow_half_diagonal_m": spec.stow_half_diagonal_m,
        "radius_conservative_for_r2": spec.radius_conservative_for_r2,
    }
    for label, radius in (("baseline", spec.inflation_radius_cells), ("required", required)):
        inflated = map_inflate(grid, radius)
        path = astar_plan(inflated, start, goal)
        out[f"{label}_reachable"] = bool(path)
        out[f"{label}_path_len"] = len(path)
    if out["required_reachable"]:
        out["conclusion"] = (f"R={required} 格可达，建议 R2 实车规划切换至保守膨胀；"
                             "主线冻结仿真仍按 R=2 基线留痕")
    else:
        out["conclusion"] = (
            f"R={required} 格（{out['required_radius_m']:.2f} m @0.20 m/格，"
            f"由 STOW 半对角线 0.89478 m 向上取整；@0.10 m/格 为 "
            f"{spec.required_inflation_cells_0_10m} 格="
            f"{spec.required_inflation_cells_0_10m * 0.10:.2f} m）在当前冻结地图不可达："
            "R=2 仅为主线冻结仿真基线，不代表 R2 实车保守半径；须按 A 建议缩短 STOW 后伸"
            "（后沿 x=-857.70 mm，超后防撞梁 x=-548 mm 约 310 mm，310 mm 为超出量而非缩短目标）"
            "以降低半对角线，或调整通道宽度后再复核")
    return out


def check_cargo_stow(state: CargoStowState,
                     spec: A03R2Structure = A03R2_SPEC) -> tuple:
    """A03-R2 低重心载货行驶姿态门控。

    返回 (ok: bool, reason: str, clearance: dict)。
    任一机构/传感/限幅条件不满足即禁止载货行驶，由 C 侧状态机进入 SAFE_STOP。
    """
    clr = gripper_clearance(spec)
    if state.arm_mode != spec.arm_stow_mode:
        return False, "关节臂未收拢至 STOW 待命（仍为高位展开），禁止载货行驶", clr
    if state.gripper_mode != spec.gripper_stow_mode:
        return False, "双爪未张开（开启 380 mm 且不得夹持货物），禁止载货行驶", clr
    if not state.cargo_on_board:
        return False, "货物未平放前甲板货台（不得悬吊在臂端），禁止载货行驶", clr
    if not state.cargo_in_slot or not cargo_within_platform(spec):
        return False, (f"货物超出 {spec.platform_length_m:.2f}×{spec.platform_width_m:.2f} m "
                       "前甲板货台承载区，禁止载货行驶"), clr
    if spec.lidar_below_platform_required and not state.lidar_clear:
        return False, "车头 LiDAR 低于货台 70 mm 的净空被遮挡，禁止载货行驶", clr
    if abs(state.speed_mps) > spec.max_service_speed_mps + 1e-9:
        return False, f"载货速度 {state.speed_mps:.3f} m/s 超过 {spec.max_service_speed_mps:.2f} m/s 上限，禁止载货行驶", clr
    if abs(state.accel_mps2) > spec.design_accel_mps2 + 1e-9:
        return False, f"加速度 {state.accel_mps2:.3f} m/s² 超过满载 {spec.design_accel_mps2:.2f} m/s² 上限，禁止载货行驶", clr
    return True, ("臂 STOW 收拢、双爪张开、260×220×160 mm 货箱平放于 400×320 mm 前甲板货台、"
                  "LiDAR 侧下方净空无遮挡，允许载货行驶"), clr


def r2_motion_guard(prev_pose: Pose, pose: Pose,
                    dt_s: float = A03R2_SPEC.dt_s,
                    spec: A03R2Structure = A03R2_SPEC) -> bool:
    """每拍运动学护栏：供 run_mission(motion_validator=...) 使用。

    校验满载低重心下的线速度与角速度不超 R2 口径（加速度由
    run_mission(accel_limit_mps2=...) 在积分阶段限幅，不重复做 Δv/Δt 误判）；
    与 D 的视觉/障碍校验正交，不重复做栅格碰撞判定。
    """
    if dt_s <= 0:
        return False
    dx, dy = pose.x_m - prev_pose.x_m, pose.y_m - prev_pose.y_m
    v = math.hypot(dx, dy) / dt_s
    dtheta = pose.theta_rad - prev_pose.theta_rad
    omega = abs((dtheta + math.pi) % (2.0 * math.pi) - math.pi) / dt_s
    return (v <= spec.max_service_speed_mps + 1e-6
            and omega <= spec.max_angular_speed_radps + 1e-6)


def r2_params(spec: A03R2Structure = A03R2_SPEC) -> dict:
    """A03-R2 控制参数（与 parameters.json 主线一致，补齐落地模型扩展字段）。"""
    return {
        "resolution_m": spec.resolution_m,
        "inflation_radius_cells": spec.inflation_radius_cells,
        "wheel_base_m": spec.wheel_base_m,
        "track_width_m": spec.track_width_m,
        "max_linear_speed_mps": spec.max_service_speed_mps,
        "max_angular_speed_radps": spec.max_angular_speed_radps,
        "max_accel_mps2": spec.design_accel_mps2,
        "dt_s": spec.dt_s,
        "qr_max_retries": 3,
        "qr_target_success_rate": 0.90,
        "design_radius_m": spec.design_radius_m,
        "arm_shift_x_m": spec.arm_shift_x_m,
        "platform_size_m": [spec.platform_length_m, spec.platform_width_m],
        "cargo_size_m": [spec.cargo_length_m, spec.cargo_width_m, spec.cargo_height_m],
        "gripper_opening_m": spec.gripper_opening_m,
        "camera_module_count": spec.camera_module_count,
        "lidar_is_camera": spec.lidar_is_camera,
        "stow_half_diagonal_m": spec.stow_half_diagonal_m,
        "required_inflation_cells_0_20m": spec.required_inflation_cells_0_20m,
        "required_inflation_cells_0_10m": spec.required_inflation_cells_0_10m,
        "radius_conservative_for_r2": spec.radius_conservative_for_r2,
        "docking_tcp_x_mm": spec.docking_tcp_x_mm,
        "docking_wrist_axis_x_mm": spec.docking_wrist_axis_x_mm,
        "pickplace_duration_s": spec.pickplace_duration_s,
        "pickplace_frame_count": spec.pickplace_frame_count,
        "goal_theta_rad": spec.goal_theta_rad,
    }


def r2_compare_table(spec: A03R2Structure = A03R2_SPEC) -> list:
    """A03-R → A03-R2 落地模型对照（供可视化与答辩直接引用）。"""
    return [
        ("货物位置", f"悬挂臂端，离地 {spec.legacy_cargo_height_m*1000:.0f} mm",
         "平放前甲板货台（底面 y=505 mm）", "贴合底盘、低重心、不高空悬吊"),
        ("车载货台", "无专用货台，长轴与臂占满平板",
         f"新货台 {spec.platform_length_m*1000:.0f}×{spec.platform_width_m*1000:.0f} mm，货箱 260×220×160 mm",
         f"臂后移 {abs(spec.arm_shift_x_m)*1000:.0f} mm 扩大货台，前端留约 115 mm"),
        ("夹爪外观", "原滑轨细长黑指，缺少掌座",
         f"440×52 mm 掌座 + 255 mm 收尖双指，开口 {spec.gripper_opening_m*1000:.0f} mm",
         "橙色胶垫/绿灯，双指开启不接触货箱"),
        ("相机与臂", "前向+腕部 2 相机；臂高位展开",
         f"腕部+车头下视(595 mm) 2 相机；LiDAR 不计入；STOW 收拢待命",
         "腕部读 BIN/RACK，下视读 LMK，R2 须按 R=5 格复核"),
    ]


if __name__ == "__main__":
    """PyCharm 直接运行：A03-R2 落地模型口径、载货姿态门控与布局净空自检。"""
    spec = A03R2_SPEC
    ok, reason, clr = check_cargo_stow(CargoStowState(), spec)
    assert ok, reason
    assert cargo_within_platform(spec)
    assert abs(clr["arm_shift_x_m"] + 0.090) < 1e-9
    assert clr["platform_size_m"] == [0.400, 0.320]
    assert abs(clr["gripper_opening_m"] - 0.380) < 1e-9
    assert abs(clr["lidar_clearance_below_platform_m"] - 0.070) < 1e-9
    assert clr["camera_module_count"] == 2 and not clr["lidar_is_camera"]
    assert clr["down_camera_ref_m"] == [0.595, 0.320, 0.0]
    assert clr["required_inflation_cells_0_20m"] == 5
    assert not clr["radius_conservative_for_r2"]
    assert clr["design_radius_m"] == spec.design_radius_m
    assert sorted(layer_angle_table()) == [f"L{i}" for i in range(1, 7)]
    l3 = layer_joint_angles("L3", spec)
    angles, reach = ik_angles(*l3["wrist_axis_target_mm"][:2], spec)
    assert abs(angles[0] - l3["absolute_angles_deg"]["J2_shoulder"]) < 1e-4
    assert abs(angles[1] - l3["absolute_angles_deg"]["J3_forearm"]) < 1e-4
    assert abs(reach - l3["reach_r_mm"]) < 0.01
    assert len(arm_motion_timeline(spec)) == 3

    for label, st in (
        ("臂未收拢", CargoStowState(arm_mode="deployed")),
        ("双爪未张开", CargoStowState(gripper_mode="closed")),
        ("货物悬吊臂端", CargoStowState(cargo_on_board=False)),
        ("货物超出货台", CargoStowState(cargo_in_slot=False)),
        ("LiDAR 被遮挡", CargoStowState(lidar_clear=False)),
        ("速度超限", CargoStowState(speed_mps=0.60)),
        ("加速度超限", CargoStowState(accel_mps2=0.45)),
    ):
        passed, why, _ = check_cargo_stow(st, spec)
        assert not passed, f"{label} 应被门控拦截"
        print(f"  拦截 [{label}]：{why}")

    p0, p1 = Pose(0.0, 0.0, 0.0), Pose(0.02, 0.0, 0.0)
    assert r2_motion_guard(p0, p1, spec.dt_s, spec)
    assert not r2_motion_guard(p0, Pose(0.10, 0.0, 0.0), spec.dt_s, spec)
    assert not r2_motion_guard(p0, Pose(0.0, 0.0, 0.10), spec.dt_s, spec)  # ω=2.0 rad/s 超限

    pp = pickplace_plan("L3")
    assert len(pickplace_phases(pp)) == 9
    assert len(pickplace_events(pp)) == 6
    assert len(pickplace_cargo_states(pp)) == 4
    assert len(pickplace_waypoints(pp)) == 10
    assert pickplace_phase_at(2.4, pp)["phase"] == "GRASP"
    assert pickplace_phase_at(2.6, pp)["events"] == ["GRASP_COMPLETE"]
    assert pickplace_phase_at(8.0, pp)["cargo_state"] == "ON_SHELF"
    assert not check_pickplace_gate([], "LIFT", spec)[0]
    assert check_pickplace_gate(["GRASP_COMPLETE"], "LIFT", spec)[0]
    assert not check_pickplace_gate(["GRASP_COMPLETE"], "RETRACT", spec)[0]
    assert check_pickplace_gate(["RELEASE_COMPLETE"], "RETRACT", spec)[0]
    assert not check_pickplace_gate(["RELEASE_COMPLETE"], "DRIVE", spec)[0]
    assert check_pickplace_gate(["RESTOW_COMPLETE"], "DRIVE", spec)[0]
    pp_audit = pickplace_audit(spec)
    assert pp_audit["consistent"], pp_audit
    assert pp_audit["tightest_layer"] == "L6" and pp_audit["min_frame_reach_margin_mm"] > 30.0

    print(f"A03-R2 载货姿态门控：{reason}")
    print(f"布局净空：臂后移 {clr['arm_shift_x_m']*1000:+.0f} mm，"
          f"货台 {clr['platform_size_m'][0]*1000:.0f}×{clr['platform_size_m'][1]*1000:.0f} mm，"
          f"夹爪开口 {clr['gripper_opening_m']*1000:.0f} mm（余量 {clr['gripper_cargo_margin_m']*1000:.0f} mm），"
          f"LiDAR 低于货台底 {clr['lidar_clearance_below_platform_m']*1000:.0f} mm")
    print(f"包络复核：STOW 半对角 {clr['stow_half_diagonal_m']:.5f} m，"
          f"A 要求 R={required_inflation_cells(spec.resolution_m, spec)} 格（1.00 m）；"
          f"冻结主线基线 R={spec.inflation_radius_cells} 格（{spec.design_radius_m} m）不保守，"
          f"工程折算质量 {spec.engineering_mass_kg} kg，STOW 倾覆加速度下限 {spec.tipping_accel_stow_mps2} m/s²")
    for layer, row in layer_angle_table().items():
        a = row["absolute_angles_deg"]
        print(f"  {layer} 层：J2={a['J2_shoulder']:.3f}° J3={a['J3_forearm']:.3f}° J4={a['J4_wrist']:.1f}°")
    for role in camera_roles(spec):
        print(f"  相机 {role['name']}：{role['codes']} — {role['task']}")
    print(f"取放闭环：{pp_audit['phases']} 相位 / {pp_audit['duration_s']} s / "
          f"{pp_audit['frame_count']} 帧 / {pp_audit['events']} 事件 / "
          f"{pp_audit['cargo_states']} 货箱状态，最紧层位 {pp_audit['tightest_layer']} "
          f"余量 {pp_audit['min_frame_reach_margin_mm']:.2f} mm，门控 "
          f"{pp_audit['gate_prerequisites']}")
    for item, old, new, why in r2_compare_table(spec):
        print(f"  {item}：{old} → {new}（{why}）")
    print("AGV-A03-R2 落地模型载货姿态控制适配层自检通过")
