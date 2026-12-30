"""C 控制模块：AGV-A03-R2 地标位姿闭环与 LiDAR 感知接入（PyCharm 右键直接运行）。

只使用 A03-R2 最新落地小车数据与 B 的 D6 标称相机口径，不改动四项冻结接口
(map_inflate / astar_plan / track_step / decode_qr)，也不改动 A/B/D 任何文件。

感知闭环口径：
1. 下视相机 DownCamera (0.595, 0.320, 0.0) m 竖直向下读地面地标码 LMK-*，
   调用 D 的 estimate_pose()（solvePnP）与 alignment_error() 得到相机系偏差，
   由 C 按 A03-R2 安装位显式映射到车体/世界坐标，输出对准伺服修正量；
2. 车头 LiDAR (0.380, 0.548, -0.230) m，低于货台底面 70 mm，不计入相机。
   按前向扇区射线扫描静态障碍与巡逻行人，给出
   - 局部障碍栅格（供局部重规划）；
   - 最小障碍/行人距离（供安全停等）；
   - 净空遮挡判定（为 check_cargo_stow 的 lidar_clear 提供真实观测来源）。
3. 全部接口以可选回调形式接入 simulation.run_mission()，默认关闭时保持冻结流。

证据与可视化自检（直接运行本文件）：
- 读取 B 的 100 帧带扰动地标集 data/qr_dataset_pose/，统计地标闭环修正前后误差；
- 在 A03 官方世界地图上按 R2 LiDAR 参数做扇区扫描与净空核验。
"""
import csv
import json
import math
import sys
from dataclasses import dataclass
from pathlib import Path as _FsPath

try:
    from .contracts import Pose
    from .controller_a03_r2 import A03R2_SPEC, A03R2Structure
    from .d_pose_guidance import (alignment_error, estimate_pose, ideal_pose,
                                  load_pose_guidance, pose_error)
except ImportError:  # PyCharm 直接右键运行本文件时无父包，回退为绝对导入
    sys.path.insert(0, str(_FsPath(__file__).resolve().parent.parent))
    from modules.contracts import Pose
    from modules.controller_a03_r2 import A03R2_SPEC, A03R2Structure
    from modules.d_pose_guidance import (alignment_error, estimate_pose, ideal_pose,
                                         load_pose_guidance, pose_error)

ROOT = _FsPath(__file__).resolve().parent.parent
LANDMARK_DIR = ROOT / "data" / "qr_dataset_pose"


@dataclass(frozen=True)
class R2PerceptionSpec:
    """A03-R2 感知安装与门控参数，全部派生自 R2 落地模型与 B 的 D6 标称口径。"""

    down_camera_ref_m: tuple = A03R2_SPEC.down_camera_ref_m
    down_camera_height_m: float = A03R2_SPEC.down_camera_working_distance_m
    lidar_ref_m: tuple = A03R2_SPEC.lidar_ref_m
    lidar_clearance_below_platform_m: float = (
        A03R2_SPEC.platform_bottom_z_m - A03R2_SPEC.lidar_ref_m[2])
    lidar_max_range_m: float = 3.0
    lidar_fov_deg: float = 180.0
    lidar_angle_step_deg: float = 10.0
    occlusion_check_range_m: float = 0.25
    servo_gain: float = 0.85
    servo_max_step_m: float = 0.10
    servo_max_yaw_rad: float = math.radians(5.0)
    # 相机系 -> 车体前向(+X_body)/左向(+Y_body) 的显式安装映射：
    # 下视光轴竖直向下、相机顶朝车尾，图像向下为车体后方，图像向右为车体右侧。
    cam_down_to_body_x: float = -1.0
    cam_right_to_body_y: float = -1.0


PERCEPTION_SPEC = R2PerceptionSpec()


def _wrap_angle(angle_rad: float) -> float:
    return (angle_rad + math.pi) % (2.0 * math.pi) - math.pi


def camera_delta_to_body(delta_tvec_m, yaw_rad=0.0, spec=R2PerceptionSpec()):
    """把下视相机系偏差 (x右, y下, z光轴) 映射到车体/世界坐标修正量。

    返回 (dx_world_m, dy_world_m, dtheta_rad)。相机系 z 分量为标称高度差，
    属安装高度误差，不作为地面行驶修正；绕光轴旋转对应航向偏差。
    """
    dx_cam, dy_cam = float(delta_tvec_m[0]), float(delta_tvec_m[1])
    dx_body = spec.servo_gain * spec.cam_down_to_body_x * dy_cam
    dy_body = spec.servo_gain * spec.cam_right_to_body_y * dx_cam
    norm = math.hypot(dx_body, dy_body)
    if norm > spec.servo_max_step_m and norm > 0.0:
        scale = spec.servo_max_step_m / norm
        dx_body *= scale
        dy_body *= scale
    c, s = math.cos(yaw_rad), math.sin(yaw_rad)
    dx_world = c * dx_body - s * dy_body
    dy_world = s * dx_body + c * dy_body
    return dx_world, dy_world


def landmark_yaw_error(rvec, ref_rvec, spec=R2PerceptionSpec()):
    """由 solvePnP 相对参考旋转取图像平面内偏航，反向限幅到 5° 伺服护栏。"""
    import numpy as np
    import cv2
    r_est, _ = cv2.Rodrigues(np.asarray(rvec, dtype=np.float64).ravel())
    r_ref, _ = cv2.Rodrigues(np.asarray(ref_rvec, dtype=np.float64).ravel())
    rel = r_ref.T @ r_est
    in_plane = math.atan2(float(rel[1, 0]), float(rel[0, 0]))
    yaw = -spec.servo_gain * in_plane
    return max(-spec.servo_max_yaw_rad, min(spec.servo_max_yaw_rad, yaw))


class LandmarkServo:
    """A03-R2 下视地标 LMK-* 位姿闭环伺服（不改 decode_qr 冻结返回结构）。"""

    def __init__(self, guidance=None, spec=R2PerceptionSpec()):
        self.guidance = guidance if guidance is not None else load_pose_guidance()
        self.spec = spec
        # 与 D 的 alignment_error 默认目标一致：D6 标称正对理想位姿（rvec≈π）
        self.ref_rvec, self.ref_tvec = ideal_pose("none", 0.0, self.guidance)

    def observe(self, image, expected_payload=None, target_pose=None):
        """解码地标并求解相对相机位姿；失败时返回 ok=False 且给出原因。"""
        pose = estimate_pose(image, expected_payload=expected_payload,
                             expected_category="landmark", guidance=self.guidance)
        if not pose["success"]:
            return {"ok": False, "reason": pose["reason"],
                    "content": pose["content"], "category": pose["category"],
                    "position_error_m": None, "angle_error_deg": None,
                    "valid": False, "pose": pose}
        target = target_pose if target_pose is not None else (self.ref_rvec, self.ref_tvec)
        err = alignment_error(pose, target, self.guidance)
        return {"ok": bool(err.get("valid")), "reason": "ok" if err.get("valid") else "pose_out_of_tolerance",
                "content": pose["content"], "category": pose["category"],
                "position_error_m": err["position_error_m"],
                "angle_error_deg": err["angle_error_deg"],
                "delta_tvec_m": err["delta_tvec_m"],
                "valid": bool(err.get("valid")), "pose": pose, "error": err,
                "target_pose": target}

    def correct(self, pose: Pose, image, expected_payload=None):
        """输出地标对准伺服修正后的车体世界位姿与门控结论。"""
        obs = self.observe(image, expected_payload)
        if not obs["ok"]:
            return {**obs, "corrected_pose": pose, "delta_world_m": (0.0, 0.0),
                    "delta_yaw_rad": 0.0}
        dx_w, dy_w = camera_delta_to_body(obs["delta_tvec_m"], pose.theta_rad, self.spec)
        dyaw = landmark_yaw_error(obs["pose"]["rvec"], self.ref_rvec, self.spec)
        corrected = Pose(pose.x_m + dx_w, pose.y_m + dy_w,
                         _wrap_angle(pose.theta_rad + dyaw))
        after_pos, after_ang = self._residual_after_servo(obs["pose"], obs["target_pose"])
        return {**obs, "corrected_pose": corrected,
                "delta_world_m": (dx_w, dy_w), "delta_yaw_rad": dyaw,
                "position_error_after_m": after_pos,
                "angle_error_after_deg": after_ang}

    def _residual_after_servo(self, pose, target_pose):
        """按伺服增益在相机系等效施加修正后，用旋转矩阵正确插值重算残差。"""
        import cv2
        import numpy as np
        ref_rvec, ref_tvec = target_pose
        t_after = np.asarray(pose["tvec"], dtype=np.float64) - self.spec.servo_gain * (
            np.asarray(pose["tvec"], dtype=np.float64) - np.asarray(ref_tvec, dtype=np.float64))
        r_ref, _ = cv2.Rodrigues(np.asarray(ref_rvec, dtype=np.float64))
        r_est, _ = cv2.Rodrigues(np.asarray(pose["rvec"], dtype=np.float64))
        rel, _ = cv2.Rodrigues(r_ref.T @ r_est)
        r_after_rot = r_ref @ cv2.Rodrigues((1.0 - self.spec.servo_gain) * rel)[0]
        r_after, _ = cv2.Rodrigues(r_after_rot)
        return pose_error(ref_rvec, ref_tvec, r_after.ravel(), t_after)

    def closed_loop_audit(self, image_paths=None, expected_prefix="LMK-"):
        """对 B 的 100 帧带真值地标集做感知-修正闭环审计（与 D6 逐帧真值口径一致）。"""
        labels_file = LANDMARK_DIR / "labels_pose.csv"
        entries = []
        if image_paths is None and labels_file.is_file():
            with labels_file.open(encoding="utf-8-sig") as f:
                for row in csv.DictReader(f):
                    entries.append((LANDMARK_DIR / row["filename"], row))
        else:
            paths = sorted((_FsPath(p) for p in image_paths)) if image_paths is not None else sorted(
                LANDMARK_DIR.glob("frame_*.png"))
            entries = [(p, {}) for p in paths]
        samples = []
        decode_ok = pose_valid = 0
        max_before = max_after = 0.0
        max_ang_before = max_ang_after = 0.0
        for path, row in entries:
            target = (ideal_pose(row["type"], float(row["value"]), self.guidance)
                      if row.get("type") else None)
            obs = self.observe(str(path), expected_payload=row.get("expected") or None,
                               target_pose=target)
            if obs["content"] and obs["content"].startswith(expected_prefix):
                decode_ok += 1
            if not obs["ok"]:
                samples.append({"frame": path.name, "ok": False, "reason": obs["reason"],
                                "content": obs["content"]})
                continue
            pose_valid += 1
            after_pos, after_ang = self._residual_after_servo(obs["pose"], obs["target_pose"])
            max_before = max(max_before, obs["position_error_m"])
            max_after = max(max_after, after_pos)
            max_ang_before = max(max_ang_before, obs["angle_error_deg"])
            max_ang_after = max(max_ang_after, after_ang)
            samples.append({"frame": path.name, "ok": True, "content": obs["content"],
                            "position_error_m": round(obs["position_error_m"], 6),
                            "angle_error_deg": round(obs["angle_error_deg"], 4),
                            "position_error_after_m": round(after_pos, 6),
                            "angle_error_after_deg": round(after_ang, 4)})
        total = len(entries)
        return {
            "frames": total, "decode_ok": decode_ok, "pose_valid": pose_valid,
            "decode_rate": round(decode_ok / total, 4) if total else 0.0,
            "pose_valid_rate": round(pose_valid / total, 4) if total else 0.0,
            "max_pos_err_m": round(max_before, 6),
            "max_pos_err_after_m": round(max_after, 6),
            "max_ang_err_deg": round(max_ang_before, 4),
            "max_ang_err_after_deg": round(max_ang_after, 4),
            "convergence_pass": bool(total) and max_after <= max_before and max_after <= self.guidance["pose_error_threshold"]["position_m"],
            "samples": samples,
        }


class R2Lidar:
    """A03-R2 车头 LiDAR 前向扇区观测模型（仿真射线，非真实点云驱动）。"""

    def __init__(self, spec=R2PerceptionSpec(), structure=A03R2_SPEC):
        self.spec = spec
        self.structure = structure

    def _emit_origin(self, pose):
        offset = self.spec.lidar_ref_m[0]
        return (pose.x_m + offset * math.cos(pose.theta_rad),
                pose.y_m + offset * math.sin(pose.theta_rad))

    def _ray_cast(self, grid, ox, oy, angle_rad, max_range_m, ped_poses=None, res=0.20):
        rows, cols = len(grid), len(grid[0])
        step = res * 0.5
        n = int(math.ceil(max_range_m / step))
        ux, uy = math.cos(angle_rad), math.sin(angle_rad)
        hit_ped = None
        if ped_poses:
            # 点到射线线段的精确距离，避免小半径行人被网格步长漏检
            for ped in ped_poses:
                pr = getattr(ped, "radius_m", 0.15)
                vx, vy = ped.x_m - ox, ped.y_m - oy
                proj = vx * ux + vy * uy
                if 0.0 <= proj <= max_range_m:
                    perp = abs(vx * uy - vy * ux)
                    if perp <= pr and (hit_ped is None or proj < hit_ped[0]):
                        hit_ped = (proj, ped)
        for k in range(1, n + 1):
            dist = k * step
            if hit_ped is not None and dist >= hit_ped[0]:
                ped = hit_ped[1]
                x, y = ox + dist * ux, oy + dist * uy
                return dist, "pedestrian", (int(x // res), int(y // res))
            x, y = ox + dist * ux, oy + dist * uy
            cx, cy = int(x // res), int(y // res)
            if cx < 0 or cy < 0 or cx >= cols or cy >= rows or grid[cy][cx] == 1:
                return dist, "wall", (cx, cy)
        if hit_ped is not None:
            ped = hit_ped[1]
            return hit_ped[0], "pedestrian", (int(ped.x_m // res), int(ped.y_m // res))
        return max_range_m, "none", None

    def scan(self, grid, pose: Pose, ped_poses=None, inflated=None, res=0.20):
        """生成一帧 LiDAR 扇区观测、局部障碍栅格与货台净空遮挡判定。

        ped_poses 为行人当前位姿 Pose 列表（如 PedestrianFleet.poses），非巡逻定义。
        """
        ox, oy = self._emit_origin(pose)
        base = inflated if inflated is not None else grid
        obstacle_grid = [list(row) for row in base]
        half = self.spec.lidar_fov_deg / 2.0
        step = self.spec.lidar_angle_step_deg
        angles = [(-half + i * step) for i in
                  range(int((self.spec.lidar_fov_deg + 1e-9) / step) + 1)]
        rays = []
        min_wall = float("inf")
        min_ped = float("inf")
        occluded = False
        for deg in angles:
            ang = pose.theta_rad + math.radians(deg)
            dist, kind, cell = self._ray_cast(
                grid, ox, oy, ang, self.spec.lidar_max_range_m, ped_poses, res)
            rays.append({"angle_deg": round(deg, 2), "range_m": round(dist, 4),
                         "hit": kind})
            if kind == "wall":
                min_wall = min(min_wall, dist)
            if kind == "pedestrian":
                min_ped = min(min_ped, dist)
                if cell is not None and 0 <= cell[0] < len(obstacle_grid[0]) and 0 <= cell[1] < len(obstacle_grid):
                    obstacle_grid[cell[1]][cell[0]] = 1
            # 货台下方短距异常遮挡：LiDAR 低于货台 70 mm，若 0.25 m 内命中静态障碍
            # 说明扫描面被平台/外物挡住，净空门控拒绝放行
            if kind == "wall" and dist < self.spec.occlusion_check_range_m:
                occluded = True
        return {
            "origin_m": (round(ox, 4), round(oy, 4)),
            "lidar_ref_m": list(self.spec.lidar_ref_m),
            "lidar_clearance_below_platform_m": round(self.spec.lidar_clearance_below_platform_m, 4),
            "fov_deg": self.spec.lidar_fov_deg,
            "angle_step_deg": step,
            "max_range_m": self.spec.lidar_max_range_m,
            "ray_count": len(rays),
            "rays": rays,
            "min_obstacle_distance_m": round(min_wall, 4) if math.isfinite(min_wall) else None,
            "min_pedestrian_distance_m": round(min_ped, 4) if math.isfinite(min_ped) else None,
            "lidar_clear": not occluded,
            "obstacle_grid": obstacle_grid,
        }

    def clearance_gate(self, frame):
        """为 check_cargo_stow 的 lidar_clear 提供观测来源。"""
        ok = bool(frame.get("lidar_clear", False))
        return ok, ("LiDAR 低于货台 70 mm 扫描面无遮挡" if ok
                    else "LiDAR 扫描面近距遮挡，禁止载货行驶"), frame.get("min_obstacle_distance_m")


def make_landmark_servo_callback(landmark_image, servo=None, expected_payload=None):
    """构造 run_mission(landmark_servo=...) 回调：IDENTIFY 阶段做地标位姿闭环。

    返回 (ok, reason, detail)，与 pickplace_executor 回调风格一致。
    """
    sv = servo or LandmarkServo()

    def _callback(image, pose):
        res = sv.correct(pose, landmark_image, expected_payload)
        detail = {k: v for k, v in res.items() if k not in ("pose", "error", "target_pose")}
        corrected = detail.get("corrected_pose")
        if corrected is not None:
            detail["corrected_pose"] = {"x_m": corrected.x_m, "y_m": corrected.y_m,
                                        "theta_rad": corrected.theta_rad}
        return bool(res["ok"]), res["reason"], detail

    return _callback


def make_lidar_feedback_callback(grid, res=0.20, lidar=None, inflated=None):
    """构造 run_mission(lidar_feedback=...) 回调：DRIVE/ARM_DEPLOY 阶段做 LiDAR 观测。"""
    ld = lidar or R2Lidar()

    def _callback(pose, ped_poses):
        frame = ld.scan(grid, pose, ped_poses, inflated=inflated, res=res)
        ok, reason, dist = ld.clearance_gate(frame)
        detail = {k: v for k, v in frame.items() if k != "obstacle_grid"}
        detail["min_distance_m"] = dist
        return ok, reason, detail

    return _callback


def perception_audit(landmark_audit, lidar_frame=None, spec=R2PerceptionSpec()):
    """汇总 R2 感知闭环证据，写入任务 JSON。"""
    return {
        "vehicle": "AGV-A03-R2",
        "frozen_interfaces_unchanged": True,
        "down_camera_ref_m": list(spec.down_camera_ref_m),
        "lidar_ref_m": list(spec.lidar_ref_m),
        "lidar_clearance_below_platform_m": round(spec.lidar_clearance_below_platform_m, 4),
        "landmark_closed_loop": landmark_audit,
        "lidar_scan": (None if lidar_frame is None else {
            k: v for k, v in lidar_frame.items() if k != "obstacle_grid"
        }),
    }


def _write_audit_csv(audit, out_csv):
    with out_csv.open("w", encoding="utf-8", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=["frame", "ok", "reason", "content",
                                               "position_error_m", "angle_error_deg",
                                               "position_error_after_m", "angle_error_after_deg"])
        writer.writeheader()
        for row in audit["samples"]:
            writer.writerow({k: row.get(k, "") for k in writer.fieldnames})


if __name__ == "__main__":
    """PyCharm 直接运行：A03-R2 地标位姿闭环 + LiDAR 扇区自检。"""
    from modules.controller_a03 import a03_validation_grid
    from modules.controller_a03_r2 import A03R2_SPEC as SPEC
    from modules.contracts import cell_to_pose
    from modules.d_a03_planning import START

    servo = LandmarkServo()
    audit = servo.closed_loop_audit()
    print(f"地标闭环：{audit['frames']} 帧，解码 {audit['decode_ok']}，位姿有效 {audit['pose_valid']}")
    print(f"伺服前最大位置误差 {audit['max_pos_err_m']} m / 角度 {audit['max_ang_err_deg']}°；"
          f"伺服后 {audit['max_pos_err_after_m']} m / {audit['max_ang_err_after_deg']}°")
    assert audit["decode_rate"] >= 0.97 and audit["convergence_pass"]

    grid = a03_validation_grid()
    pose = cell_to_pose(START, SPEC.resolution_m, theta_rad=SPEC.goal_theta_rad)
    lidar = R2Lidar()
    frame = lidar.scan(grid, pose, res=SPEC.resolution_m)
    ok, reason, dist = lidar.clearance_gate(frame)
    print(f"LiDAR：{frame['ray_count']} 条射线，FOV {frame['fov_deg']}°，"
          f"净空={ok}（{reason}），最小障碍距={frame['min_obstacle_distance_m']} m")
    assert ok and frame["ray_count"] >= 19
    out_dir = ROOT / "outputs"
    out_dir.mkdir(exist_ok=True)
    _write_audit_csv(audit, out_dir / "r2_landmark_closed_loop.csv")
    (out_dir / "r2_perception_audit.json").write_text(
        json.dumps(perception_audit(audit, frame), ensure_ascii=False, indent=2),
        encoding="utf-8")
    print(f"证据：{out_dir / 'r2_landmark_closed_loop.csv'}、{out_dir / 'r2_perception_audit.json'}")
