"""B 负责扩展传感器、A04 标定/码校验/执行器及图像扰动测试。"""
import json
import unittest
from pathlib import Path

import numpy as np

from modules.contracts import Velocity, Pose
from modules.actuator import (A04Actuator, a04_actuator_spec, limit_velocity,
                              load_a04_actuator_spec, velocity_to_wheels,
                              wheels_to_velocity)
from modules.image_disturbance import disturb_image
from modules.sensor_model import (ForkContentGate, a04_camera_envelope_audit,
                                  a04_camera_roles, a04_spec, camera_for_payload,
                                  cargo_camera_geometry, cargo_code_corners_mm,
                                  down_camera_geometry, layer_code_corners_mm,
                                  layer_scan_geometry, load_sensor_spec,
                                  lower_camera_calibration, obstacle_detected,
                                  detect_obstacles, perturb_image,
                                  verify_cargo_identity, verify_code,
                                  verify_fork_code, verify_landmark_code,
                                  verify_layer_code, _load_laser_params)

ROOT = Path(__file__).resolve().parents[1]


def _render_view(payload, corners_px):
    """用 B 的 A04 数据集渲染器生成 640×480 相机视图（测试共用）。"""
    from tools.generate_b_a04_dataset import render_view
    return render_view(payload, corners_px, 640, 480)


def _blank_grid(size=20):
    return [[0] * size for _ in range(size)]


class ActuatorTests(unittest.TestCase):
    def test_limit(self):
        self.assertEqual(limit_velocity(Velocity(2, -3), 0.4, 1.2),
                         Velocity(0.4, -1.2))

    def test_limit_within_bounds(self):
        self.assertEqual(limit_velocity(Velocity(0.2, 0.5), 0.4, 1.2),
                         Velocity(0.2, 0.5))

    def test_wheels_roundtrip(self):
        cmd = Velocity(0.2, 0.8)
        left, right = velocity_to_wheels(cmd, 0.16)
        self.assertAlmostEqual(wheels_to_velocity(left, right, 0.16).v_mps, 0.2)
        self.assertAlmostEqual(wheels_to_velocity(left, right, 0.16).omega_radps, 0.8)


class ImageDisturbanceTests(unittest.TestCase):
    def setUp(self):
        self.base = np.full((300, 300), 128, dtype=np.uint8)
        self.base[100:200, 100:200] = 255

    def test_brightness_darkens_and_brightens(self):
        dark = disturb_image(self.base, seed=1, brightness=0.6)
        bright = disturb_image(self.base, seed=1, brightness=1.4)
        self.assertLess(dark.mean(), self.base.mean())
        self.assertGreater(bright.mean(), self.base.mean())

    def test_rotation_changes_image_and_keeps_shape(self):
        rotated = disturb_image(self.base, seed=1, angle_deg=20.0)
        self.assertEqual(rotated.shape, self.base.shape)
        self.assertFalse(np.array_equal(rotated, self.base))

    def test_blur_reduces_variance(self):
        noisy = self.base.copy()
        rng = np.random.default_rng(0)
        noisy = np.clip(noisy.astype(np.int16) + rng.integers(-40, 40, noisy.shape),
                        0, 255).astype(np.uint8)
        blurred = disturb_image(noisy, seed=0, blur_kernel=5)
        self.assertLess(blurred.std(), noisy.std())

    def test_seed_reproducible(self):
        a = disturb_image(self.base, seed=42, brightness=0.8, angle_deg=15, blur_kernel=3)
        b = disturb_image(self.base, seed=42, brightness=0.8, angle_deg=15, blur_kernel=3)
        self.assertTrue(np.array_equal(a, b))

    def test_input_unchanged(self):
        copy = self.base.copy()
        disturb_image(self.base, seed=1, brightness=0.7, angle_deg=10, blur_kernel=3)
        self.assertTrue(np.array_equal(self.base, copy))

    def test_perturb_image_compat(self):
        out = perturb_image(self.base, seed=1, brightness=0.9, angle_deg=5)
        self.assertEqual(out.shape, self.base.shape)

    def test_occlusion_whitens_center(self):
        occluded = disturb_image(self.base, seed=1, occlusion_px=40)
        h, w = self.base.shape[:2]
        self.assertTrue((occluded[h // 2, w // 2] == 255).all())

    def test_empty_image_raises(self):
        with self.assertRaises(ValueError):
            disturb_image(np.array([]), seed=1)


class ObstacleTests(unittest.TestCase):
    def test_clear_ahead(self):
        grid = _blank_grid()
        self.assertFalse(obstacle_detected(grid, (5, 5), 0.0, 0.5, 0.10))

    def test_obstacle_ahead(self):
        grid = _blank_grid()
        grid[5][10] = 1  # 正前方 +x 方向 5 格
        self.assertTrue(obstacle_detected(grid, (5, 5), 0.0, 1.0, 0.10))

    def test_obstacle_out_of_range(self):
        grid = _blank_grid()
        grid[5][18] = 1  # 13 格远，超出 0.5m(5格)
        self.assertFalse(obstacle_detected(grid, (5, 5), 0.0, 0.5, 0.10))

    def test_obstacle_behind_not_detected(self):
        grid = _blank_grid()
        grid[10][7] = 1  # 身后，扇形之外（放地图中央避免边界干扰）
        self.assertFalse(obstacle_detected(grid, (10, 10), 0.0, 0.5, 0.10))

    def test_obstacle_in_fov_side(self):
        grid = _blank_grid()
        grid[8][8] = 1  # 前方 45° 附近，在 ±60° 扇形内
        self.assertTrue(obstacle_detected(grid, (5, 5), 0.0, 0.6, 0.10))

    def test_pose_input(self):
        grid = _blank_grid()
        # Pose 换算为格坐标 (5.5,5.5)，正前方 ~0.5m 处铺一段障碍带确保命中
        for gy in (5, 6):
            for gx in (10, 11):
                grid[gy][gx] = 1
        pose = Pose(0.55, 0.55, 0.0)
        self.assertTrue(obstacle_detected(grid, pose, 0.0, 1.0, 0.10))

    def test_near_boundary_no_false_alarm(self):
        grid = _blank_grid()
        self.assertFalse(obstacle_detected(grid, (19, 5), 0.0, 0.5, 0.10))

    def test_grid_and_pose_coords_consistent(self):
        """同一位置用格坐标与 Pose(米坐标) 输入，检测结果应一致。"""
        grid = _blank_grid()
        grid[10][10] = 1  # 正前方障碍
        by_grid = obstacle_detected(grid, (5, 5), 0.0, 0.6, 0.10)
        pose = Pose(5.5 * 0.10, 5.5 * 0.10, 0.0)
        by_pose = obstacle_detected(grid, pose, 0.0, 0.6, 0.10)
        self.assertEqual(by_grid, by_pose)

    def test_params_loaded_from_json(self):
        """激光参数从 parameters.json 读取，改动后生效。"""
        lp = _load_laser_params()
        self.assertEqual(lp["ray_count"], 9)
        self.assertEqual(lp["fov_min_deg"], -60.0)
        self.assertEqual(lp["safe_distance_m"], 0.20)

    def test_laser_params_override(self):
        """传入 laser_params 可覆盖配置，射线数随之变化。"""
        grid = _blank_grid()
        custom = {"fov_min_deg": -30.0, "fov_max_deg": 30.0,
                  "ray_count": 3, "step_m": 0.05, "safe_distance_m": 0.20}
        info = detect_obstacles(grid, (5, 5), 0.0, 0.5, 0.10, custom)
        self.assertEqual(len(info["rays"]), 3)

    def test_danger_vs_normal_obstacle(self):
        """能区分普通障碍(0.5m)与危险障碍(<0.20m)。"""
        grid = _blank_grid()
        grid[5][10] = 1  # 距 (5,5) 约 0.5m
        far = detect_obstacles(grid, (5, 5), 0.0, 1.0, 0.10)
        self.assertTrue(far["hit"])
        self.assertFalse(far["danger"])
        grid[5][7] = 1  # 距 (5,5) 约 0.2m，危险
        near = detect_obstacles(grid, (5, 5), 0.0, 1.0, 0.10)
        self.assertTrue(near["hit"])
        self.assertTrue(near["danger"])
        self.assertLessEqual(near["min_dist_m"], 0.20 + 1e-9)


class A04LayerCameraCalibrationTests(unittest.TestCase):
    """B1：下层相机扫层口码标定（L1–L6 扫码位、俯角、斜距、FOV、景深、模块像素）。"""

    @classmethod
    def setUpClass(cls):
        cls.cal = lower_camera_calibration()
        cls.spec = a04_spec()

    def test_all_layers_geometry(self):
        for idx, layer in enumerate(("L1", "L2", "L3", "L4", "L5", "L6")):
            H = 300.0 * (idx + 1)
            g = self.cal["layers"][layer]
            self.assertEqual(g["layer_height_mm"], H)
            # 清单 §0.3：lift_scan = H + 20 − 490 = H − 470；落箱位再降 20
            self.assertAlmostEqual(g["lift_scan_mm"], H - 470.0)
            self.assertAlmostEqual(g["lift_release_mm"], H - 490.0)
            # 到位时下层相机 y = 486 + lift = H + 16
            self.assertAlmostEqual(g["lens_y_mm"], H + 16.0)
            self.assertAlmostEqual(g["vertical_offset_mm"], 16.0)
            self.assertAlmostEqual(g["horizontal_mm"], 270.0)
            self.assertAlmostEqual(g["slant_distance_mm"], 270.474, delta=0.01)
            self.assertAlmostEqual(g["pitch_down_deg"], 3.3913, delta=0.01)
            self.assertTrue(g["within_working_distance"])
            self.assertTrue(g["within_depth_of_field"])
            self.assertTrue(g["module_px_ok"])
            self.assertTrue(g["in_fov"], f"{layer} 码面四角应落在 640×480 视场内")
            for u, v in g["code_corners_px"]:
                self.assertTrue(0 <= u < 640 and 0 <= v < 480)

    def test_l6_nominal_values_from_doc(self):
        g = self.cal["layers"]["L6"]
        self.assertAlmostEqual(g["lift_scan_mm"], 1330.0)
        self.assertEqual(g["lens_y_mm"], 1816.0)
        self.assertAlmostEqual(g["slant_distance_mm"], 270.5, delta=0.05)
        self.assertAlmostEqual(g["pitch_down_deg"], 3.4, delta=0.05)
        self.assertTrue(0.15 <= g["slant_distance_mm"] / 1000.0 <= 0.50)

    def test_fov_dof_and_coverage(self):
        cam = self.spec["cameras"]["lower_layer_camera"]
        self.assertEqual(cam["resolution_px"], [640, 480])
        self.assertAlmostEqual(cam["hfov_deg"], 60.0)
        self.assertAlmostEqual(cam["vfov_deg"], 46.8264, places=3)
        self.assertEqual(cam["working_distance_m"], [0.15, 0.50])
        # 景深须覆盖 0.15–0.50 m 工作距离
        self.assertLessEqual(cam["dof_m"]["near_m"], 0.15)
        self.assertGreaterEqual(cam["dof_m"]["far_m"], 0.50)
        # FOV 在扫码距处的覆盖
        self.assertAlmostEqual(cam["coverage_at_scan_mm"]["horizontal"], 312.3, delta=0.2)
        self.assertAlmostEqual(cam["coverage_at_scan_mm"]["vertical"], 234.2, delta=0.2)
        # QR 数据区 65 mm（21 模块）→ 模块约 6.34 px ≥ 4 px
        self.assertEqual(cam["qr"]["data_side_mm"], 65.0)
        self.assertGreaterEqual(cam["qr"]["module_px_at_scan"], cam["qr"]["min_module_px"])

    def test_spec_layer_table_matches_computed_geometry(self):
        table = self.spec["cameras"]["lower_layer_camera"]["layers"]
        for layer, row in table.items():
            g = layer_scan_geometry(layer)
            self.assertAlmostEqual(row["lift_scan_mm"], g["lift_scan_mm"])
            self.assertAlmostEqual(row["lens_y_mm"], g["lens_y_mm"])
            self.assertAlmostEqual(row["slant_distance_mm"], g["slant_distance_mm"], delta=0.01)
            self.assertAlmostEqual(row["pitch_down_deg"], g["pitch_down_deg"], delta=0.01)
            self.assertEqual(row["in_fov"], g["in_fov"])


class A04CameraGeometryTests(unittest.TestCase):
    """B2/B3：新增相机几何、包络与三类码分工。"""

    def test_cargo_camera_rev2_flush_geometry(self):
        """A Rev.2：相机装在二级叉 (−263,537,0)，+X 正对料箱后向码面 195 mm。"""
        g = cargo_camera_geometry()
        cam = a04_spec()["cameras"]["inward_cargo_camera"]
        self.assertEqual(g["lens_mm"], [-263.0, 537.0, 0.0])
        self.assertEqual(g["target_center_mm"], [-68.0, 537.0, 0.0])
        self.assertAlmostEqual(g["distance_mm"], 195.0, delta=1e-6)
        self.assertAlmostEqual(g["yaw_inward_deg"], 0.0, delta=1e-6)
        self.assertAlmostEqual(g["pitch_down_deg"], 0.0, delta=1e-6)
        # 模块 6.77 px（旧斜视 5.07 px）；码面四角在视场内
        self.assertAlmostEqual(g["module_px_frontal"], 6.767, delta=0.01)
        self.assertGreaterEqual(g["module_px_frontal"], cam["qr"]["min_module_px"])
        self.assertTrue(g["in_fov"])
        for u, v in g["code_corners_px"]:
            self.assertTrue(0 <= u < 640 and 0 <= v < 480)
        # 码心取光轴高度 537（非料箱面中心 595），可见竖直范围 452.6..621.4
        self.assertEqual(g["visible_y_mm"], [452.6, 621.4])
        # 随叉平移：料箱在叉上任意叉位 0..670 距离恒 195 mm
        self.assertEqual(g["visible_fork_x_mm_range"], [0.0, 670.0])
        self.assertTrue(g["tote_on_fork_required"])
        # 全伸镜头 x=407，距层板前缘名义 93、前冲 75 后 18（>0 不碰）
        self.assertAlmostEqual(g["lens_x_at_fork_full_mm"], 407.0)
        self.assertAlmostEqual(g["shelf_clearance_mm"]["nominal"], 93.0)
        self.assertAlmostEqual(g["shelf_clearance_mm"]["overshoot_75"], 18.0)

    def test_down_camera_geometry(self):
        """A Rev.2 A5：镜头 (338,300,0)、h=0.30 m、外廓 670×418。"""
        g = down_camera_geometry()
        cam = a04_spec()["cameras"]["front_down_camera"]
        self.assertEqual(g["lens_mm"], [338.0, 300.0, 0.0])
        self.assertAlmostEqual(g["lens_height_m"], 0.30)
        self.assertAlmostEqual(g["pitch_down_deg"], 90.0)
        self.assertAlmostEqual(g["hfov_deg"], 70.0)
        self.assertAlmostEqual(g["vfov_deg"], 55.413, delta=0.01)
        self.assertAlmostEqual(g["ground_cover_m"]["across"], 0.4201, delta=0.001)
        self.assertAlmostEqual(g["ground_cover_m"]["fore_aft"], 0.3151, delta=0.001)
        self.assertEqual(g["ground_footprint_mm"]["fore_aft"], [180.45, 495.55])
        self.assertEqual(g["ground_footprint_mm"]["lateral"], [-210.06, 210.06])
        # 最远角斜距 0.3987 m ≤ 0.50 m 工作距离上限
        self.assertAlmostEqual(g["max_corner_slant_m"], 0.3987, delta=0.001)
        self.assertLessEqual(g["max_corner_slant_m"], cam["working_distance_m"][1])
        # 地标码（数据区 100 mm、静区 4 模块、总边 138.1 mm）像素充足且在视场内
        self.assertAlmostEqual(g["qr_module_px_at_center"], 7.254, delta=0.01)
        self.assertAlmostEqual(g["qr_total_px_at_center"], 210.4, delta=0.5)
        self.assertTrue(g["qr_fits_fov"])
        self.assertEqual(cam["allowed_categories"], ["landmark"])

    def test_camera_roles_no_cross_talk(self):
        roles = a04_camera_roles()
        self.assertEqual(roles["lower_layer_camera"], ["shelf"])
        self.assertEqual(roles["inward_cargo_camera"], ["cargo"])
        self.assertEqual(roles["front_down_camera"], ["landmark"])
        self.assertEqual(roles["top_camera"], [])
        self.assertEqual(camera_for_payload("RACK-A1-L6"), "lower_layer_camera")
        self.assertEqual(camera_for_payload("AGV-BIN-001"), "inward_cargo_camera")
        self.assertEqual(camera_for_payload("LMK-A01"), "front_down_camera")
        self.assertIsNone(camera_for_payload("STN-A-L1-01"))
        self.assertIsNone(camera_for_payload("free text"))

    def test_camera_envelope_out_of_fork_tote_channel(self):
        """A Rev.2 包络：托台/车架相机在 670 运动包络外；载货相机随二级叉属运动体。"""
        audit = a04_camera_envelope_audit()
        self.assertTrue(audit["all_ok"])
        self.assertEqual(audit["min_clearance_mm"], 20.0)
        self.assertEqual(audit["swept_volume_mm"]["x"], [-310.0, 890.0])
        self.assertEqual(audit["stowed_envelope_mm"]["x"], [-318.0, 352.0])
        cams = audit["cameras"]
        self.assertAlmostEqual(cams["lower_layer_camera"]["clearance_to_fork_tote_swept_mm"], 47.0)
        self.assertAlmostEqual(cams["front_down_camera"]["clearance_to_fork_tote_swept_mm"], 158.0)
        self.assertAlmostEqual(cams["top_camera"]["clearance_to_fork_tote_swept_mm"], 89.36, delta=0.05)
        # 载货相机装在二级叉：属运动包络本体，改校核全伸到层板前缘净距
        cargo = cams["inward_cargo_camera"]
        self.assertTrue(cargo["part_of_swept_body"])
        self.assertEqual(cargo["clearance_to_fork_tote_swept_mm"], 0.0)
        self.assertFalse(cargo["outside_swept_volume"])
        self.assertEqual(cargo["full_extension_lens_x_mm"], 407.0)
        self.assertEqual(cargo["shelf_front_clearance_mm"], {"nominal": 93.0, "overshoot_75": 18.0})
        self.assertTrue(cargo["shelf_clearance_ok"])
        for name, item in cams.items():
            self.assertTrue(item["within_stowed_envelope"], name)
            self.assertTrue(item["ok"], name)
        # 下视相机在车头 x=338 ≤ 收拢前缘 352（含相机外廓 670×418）
        lens = cams["front_down_camera"]["lens_mm"]
        self.assertEqual(lens, [338.0, 300.0, 0.0])
        self.assertLessEqual(lens[0], 352.0)

    def test_code_placement_three_classes(self):
        spec = a04_spec()
        cp = spec["code_placement"]
        self.assertEqual(set(k for k in cp if k.endswith("-")),
                         {"LMK-", "RACK-", "AGV-BIN-"})
        self.assertEqual(cp["LMK-"]["category"], "landmark")
        self.assertEqual(cp["RACK-"]["category"], "shelf")
        self.assertEqual(cp["AGV-BIN-"]["category"], "cargo")
        # 货架码逐层中心 (480, H, −147)
        for idx, layer in enumerate(spec["baseline"]["layers"]):
            self.assertEqual(cp["RACK-"]["layer_centers_mm"][layer],
                             [480.0, 300.0 * (idx + 1), -147.0])
            corners = layer_code_corners_mm(layer)
            self.assertEqual(corners["center_mm"], [480.0, 300.0 * (idx + 1), -147.0])
        self.assertEqual(cargo_code_corners_mm()["center_mm"], [-68.0, 537.0, 0.0])
        # Rev.2 料箱后向码面：码心 y=537 在 Tote 后壁 y 490..700、z ±92 内，四角不越面
        corners = cargo_code_corners_mm()["corners_mm"]
        for x, y, z in corners:
            self.assertAlmostEqual(x, -68.0)
            self.assertTrue(490.0 <= y <= 700.0)
            self.assertTrue(-92.0 <= z <= 92.0)
        # 规格同步：层板深 500、对接容差 80 mm / 3°、叉 670（390+280）
        base = spec["baseline"]
        self.assertEqual(base["layer_depth_mm"], 500.0)
        self.assertEqual(base["fork_stroke_mm"], 670.0)
        self.assertEqual(base["fork_stages_mm"], [390.0, 280.0])
        self.assertEqual(base["docking_distance_tol_mm"], 80.0)
        self.assertEqual(base["docking_heading_tol_deg"], 3.0)
        # 只有 AGV-BIN- 是投递目标；层口码只作对准/校验
        self.assertEqual(cp["AGV-BIN-"]["reader"], "inward_cargo_camera")
        self.assertEqual(cp["RACK-"]["reader"], "lower_layer_camera")
        self.assertEqual(cp["LMK-"]["reader"], "front_down_camera")
        self.assertIn("不串码", cp["no_cross_talk"])


class A04ForkContentCheckTests(unittest.TestCase):
    """B4：伸叉前 success && content == 目标格口码 校验与错码/未检测/不在扫码位标志。"""

    @classmethod
    def setUpClass(cls):
        cls.geom6 = layer_scan_geometry("L6")
        cls.img_l6 = _render_view("RACK-A1-L6", cls.geom6["code_corners_px"])
        cls.img_l5 = _render_view("RACK-A1-L5", cls.geom6["code_corners_px"])
        cls.img_cargo_at_layer = _render_view("AGV-BIN-001", cls.geom6["code_corners_px"])
        cls.blank = np.full((480, 640, 3), 255, np.uint8)

    def test_pass_at_scan_position(self):
        res = verify_fork_code(self.img_l6, "RACK-A1-L6", layer="L6", lift_mm=1330.0)
        self.assertTrue(res["ok"])
        self.assertEqual(res["reason"], "ok")
        self.assertEqual(res["content"], "RACK-A1-L6")
        self.assertEqual(res["category"], "shelf")
        self.assertTrue(res["qr_success"])
        self.assertTrue(res["in_scan_position"])
        self.assertTrue(res["position_checked"])
        self.assertEqual(res["required_lift_mm"], 1330.0)
        for flag in ("wrong_code", "not_detected", "not_at_scan_position",
                     "category_mismatch", "camera_role_mismatch"):
            self.assertFalse(res["flags"][flag], flag)

    def test_layer_scan_position_boundary(self):
        # 容差 ±5 mm：1335 通过，1336 判不在扫码位
        self.assertTrue(verify_fork_code(self.img_l6, "RACK-A1-L6",
                                         layer="L6", lift_mm=1335.0)["ok"])
        res = verify_fork_code(self.img_l6, "RACK-A1-L6", layer="L6", lift_mm=1336.0)
        self.assertFalse(res["ok"])
        self.assertTrue(res["not_at_scan_position"])
        self.assertEqual(res["reason"], "not_at_scan_position")
        self.assertFalse(res["allow_fork"] if "allow_fork" in res else False)

    def test_not_at_scan_position_blocks_before_decode(self):
        # 未升到扫码位（如刚停车 lift=0）直接禁止伸叉，且不进入解码
        res = verify_fork_code(self.img_l6, "RACK-A1-L6", layer="L6", lift_mm=0.0,
                               decode_fn=lambda _img: (_ for _ in ()).throw(AssertionError("不应解码")))
        self.assertFalse(res["ok"])
        self.assertTrue(res["not_at_scan_position"])
        self.assertEqual(res["reason"], "not_at_scan_position")
        self.assertIsNone(res["content"])
        self.assertFalse(res["qr_success"])
        # 显式 at_scan_position=False 同样拒绝
        res2 = verify_fork_code(self.img_l6, "RACK-A1-L6", at_scan_position=False)
        self.assertTrue(res2["not_at_scan_position"])

    def test_wrong_code_flag(self):
        res = verify_fork_code(self.img_l5, "RACK-A1-L6", layer="L6", lift_mm=1330.0)
        self.assertFalse(res["ok"])
        self.assertTrue(res["wrong_code"])
        self.assertEqual(res["reason"], "wrong_code")
        self.assertEqual(res["content"], "RACK-A1-L5")
        self.assertEqual(res["category"], "shelf")
        self.assertFalse(res["not_detected"])
        self.assertFalse(res["category_mismatch"])

    def test_not_detected_flag(self):
        res = verify_fork_code(self.blank, "RACK-A1-L6", layer="L6", lift_mm=1330.0)
        self.assertFalse(res["ok"])
        self.assertTrue(res["not_detected"])
        self.assertFalse(res["wrong_code"])
        self.assertIn(res["reason"], ("not_detected", "decode_failed"))
        self.assertFalse(res["qr_success"])

    def test_category_mismatch_no_cross_talk(self):
        # 层口相机读到了货物码（串码）→ category_mismatch，不因内容被误放行
        res = verify_fork_code(self.img_cargo_at_layer, "AGV-BIN-001",
                               layer="L6", lift_mm=1330.0)
        self.assertFalse(res["ok"])
        self.assertTrue(res["category_mismatch"])
        self.assertEqual(res["reason"], "category_mismatch")
        self.assertEqual(res["category"], "cargo")

    def test_camera_role_mismatch(self):
        res = verify_fork_code(self.img_l6, "RACK-A1-L6", expected_category="cargo",
                               camera="lower_layer_camera", at_scan_position=True)
        self.assertFalse(res["ok"])
        self.assertTrue(res["camera_role_mismatch"])
        self.assertEqual(res["reason"], "camera_role_mismatch")

    def test_empty_expected(self):
        res = verify_fork_code(self.img_l6, "", at_scan_position=True)
        self.assertFalse(res["ok"])
        self.assertEqual(res["reason"], "empty_expected")

    def test_decode_failure_reasons_not_counted_as_wrong_code(self):
        for reason in ("not_detected", "decode_failed"):
            res = verify_code(self.blank, "RACK-A1-L6", decode_fn=lambda _img, r=reason: {
                "success": False, "content": None, "reason": r})
            self.assertTrue(res["not_detected"])
            self.assertFalse(res["wrong_code"])
            self.assertEqual(res["reason"], reason)

    def test_gate_counts_failures_and_blocks_fork(self):
        gate = ForkContentGate("RACK-A1-L6")
        self.assertEqual(gate.max_failures, 3)
        res = None
        for attempt in range(1, 4):
            res = gate.evaluate(self.img_l5, layer="L6", lift_mm=1330.0)
            self.assertFalse(res["allow_fork"])
            self.assertEqual(res["failures"], attempt)
            self.assertEqual(res["safe_stop_required"], attempt >= 3)
        self.assertTrue(res["safe_stop_required"])
        # 不在扫码位也计一次失败
        res = gate.evaluate(self.img_l6, layer="L6", lift_mm=0.0)
        self.assertTrue(res["not_at_scan_position"])
        self.assertFalse(res["allow_fork"])
        # 通过后清零并允许伸叉
        gate2 = ForkContentGate("RACK-A1-L6")
        gate2.evaluate(self.img_l5, layer="L6", lift_mm=1330.0)
        ok_res = gate2.evaluate(self.img_l6, layer="L6", lift_mm=1330.0)
        self.assertTrue(ok_res["allow_fork"])
        self.assertEqual(ok_res["failures"], 0)
        self.assertFalse(ok_res["safe_stop_required"])

    def test_verify_layer_code_alias(self):
        res = verify_layer_code(self.img_l6, "RACK-A1-L6", layer="L6", lift_mm=1330.0)
        self.assertTrue(res["ok"])

    def test_cargo_identity_camera(self):
        g = cargo_camera_geometry()
        img = _render_view("AGV-BIN-001", g["code_corners_px"])
        ok = verify_cargo_identity(img, "AGV-BIN-001", fork_x_mm=0.0)
        self.assertTrue(ok["ok"])
        self.assertTrue(ok["cargo_in_view"])
        self.assertEqual(ok["category"], "cargo")
        self.assertEqual(ok["content"], "AGV-BIN-001")
        # A Rev.2：相机随二级叉，料箱在叉上任意叉位 0..670 均在视场
        for fx in (100.0, 670.0):
            at_fork = verify_cargo_identity(img, "AGV-BIN-001", fork_x_mm=fx)
            self.assertTrue(at_fork["ok"], fx)
            self.assertTrue(at_fork["cargo_in_view"])
        # 落箱后料箱留在层板（不在叉上）→ 脱离视场
        off = verify_cargo_identity(img, "AGV-BIN-001", fork_x_mm=0.0, tote_on_fork=False)
        self.assertFalse(off["ok"])
        self.assertEqual(off["reason"], "cargo_not_in_view")
        self.assertFalse(off["cargo_in_view"])
        # 叉位超出 0..670 行程 → 不在视场
        out = verify_cargo_identity(img, "AGV-BIN-001", fork_x_mm=700.0)
        self.assertFalse(out["ok"])
        self.assertEqual(out["reason"], "cargo_not_in_view")
        # 错码
        wrong = verify_cargo_identity(img, "AGV-BIN-002", fork_x_mm=0.0)
        self.assertFalse(wrong["ok"])
        self.assertTrue(wrong["wrong_code"])

    def test_landmark_camera(self):
        ok = verify_landmark_code(None, "LMK-A01", decode_fn=lambda _img: {
            "success": True, "content": "LMK-A01", "reason": "ok"})
        self.assertTrue(ok["ok"])
        self.assertEqual(ok["category"], "landmark")
        any_lmk = verify_landmark_code(None, None, decode_fn=lambda _img: {
            "success": True, "content": "LMK-G02", "reason": "ok"})
        self.assertTrue(any_lmk["ok"])
        self.assertEqual(any_lmk["content"], "LMK-G02")
        bad = verify_landmark_code(None, None, decode_fn=lambda _img: {
            "success": True, "content": "AGV-BIN-001", "reason": "ok"})
        self.assertFalse(bad["ok"])
        self.assertTrue(bad["category_mismatch"])


class A04ActuatorTests(unittest.TestCase):
    """B5：Lift_Y/Fork_X 行程、速度/加速度限幅、限位开关、防坠与急停状态。"""

    def test_spec_and_fallback(self):
        sp = a04_actuator_spec()
        self.assertEqual(sp["lift"]["travel_mm"], [-210.0, 1340.0])
        # Rev.2 放宽：−210..1340，覆盖 L1 落箱 −190 与叉唇让位位 −204（−180 旧值作废）
        self.assertEqual(sp["lift"]["doc_travel_mm"], [-210.0, 1340.0])
        # A Rev.2：Fork_X 670 = 两级 390+280；限速按 Rev.2 Motion 3 s/670 重标
        self.assertEqual(sp["fork"]["travel_mm"], [0.0, 670.0])
        self.assertEqual(sp["fork"]["doc_travel_mm"], [0.0, 670.0])
        self.assertEqual(sp["fork"]["limit_switch_extended_mm"], 670.0)
        self.assertEqual(sp["fork"]["stages_mm"], [390.0, 280.0])
        self.assertEqual(sp["fork"]["max_speed_mps"], 0.335)
        self.assertEqual(sp["fork"]["max_accel_mps2"], 0.335)
        self.assertEqual(sp["lift"]["max_speed_mps"], 0.3305)
        note = sp["lift"]["travel_note"]
        self.assertIn("L1 落箱位", note)
        self.assertIn("−210", note)
        self.assertIn("−204", note)
        self.assertIn("−180", note)
        self.assertIn("Rev.2", note)
        # 全伸梯形用时 3.0 s 与 Rev.2 Motion FORK 段一致
        d, v, a = 0.670, sp["fork"]["max_speed_mps"], sp["fork"]["max_accel_mps2"]
        self.assertAlmostEqual(d / v + v / a, 3.0, delta=1e-6)
        fb = load_a04_actuator_spec(ROOT / "no_such_spec.json")
        self.assertEqual(fb["lift"]["travel_mm"], [-210.0, 1340.0])
        self.assertEqual(fb["lift"]["doc_travel_mm"], [-210.0, 1340.0])
        self.assertEqual(fb["fork"]["travel_mm"], [0.0, 670.0])
        self.assertEqual(fb["fork"]["limit_switch_extended_mm"], 670.0)
        self.assertEqual(fb["fork"]["stages_mm"], [390.0, 280.0])

    def test_initial_status(self):
        act = A04Actuator()
        st = act.status()
        self.assertEqual(st["lift_mm"], 0.0)
        self.assertEqual(st["fork_mm"], 0.0)
        self.assertTrue(st["stowed"])
        self.assertTrue(st["allow_drive"])
        self.assertFalse(st["anti_fall_brake"])
        self.assertFalse(st["estop"])
        self.assertTrue(st["in_travel"])
        self.assertEqual(st["lift_travel_mm"], [-210.0, 1340.0])
        self.assertEqual(st["fork_travel_mm"], [0.0, 670.0])
        self.assertEqual(st["fork_stroke_mm"], 670.0)
        self.assertTrue(st["limit_switches"]["fork_retracted"])
        for key in ("lift_lower", "lift_upper", "fork_retracted", "fork_extended"):
            self.assertIn(key, st["limit_switches"])
        self.assertEqual(st["fork_stage_positions_mm"],
                         {"Stage1_X": 0.0, "Stage2_X_relative": 0.0, "Stage2_X_absolute": 0.0})
        self.assertFalse(st["fork_stage_limit_switches"]["stage1_extended"])
        self.assertFalse(st["fork_stage_limit_switches"]["stage2_extended"])

    def test_lift_lower_and_upper_limits(self):
        act = A04Actuator()
        res = None
        for _ in range(600):
            res = act.command_lift(-300.0, 0.05)   # 超下限，应钳位到 −210
            if res["limit_hit"]:
                break
        self.assertEqual(res["limit_hit"], "lower")
        self.assertTrue(res["clamped"])
        self.assertEqual(res["lift_mm"], -210.0)
        self.assertTrue(res["limit_switches"]["lift_lower"])
        self.assertIn("limit_lift_lower", act.status()["faults"])

        act2 = A04Actuator()
        for _ in range(600):
            res2 = act2.command_lift(2000.0, 0.05)  # 超上限，应钳位到 +1340
            if res2["limit_hit"]:
                break
        self.assertEqual(res2["limit_hit"], "upper")
        self.assertTrue(res2["clamped"])
        self.assertEqual(res2["lift_mm"], 1340.0)
        self.assertTrue(res2["limit_switches"]["lift_upper"])
        self.assertIn("limit_lift_upper", act2.status()["faults"])

    def test_l1_release_position_reachable(self):
        # L1 落箱位 −190 mm 与叉唇让位位 −204 mm 都在 −210 行程内（B5 原文 −180 会拒绝）
        act = A04Actuator()
        for _ in range(200):
            res = act.command_lift(-190.0, 0.05)
            if abs(act.lift_mm + 190.0) < 1e-9:
                break
        self.assertAlmostEqual(act.lift_mm, -190.0)
        self.assertFalse(res["clamped"])
        self.assertFalse(act.limit_switches()["lift_lower"])
        self.assertEqual(act.status()["faults"], [])
        act2 = A04Actuator()
        for _ in range(300):
            res2 = act2.command_lift(-204.0, 0.05)
            if abs(act2.lift_mm + 204.0) < 1e-9:
                break
        self.assertAlmostEqual(act2.lift_mm, -204.0)
        self.assertFalse(res2["clamped"])
        self.assertFalse(act2.limit_switches()["lift_lower"])
        self.assertEqual(act2.status()["faults"], [])

    def test_fork_limits(self):
        act = A04Actuator()
        for _ in range(400):
            res = act.command_fork(700.0, 0.05, gate_open=True)
            if res["limit_hit"]:
                break
        self.assertEqual(res["limit_hit"], "upper")
        self.assertTrue(res["clamped"])
        self.assertEqual(res["fork_mm"], 670.0)
        self.assertTrue(res["limit_switches"]["fork_extended"])
        self.assertIn("limit_fork_extended", act.status()["faults"])
        # 负目标钳位到 0，不产生反向位移
        act2 = A04Actuator()
        neg = act2.command_fork(-50.0, 0.05)
        self.assertTrue(neg["clamped"])
        self.assertEqual(neg["fork_mm"], 0.0)
        self.assertIn("limit_fork_retracted", act2.status()["faults"])

    def test_speed_and_accel_limits(self):
        dt = 0.05
        act = A04Actuator()
        prev_v = 0.0
        max_v = 0.0
        for _ in range(120):
            res = act.command_lift(1330.0, dt)
            v = res["velocity_mps"]
            self.assertLessEqual(abs(v), 0.3305 + 1e-6)
            self.assertLessEqual(abs(v - prev_v), 0.5 * dt + 1e-4)
            self.assertLessEqual(abs(res["accel_mps2"]), 0.5 + 1e-6)
            max_v = max(max_v, abs(v))
            prev_v = v
        self.assertGreater(max_v, 0.30)   # 确已加速到接近速度上限
        self.assertAlmostEqual(act.lift_mm, 1330.0, delta=1.0)

        act_f = A04Actuator()
        prev_vf = 0.0
        max_vf = 0.0
        steps = 0
        for _ in range(200):
            res = act_f.command_fork(670.0, dt, gate_open=True)
            vf = res["velocity_mps"]
            steps += 1
            self.assertLessEqual(abs(vf), 0.335 + 1e-6)
            self.assertLessEqual(abs(vf - prev_vf), 0.335 * dt + 1e-4)
            self.assertLessEqual(abs(res["accel_mps2"]), 0.335 + 1e-6)
            max_vf = max(max_vf, abs(vf))
            prev_vf = vf
            if abs(act_f.fork_mm - 670.0) < 1e-9 and abs(vf) < 1e-9:
                break
        self.assertGreater(max_vf, 0.30)
        self.assertAlmostEqual(act_f.fork_mm, 670.0, delta=1e-6)
        # 0→670 梯形约 3.0 s（对齐 A Rev.2 Motion FORK 段 4.0–7.0 s）
        self.assertAlmostEqual(steps * dt, 3.0, delta=0.15)

    def test_fork_670_from_c_not_clamped_no_fault(self):
        """验收：C 发 670 指令不被钳位、不报 E_ACTUATOR，到 670 限位开关不记故障。"""
        act = A04Actuator()
        first = act.command_fork(670.0, 0.05, gate_open=True)
        self.assertTrue(first["applied"])
        self.assertFalse(first["clamped"])
        self.assertIsNone(first["limit_hit"])
        self.assertEqual(first["rejected_reason"], None)
        steps, res = 1, first
        while not (abs(act.fork_mm - 670.0) < 1e-9 and abs(act.fork_speed_mps) < 1e-9):
            res = act.command_fork(670.0, 0.05, gate_open=True)
            steps += 1
            if steps > 300:
                break
        self.assertAlmostEqual(act.fork_mm, 670.0, delta=1e-6)
        self.assertFalse(res["clamped"])
        self.assertIsNone(res["limit_hit"])
        self.assertEqual(res["rejected_reason"], None)
        self.assertEqual(act.status()["faults"], [])
        self.assertTrue(act.limit_switches()["fork_extended"])
        self.assertTrue(act.limit_switches()["fork_extended"])
        # 两级同步分配：全伸 Stage1=390、Stage2 相对=280、绝对=670
        self.assertEqual(act.fork_stage_positions(),
                         {"Stage1_X": 390.0, "Stage2_X_relative": 280.0,
                          "Stage2_X_absolute": 670.0})
        self.assertEqual(act.fork_stage_limit_switches(),
                         {"stage1_extended": True, "stage2_extended": True})
        self.assertTrue(act.status()["allow_fork_extend"])
        self.assertNotIn("limit_fork_extended", act.status()["faults"])

    def test_fork_stage_split_proportional(self):
        """两级按行程比例同步：半伸 335 → Stage1 195、Stage2 相对 140。"""
        act = A04Actuator()
        for _ in range(200):
            act.command_fork(335.0, 0.05, gate_open=True)
            if abs(act.fork_mm - 335.0) < 1e-9 and abs(act.fork_speed_mps) < 1e-9:
                break
        pos = act.fork_stage_positions()
        self.assertAlmostEqual(pos["Stage1_X"], 195.0, delta=1e-6)
        self.assertAlmostEqual(pos["Stage2_X_relative"], 140.0, delta=1e-6)
        self.assertAlmostEqual(pos["Stage2_X_absolute"], 335.0, delta=1e-6)
        self.assertFalse(act.fork_stage_limit_switches()["stage1_extended"])
        self.assertFalse(act.fork_stage_limit_switches()["stage2_extended"])

    def test_fork_gate_blocks_extension_allows_retract(self):
        act = A04Actuator()
        res = act.command_fork(100.0, 0.05, gate_open=False)
        self.assertFalse(res["applied"])
        self.assertEqual(res["rejected_reason"], "fork_gate_closed")
        self.assertEqual(act.fork_mm, 0.0)
        self.assertFalse(act.status()["allow_fork_extend"])
        # 门控打开后可伸叉
        res = act.command_fork(100.0, 0.05, gate_open=True)
        self.assertTrue(res["applied"])
        for _ in range(50):
            act.command_fork(100.0, 0.05, gate_open=True)
            if abs(act.fork_mm - 100.0) < 1e-6:
                break
        self.assertAlmostEqual(act.fork_mm, 100.0, delta=1e-6)
        # 门控关闭时仍允许收回
        retract = act.command_fork(0.0, 0.05, gate_open=False)
        self.assertTrue(retract["applied"])

    def test_estop_antifall_and_reset_requires_stow(self):
        act = A04Actuator()
        for _ in range(10):
            act.command_lift(500.0, 0.05)
        self.assertGreater(act.lift_mm, 0.0)
        st = act.set_estop(True)
        self.assertTrue(st["estop"])
        self.assertTrue(st["anti_fall_brake"])
        self.assertEqual(st["lift_speed_mps"], 0.0)
        self.assertEqual(st["fork_speed_mps"], 0.0)
        rej = act.command_lift(600.0, 0.05)
        self.assertFalse(rej["applied"])
        self.assertEqual(rej["rejected_reason"], "estop_active")
        rej_f = act.command_fork(100.0, 0.05, gate_open=True)
        self.assertEqual(rej_f["rejected_reason"], "estop_active")
        # 未回 STOW 不允许复位
        self.assertEqual(act.reset_estop(), (False, "not_stowed"))
        self.assertTrue(act.estop)
        # 回到 STOW 后允许复位
        act.lift_mm, act.fork_mm = 0.0, 0.0
        self.assertEqual(act.reset_estop(), (True, "ok"))
        self.assertFalse(act.estop)
        self.assertFalse(act.anti_fall_brake)
        # stowed 急停可直接复位
        act2 = A04Actuator()
        act2.set_estop(True)
        self.assertEqual(act2.reset_estop(), (True, "ok"))

    def test_power_off_engages_antifall_brake(self):
        act = A04Actuator()
        for _ in range(5):
            act.command_fork(100.0, 0.05, gate_open=True)
        st = act.set_power(False)
        self.assertTrue(st["anti_fall_brake"])
        self.assertFalse(st["allow_drive"])
        self.assertEqual(st["fork_speed_mps"], 0.0)
        rej = act.command_fork(200.0, 0.05, gate_open=True)
        self.assertEqual(rej["rejected_reason"], "power_off")
        act.set_power(True)
        self.assertFalse(act.status()["anti_fall_brake"])

    def test_stow_and_allow_flags(self):
        act = A04Actuator()
        for _ in range(30):
            act.command_fork(300.0, 0.05, gate_open=True)
        self.assertFalse(act.status()["stowed"])
        self.assertFalse(act.status()["allow_drive"])
        for _ in range(60):
            act.command_fork(0.0, 0.05, gate_open=True)
        self.assertTrue(act.status()["stowed"])
        self.assertTrue(act.status()["allow_drive"])
        self.assertTrue(act.status()["limit_switches"]["fork_retracted"])


class A04DatasetSummaryTests(unittest.TestCase):
    """B1/B2 识别率留痕：data/qr_dataset_a04 汇总与规格登记一致、达到 ≥90% 目标。"""

    def test_dataset_summary_consistent(self):
        summary_path = ROOT / "data" / "qr_dataset_a04" / "summary.json"
        labels_path = ROOT / "data" / "qr_dataset_a04" / "labels.csv"
        self.assertTrue(summary_path.is_file())
        self.assertTrue(labels_path.is_file())
        summary = json.loads(summary_path.read_text(encoding="utf-8"))
        lc, cc = summary["layer_camera"], summary["cargo_camera"]
        self.assertEqual(lc["total_frames"], 114)
        self.assertEqual(cc["total_frames"], 57)
        self.assertGreaterEqual(lc["content_match_rate"], 0.90)
        self.assertGreaterEqual(cc["content_match_rate"], 0.90)
        for layer, item in lc["by_layer"].items():
            self.assertEqual(item["frames"], 19)
            self.assertGreaterEqual(item["content_match_rate"], 0.90, layer)
        self.assertEqual(lc["verify_fork_ok"], lc["content_match_ok"])
        self.assertEqual(cc["verify_ok"], cc["content_match_ok"])
        # labels.csv 行数 = 帧数，且每帧文件存在
        lines = labels_path.read_text(encoding="utf-8-sig").splitlines()
        self.assertEqual(len(lines) - 1, 171)
        # 规格中登记的识别率与 summary 一致
        spec = load_sensor_spec()
        rec_l = spec["a04"]["cameras"]["lower_layer_camera"]["recognition"]
        rec_c = spec["a04"]["cameras"]["inward_cargo_camera"]["recognition"]
        self.assertEqual(rec_l["frames"], lc["total_frames"])
        self.assertEqual(rec_l["content_match_ok"], lc["content_match_ok"])
        self.assertEqual(rec_c["frames"], cc["total_frames"])
        self.assertEqual(rec_c["content_match_ok"], cc["content_match_ok"])
        self.assertTrue(rec_l["meets_target_rate"])


if __name__ == "__main__":
    unittest.main()
