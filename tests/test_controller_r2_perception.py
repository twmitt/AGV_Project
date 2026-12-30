"""C 控制模块：AGV-A03-R2 地标位姿闭环与 LiDAR 感知接入单元测试。"""
import json
import math
import unittest
from pathlib import Path

from modules.contracts import Pose, cell_to_pose
from modules.controller_a03_r2 import A03R2_SPEC, r2_params
from modules.controller_r2_perception import (
    LANDMARK_DIR, PERCEPTION_SPEC, LandmarkServo, R2Lidar,
    camera_delta_to_body, make_landmark_servo_callback,
    make_lidar_feedback_callback, perception_audit,
)
from modules.d_a03_planning import GOAL, START, load_world_map
from modules.simulation import run_mission

ROOT = Path(__file__).resolve().parents[1]
LANDMARK_FRAME = LANDMARK_DIR / "frame_013_rotation_0.png"
CARGO_FRAME = ROOT / "data" / "qr_dataset" / "base.png"
QR = str(ROOT / "data" / "qr_dataset" / "base.png")
GRID, _ = load_world_map()
PARAMS = r2_params(A03R2_SPEC)


class R2PerceptionSpecTests(unittest.TestCase):
    def test_spec_derived_from_r2_model(self):
        s = PERCEPTION_SPEC
        self.assertEqual(tuple(s.down_camera_ref_m), A03R2_SPEC.down_camera_ref_m)
        self.assertEqual(tuple(s.lidar_ref_m), A03R2_SPEC.lidar_ref_m)
        self.assertAlmostEqual(s.lidar_clearance_below_platform_m, 0.070)
        self.assertEqual(A03R2_SPEC.camera_module_count, 2)
        self.assertFalse(A03R2_SPEC.lidar_is_camera)

    def test_camera_to_body_mapping_and_limits(self):
        dx, dy = camera_delta_to_body((0.0, 0.02), 0.0)
        self.assertLess(dx, 0.0)  # 图像向下偏差 -> 车体前向负修正
        self.assertAlmostEqual(dy, 0.0)
        dx2, dy2 = camera_delta_to_body((5.0, 5.0), math.pi / 2)
        self.assertLessEqual(math.hypot(dx2, dy2), PERCEPTION_SPEC.servo_max_step_m + 1e-9)


class LandmarkServoTests(unittest.TestCase):
    def setUp(self):
        self.servo = LandmarkServo()

    def test_standard_landmark_pose_and_servo_correction(self):
        pose = Pose(2.0, 1.0, 0.0)
        res = self.servo.correct(pose, str(LANDMARK_FRAME))
        self.assertTrue(res["ok"], res["reason"])
        self.assertTrue(res["content"].startswith("LMK-"))
        self.assertLessEqual(res["position_error_m"], 0.10)
        self.assertLessEqual(res["angle_error_deg"], 5.0)
        self.assertIsInstance(res["corrected_pose"], Pose)
        self.assertLess(res["position_error_after_m"], res["position_error_m"])
        self.assertLessEqual(abs(res["delta_yaw_rad"]), math.radians(5.0) + 1e-9)

    def test_cargo_code_rejected_by_landmark_category_gate(self):
        res = self.servo.observe(str(CARGO_FRAME))
        self.assertFalse(res["ok"])
        self.assertEqual(res["reason"], "category_mismatch")
        self.assertEqual(res["category"], "cargo")

    def test_blank_image_rejected(self):
        import numpy as np
        res = self.servo.observe(np.zeros((480, 640, 3), dtype=np.uint8))
        self.assertFalse(res["ok"])
        self.assertEqual(res["reason"], "not_detected")

    def test_closed_loop_audit_matches_d6_baseline(self):
        audit = self.servo.closed_loop_audit()
        self.assertEqual(audit["frames"], 100)
        self.assertEqual(audit["decode_ok"], 98)
        self.assertEqual(audit["pose_valid"], 98)
        self.assertLessEqual(audit["max_pos_err_m"], 0.0025)
        self.assertLessEqual(audit["max_ang_err_deg"], 5.0)
        self.assertTrue(audit["convergence_pass"])
        self.assertLess(audit["max_pos_err_after_m"], audit["max_pos_err_m"])
        self.assertLess(audit["max_ang_err_after_deg"], audit["max_ang_err_deg"])


class R2LidarTests(unittest.TestCase):
    def setUp(self):
        self.lidar = R2Lidar()
        self.pose = cell_to_pose(START, A03R2_SPEC.resolution_m,
                                 theta_rad=A03R2_SPEC.goal_theta_rad)
        self.res = A03R2_SPEC.resolution_m

    def test_front_sector_scan_and_clearance_gate(self):
        frame = self.lidar.scan(GRID, self.pose, res=self.res)
        self.assertEqual(frame["ray_count"], 19)
        self.assertEqual(frame["fov_deg"], 180.0)
        self.assertEqual(frame["lidar_ref_m"], list(PERCEPTION_SPEC.lidar_ref_m))
        ok, reason, _ = self.lidar.clearance_gate(frame)
        self.assertTrue(ok)
        self.assertIn("无遮挡", reason)

    def test_pedestrian_hit_in_front_sector(self):
        ox, oy = self.lidar._emit_origin(self.pose)
        ped = Pose(ox + 0.6 * math.cos(self.pose.theta_rad),
                   oy + 0.6 * math.sin(self.pose.theta_rad), 0.0)
        frame = self.lidar.scan(GRID, self.pose, [ped], res=self.res)
        self.assertIsNotNone(frame["min_pedestrian_distance_m"])
        self.assertLess(frame["min_pedestrian_distance_m"], 1.0)
        self.assertTrue(any(r["hit"] == "pedestrian" for r in frame["rays"]))

    def test_near_occlusion_rejects_cargo_stow(self):
        ox, oy = self.lidar._emit_origin(self.pose)
        ped = Pose(ox + 0.05 * math.cos(self.pose.theta_rad),
                   oy + 0.05 * math.sin(self.pose.theta_rad), 0.0)
        frame = self.lidar.scan(GRID, self.pose, [ped], res=self.res)
        # 近距行人本身不判货台遮挡；静态障碍贴近扫描面才触发净空拒绝
        self.assertTrue(self.lidar.clearance_gate(frame)[0])
        blocked = dict(frame, lidar_clear=False)
        ok, reason, _ = self.lidar.clearance_gate(blocked)
        self.assertFalse(ok)
        self.assertIn("遮挡", reason)


class PerceptionMissionIntegrationTests(unittest.TestCase):
    def test_landmark_and_lidar_callbacks_pass_nominal_mission(self):
        cb_lm = make_landmark_servo_callback(str(LANDMARK_FRAME))
        cb_ld = make_lidar_feedback_callback(GRID, res=A03R2_SPEC.resolution_m)
        result = run_mission(
            GRID, START, GOAL, QR, PARAMS,
            goal_theta_rad=A03R2_SPEC.goal_theta_rad,
            landmark_servo=cb_lm, lidar_feedback=cb_ld,
        )
        self.assertEqual(result["state"], "DONE")
        self.assertTrue(result["landmark_check"]["ok"])
        self.assertTrue(result["landmark_check"]["content"].startswith("LMK-"))
        self.assertIsNotNone(result["lidar_check"])
        self.assertGreater(len(result["lidar_steps"]), 0)
        self.assertTrue(result["lidar_check"]["lidar_clear"])
        audit = perception_audit(LandmarkServo().closed_loop_audit(), result["lidar_check"])
        self.assertTrue(audit["frozen_interfaces_unchanged"])
        self.assertEqual(audit["vehicle"], "AGV-A03-R2")

    def test_landmark_gate_failure_triggers_safe_stop(self):
        import numpy as np
        cb_lm = make_landmark_servo_callback(np.zeros((480, 640, 3), dtype=np.uint8))
        result = run_mission(GRID, START, GOAL, QR, PARAMS,
                             goal_theta_rad=A03R2_SPEC.goal_theta_rad,
                             landmark_servo=cb_lm)
        self.assertEqual(result["state"], "SAFE_STOP")
        self.assertFalse(result["landmark_check"]["ok"])

    def test_lidar_occlusion_triggers_safe_stop(self):
        def always_blocked(pose, ped_poses):
            return False, "LiDAR 净空被遮挡", {"lidar_clear": False}

        result = run_mission(GRID, START, GOAL, QR, PARAMS,
                             goal_theta_rad=A03R2_SPEC.goal_theta_rad,
                             lidar_feedback=always_blocked)
        self.assertEqual(result["state"], "SAFE_STOP")
        self.assertFalse(result["lidar_steps"][-1]["lidar_clear"])


if __name__ == "__main__":
    unittest.main()
