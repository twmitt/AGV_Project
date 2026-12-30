"""D6 位姿引导｜D 侧 estimate_pose() 与 B 100 帧带真值位姿集回归测试。"""
import json
import unittest
from pathlib import Path

import numpy as np

from modules.d_pose_guidance import (alignment_error, camera_matrix,
                                     distortion_coeffs, estimate_pose,
                                     ideal_corners, ideal_pose, is_pose_valid,
                                     load_pose_guidance, object_points,
                                     pose_error, reference_pose)
from modules.vision import decode_qr

ROOT = Path(__file__).resolve().parents[1]
SPEC = json.loads((ROOT / "data" / "b_sensor_spec.json").read_text(encoding="utf-8-sig"))
PG = SPEC["pose_guidance"]


def standard_landmark_image(payload="LMK-A01"):
    """按 B 标称相机口径生成 640×480 标准地标图（version 1, box 7, border 4）。"""
    import cv2
    import qrcode
    qr = qrcode.QRCode(version=PG["qr_version"],
                       error_correction=qrcode.constants.ERROR_CORRECT_M,
                       box_size=PG["qr_box_size_px"], border=PG["qr_border_modules"])
    qr.add_data(payload)
    qr.make(fit=False)
    patch = cv2.cvtColor(np.asarray(qr.make_image().convert("RGB")), cv2.COLOR_RGB2BGR)
    img = np.full((PG["image_height_px"], PG["image_width_px"], 3), 255, np.uint8)
    h, w = patch.shape[:2]
    x, y = (img.shape[1] - w) // 2, (img.shape[0] - h) // 2
    img[y:y + h, x:x + w] = patch
    return img


class PoseGuidanceTests(unittest.TestCase):
    def test_camera_params_follow_b_spec(self):
        self.assertEqual(camera_matrix(PG).shape, (3, 3))
        self.assertAlmostEqual(camera_matrix(PG)[0, 0], 457.0074, places=4)
        self.assertEqual(object_points(PG).shape, (4, 3))
        self.assertEqual(distortion_coeffs(PG).tolist(), [0.0] * 5)
        _, tvec_ref = reference_pose(PG)
        self.assertAlmostEqual(float(tvec_ref[2]), 0.3109, places=4)
        # decode_qr 的 D4 冻结返回结构不变（无 points 字段）
        self.assertEqual(set(decode_qr(standard_landmark_image())),
                         {"success", "content", "reason"})

    def test_estimate_pose_on_standard_landmark(self):
        img = standard_landmark_image("LMK-A01")
        got = estimate_pose(img, expected_payload="LMK-A01", guidance=PG)
        self.assertTrue(got["success"])
        self.assertEqual(got["reason"], "ok")
        self.assertEqual(got["category"], "landmark")
        self.assertAlmostEqual(got["depth_m"], 0.3109, delta=0.005)
        rvec_gt, tvec_gt = ideal_pose("none", 0.0, PG)
        pos_err, ang_err = pose_error(rvec_gt, tvec_gt, got["rvec"], got["tvec"])
        self.assertLessEqual(pos_err, 0.01)
        self.assertLessEqual(ang_err, 1.0)
        self.assertTrue(is_pose_valid(pos_err, ang_err, PG))

    def test_category_and_payload_gates(self):
        landmark = standard_landmark_image("LMK-A01")
        self.assertEqual(estimate_pose(landmark, guidance=PG)["category"], "landmark")

        cargo = standard_landmark_image("AGV-BIN-001")
        r = estimate_pose(cargo, guidance=PG)
        self.assertFalse(r["success"])
        self.assertEqual(r["reason"], "category_mismatch")
        self.assertEqual(r["category"], "cargo")
        # 关闭类别门控后仍可解算
        self.assertTrue(estimate_pose(cargo, expected_category=None, guidance=PG)["success"])

        r2 = estimate_pose(landmark, expected_payload="LMK-A02", guidance=PG)
        self.assertEqual(r2["reason"], "payload_mismatch")

    def test_pose_error_and_validity_threshold(self):
        rvec, tvec = reference_pose(PG)
        self.assertEqual(pose_error(rvec, tvec, rvec, tvec), (0.0, 0.0))
        self.assertTrue(is_pose_valid(0.10, 5.0, PG))
        self.assertFalse(is_pose_valid(0.101, 0.0, PG))
        self.assertFalse(is_pose_valid(0.0, 5.001, PG))

    def test_alignment_error_for_c_servo(self):
        img = standard_landmark_image("LMK-A01")
        got = estimate_pose(img, guidance=PG)
        err = alignment_error(got, guidance=PG)
        self.assertTrue(err["valid"])
        self.assertLessEqual(err["position_error_m"], 0.01)
        self.assertLessEqual(err["angle_error_deg"], 1.0)
        self.assertEqual(len(err["delta_tvec_m"]), 3)
        failed = estimate_pose(np.zeros((10, 10, 3), dtype=np.uint8), guidance=PG)
        self.assertFalse(alignment_error(failed, guidance=PG)["valid"])

    def test_ideal_corners_geometry(self):
        corners = ideal_corners("none", 0.0, PG)
        self.assertEqual(corners.shape, (4, 2))
        np.testing.assert_allclose(corners, [[246, 166], [393, 166],
                                             [393, 313], [246, 313]])
        rotated = ideal_corners("P2", 15.0, PG)
        self.assertFalse(np.allclose(rotated, corners))

    def test_100_frames_pose_dataset_regression(self):
        from tools.validate_d_pose_guidance import validate
        summary, rows = validate(ROOT / "data" / "qr_dataset_pose")
        self.assertEqual(summary["frame_count"], 100)
        self.assertEqual(summary["decoded"], 98)
        self.assertEqual(summary["pose_valid"], 98)
        self.assertAlmostEqual(summary["max_position_error_m"], 0.0022, places=4)
        self.assertAlmostEqual(summary["max_angle_error_deg"], 3.522, places=3)
        self.assertEqual(summary["reason_match_with_b"], 100)
        self.assertEqual(summary["error_match_with_b"], 98)
        self.assertTrue(summary["passed"])
        self.assertEqual(len(rows), 100)


if __name__ == "__main__":
    unittest.main()
