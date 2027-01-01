"""D6 位姿引导｜D 侧 estimate_pose() 与 B 100 帧带真值位姿集回归测试。

覆盖当前 h=0.30 口径集（`data/qr_dataset_pose_h030`，亚像素角点）与
历史 h≈0.32 对照集（`data/qr_dataset_pose`，整数 box=7 近似）。
"""
import json
import unittest
from pathlib import Path

import numpy as np

from modules.d_pose_guidance import (alignment_error, camera_matrix,
                                     distortion_coeffs, estimate_pose,
                                     ideal_corners, ideal_pose, is_pose_valid,
                                     load_pose_guidance, object_points,
                                     pose_error, reference_pose, render_geometry)
from modules.vision import decode_qr

ROOT = Path(__file__).resolve().parents[1]
SPEC = json.loads((ROOT / "data" / "b_sensor_spec.json").read_text(encoding="utf-8-sig"))
PG = SPEC["pose_guidance"]


def standard_landmark_image(payload="LMK-A01", lens_height_m=None, box_size_px=None):
    """按 B 标称相机口径生成 640×480 标准地标图（version 1, border 4）。

    默认按镜头高 h=0.30 m 亚像素渲染（32× 超采样 + 最近邻，与 B 生成器一致）；
    传 `box_size_px=7` 生成历史整数像素/模块近似图（h≈0.311 m）。
    """
    import cv2
    import qrcode
    W, H = PG["image_width_px"], PG["image_height_px"]
    border = PG["qr_border_modules"]
    img = np.full((H, W, 3), 255, np.uint8)
    if box_size_px is not None:
        qr = qrcode.QRCode(version=PG["qr_version"],
                           error_correction=qrcode.constants.ERROR_CORRECT_M,
                           box_size=box_size_px, border=border)
        qr.add_data(payload)
        qr.make(fit=False)
        patch = cv2.cvtColor(np.asarray(qr.make_image().convert("RGB")), cv2.COLOR_RGB2BGR)
        h, w = patch.shape[:2]
        x, y = (W - w) // 2, (H - h) // 2
        img[y:y + h, x:x + w] = patch
        return img
    geom = render_geometry(PG, lens_height_m=lens_height_m)
    qr = qrcode.QRCode(version=PG["qr_version"],
                       error_correction=qrcode.constants.ERROR_CORRECT_M,
                       box_size=32, border=border)
    qr.add_data(payload)
    qr.make(fit=False)
    patch = cv2.cvtColor(np.asarray(qr.make_image().convert("RGB")), cv2.COLOR_RGB2BGR)
    side = geom["box_side_px"]
    patch = cv2.resize(patch, (side, side), interpolation=cv2.INTER_NEAREST)
    x0, y0 = geom["origin_px"]
    img[y0:y0 + side, x0:x0 + side] = patch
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
        self.assertAlmostEqual(got["depth_m"], 0.3005, delta=0.005)
        rvec_gt, tvec_gt = ideal_pose("none", 0.0, PG)
        pos_err, ang_err = pose_error(rvec_gt, tvec_gt, got["rvec"], got["tvec"])
        self.assertLessEqual(pos_err, 0.01)
        # 亚像素渲染经最近邻缩放的角点亚像素偏差约 1.13°（与 B 标签同源），远小于 5° 阈值
        self.assertLessEqual(ang_err, 2.0)
        self.assertTrue(is_pose_valid(pos_err, ang_err, PG))
        # 历史整数 box=7 近似图仍可解算，深度对应 h≈0.311 m
        legacy = estimate_pose(standard_landmark_image(box_size_px=PG["qr_box_size_px"]),
                               expected_payload="LMK-A01", guidance=PG)
        self.assertTrue(legacy["success"])
        self.assertAlmostEqual(legacy["depth_m"], 0.3109, delta=0.005)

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
        self.assertLessEqual(err["angle_error_deg"], 2.0)
        self.assertEqual(len(err["delta_tvec_m"]), 3)
        failed = estimate_pose(np.zeros((10, 10, 3), dtype=np.uint8), guidance=PG)
        self.assertFalse(alignment_error(failed, guidance=PG)["valid"])

    def test_ideal_corners_geometry(self):
        # 默认按镜头高 h=0.30 m 亚像素角点（模块 7.254 px，总边长 210 px，原点 215,135）
        geom = render_geometry(PG)
        self.assertEqual(geom["mode"], "lens_height_subpixel")
        self.assertAlmostEqual(geom["lens_height_m"], 0.30, places=6)
        self.assertAlmostEqual(geom["module_px_nominal"], 7.2541, places=3)
        self.assertEqual(geom["box_side_px"], 210)
        self.assertEqual(geom["origin_px"], [215, 135])
        corners = ideal_corners("none", 0.0, PG)
        self.assertEqual(corners.shape, (4, 2))
        np.testing.assert_allclose(corners, [[243.96552, 163.96552], [396.03448, 163.96552],
                                             [396.03448, 316.03448], [243.96552, 316.03448]],
                                   atol=1e-3)
        rotated = ideal_corners("P2", 15.0, PG)
        self.assertFalse(np.allclose(rotated, corners))
        # 历史整数 box=7 近似角点（h≈0.311 m）
        legacy = ideal_corners("none", 0.0, PG, box_size_px=PG["qr_box_size_px"])
        np.testing.assert_allclose(legacy, [[246, 166], [393, 166],
                                            [393, 313], [246, 313]])
        _, tvec_h030 = ideal_pose("none", 0.0, PG)
        self.assertAlmostEqual(float(tvec_h030[2]), 0.3005, places=4)
        _, tvec_legacy = ideal_pose("none", 0.0, PG, box_size_px=PG["qr_box_size_px"])
        self.assertAlmostEqual(float(tvec_legacy[2]), 0.3109, places=4)

    def test_h030_pose_dataset_regression_is_default(self):
        from tools import validate_d_pose_guidance as v
        self.assertEqual(v.DEFAULT_DATASET, ROOT / "data" / "qr_dataset_pose_h030")
        summary, rows = v.validate(v.DEFAULT_DATASET)
        self.assertEqual(summary["frame_count"], 100)
        self.assertEqual(summary["geometry"]["mode"], "lens_height_subpixel")
        self.assertEqual(summary["geometry"]["source"], "manifest.render.lens_height_m")
        self.assertEqual(summary["geometry"]["box_side_px"], 210)
        self.assertEqual(summary["decoded"], 99)
        self.assertEqual(summary["b_decoded"], 99)
        self.assertEqual(summary["pose_valid"], 99)
        self.assertEqual(summary["b_pose_valid"], 99)
        self.assertAlmostEqual(summary["max_position_error_m"], 0.0032, places=4)
        self.assertAlmostEqual(summary["max_angle_error_deg"], 2.861, places=3)
        self.assertAlmostEqual(summary["reference_depth_m"], 0.3005, places=4)
        self.assertLessEqual(summary["max_gt_depth_diff_vs_b_m"], 0.0002)
        self.assertEqual(summary["reason_match_with_b"], 100)
        self.assertEqual(summary["error_match_with_b"], 99)
        self.assertTrue(summary["passed"])
        self.assertTrue(summary["checks"]["gt_depth_consistent_with_b"])
        self.assertTrue(summary["checks"]["geometry_matches_manifest"])
        self.assertEqual(len(rows), 100)

    def test_100_frames_pose_dataset_regression(self):
        from tools.validate_d_pose_guidance import validate
        summary, rows = validate(ROOT / "data" / "qr_dataset_pose")
        self.assertEqual(summary["frame_count"], 100)
        self.assertEqual(summary["geometry"]["mode"], "legacy_integer_box")
        self.assertEqual(summary["geometry"]["box_size_px"], 7)
        self.assertEqual(summary["decoded"], 98)
        self.assertEqual(summary["b_decoded"], 98)
        self.assertEqual(summary["pose_valid"], 98)
        self.assertAlmostEqual(summary["max_position_error_m"], 0.0022, places=4)
        self.assertAlmostEqual(summary["max_angle_error_deg"], 3.522, places=3)
        self.assertAlmostEqual(summary["reference_depth_m"], 0.3109, places=4)
        self.assertEqual(summary["reason_match_with_b"], 100)
        self.assertEqual(summary["error_match_with_b"], 98)
        self.assertTrue(summary["passed"])
        self.assertEqual(len(rows), 100)


if __name__ == "__main__":
    unittest.main()
