import tempfile
import unittest
from pathlib import Path

from modules.vision import classify_qr, decode_qr, verify_qr
from modules.vision_evaluation import standard_image
from modules.simulation import run_mission


class DVisionRouteTests(unittest.TestCase):
    def test_three_categories_and_invalid_codes(self):
        for code, category in (
            ("AGV-BIN-001", "cargo"),
            ("LMK-A01", "landmark"),
            ("RACK-A1-L6", "shelf"),
            ("RACK-A1-L7", "unknown"),
            ("RACK-A1-L0", "unknown"),
            ("AGV-BIN-001-extra", "unknown"),
            (None, "unknown"),
        ):
            with self.subTest(code=code):
                self.assertEqual(classify_qr(code), category)

    def test_target_and_category_must_match(self):
        image, _ = standard_image("RACK-A1-L6")
        self.assertTrue(verify_qr(image, "RACK-A1-L6", "shelf")["success"])
        self.assertEqual(verify_qr(image, "RACK-A1-L5")["reason"], "payload_mismatch")
        self.assertEqual(verify_qr(image, "RACK-A1-L6", "cargo")["reason"],
                         "category_mismatch")
        self.assertFalse(verify_qr(None, "RACK-A1-L6", "shelf")["success"])

    def test_unicode_image_path(self):
        import cv2

        image, _ = standard_image("AGV-BIN-001")
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "中文二维码.png"
            ok, data = cv2.imencode(".png", image)
            self.assertTrue(ok)
            path.write_bytes(data.tobytes())
            self.assertEqual(decode_qr(path)["content"], "AGV-BIN-001")
            self.assertEqual(decode_qr(path.with_name("不存在.png"))["reason"],
                             "image_read_failed")

    def test_mission_blocks_wrong_shelf_before_drop(self):
        image, _ = standard_image("RACK-A1-L5")
        params = {"resolution_m": 0.1, "dt_s": 0.1,
                  "inflation_radius_cells": 0, "wheel_base_m": 0.3,
                  "max_linear_speed_mps": 0.4, "max_angular_speed_radps": 1.2,
                  "qr_max_retries": 3}
        grid = [[0] * 5 for _ in range(5)]
        result = run_mission(grid, (2, 2), (2, 2), image, params,
                             expected_payload="RACK-A1-L6")
        self.assertEqual(result["state"], "SAFE_STOP")
        self.assertNotIn("DROP", [row["state"] for row in result["logs"]])
