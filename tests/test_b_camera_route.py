"""分相机类别路由验证（B 侧，对齐 A03-R2 camera_roles）。"""
import json
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from modules.controller_a03_r2 import camera_roles
from modules.vision import classify_qr
from tools.validate_b_camera_route import (
    build_camera_to_categories,
    validate,
)


class CameraRouteTests(unittest.TestCase):
    def test_camera_roles_two_cameras(self):
        roles = {r["name"]: r["codes"] for r in camera_roles()}
        self.assertEqual(set(roles), {"WristCameraHead", "DownCamera"})
        self.assertEqual(set(roles["WristCameraHead"]), {"AGV-BIN-*", "RACK-*"})
        self.assertEqual(set(roles["DownCamera"]), {"LMK-*"})

    def test_camera_to_categories_mapping(self):
        cam_cats = build_camera_to_categories()
        self.assertEqual(cam_cats["WristCameraHead"], {"cargo", "shelf"})
        self.assertEqual(cam_cats["DownCamera"], {"landmark"})

    def test_classify_matches_camera_role(self):
        cam_cats = build_camera_to_categories()
        for code, cat, cam in (
            ("AGV-BIN-001", "cargo", "WristCameraHead"),
            ("RACK-A1-L6", "shelf", "WristCameraHead"),
            ("LMK-A01", "landmark", "DownCamera"),
        ):
            self.assertEqual(classify_qr(code), cat)
            self.assertIn(cat, cam_cats[cam])

    def test_dataset_route_validation_all_pass(self):
        res = validate()
        self.assertEqual(res["total_frames"], 162)
        self.assertEqual(res["overall"]["route_ok"], 162)
        self.assertEqual(res["overall"]["route_ok_rate"], 1.0)
        self.assertEqual(res["overall"]["cross_camera_frames"], 0)
        self.assertEqual(res["by_camera"]["WristCameraHead"]["frames"], 108)
        self.assertEqual(res["by_camera"]["DownCamera"]["frames"], 54)
        # 结果文件已落盘
        saved = json.loads(
            (ROOT / "data" / "qr_dataset_three" / "camera_route_validation.json")
            .read_text(encoding="utf-8"))
        self.assertEqual(saved["overall"]["route_ok_rate"], 1.0)


if __name__ == "__main__":
    unittest.main()
