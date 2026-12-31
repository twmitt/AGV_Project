"""分相机类别路由验证（B 侧，对齐 A03-R2 camera_roles）。"""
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
        # 不写盘：validate() 只做内存统计，单元测试不刷新 data/qr_dataset_three/camera_route_validation.json
        res = validate(write_output=False)
        self.assertEqual(res["total_frames"], 162)
        self.assertEqual(res["overall"]["route_ok"], 162)
        self.assertEqual(res["overall"]["route_ok_rate"], 1.0)
        self.assertEqual(res["overall"]["decode_ok"], 162)
        self.assertEqual(res["overall"]["class_ok"], 162)
        self.assertEqual(res["overall"]["cross_camera_frames"], 0)
        self.assertEqual(res["by_camera"]["WristCameraHead"]["frames"], 108)
        self.assertEqual(res["by_camera"]["DownCamera"]["frames"], 54)
        self.assertEqual(res["category_to_camera"],
                         {"cargo": "WristCameraHead", "shelf": "WristCameraHead",
                          "landmark": "DownCamera"})


if __name__ == "__main__":
    unittest.main()
