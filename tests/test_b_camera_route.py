"""分相机类别路由验证（A04-L 三相机分工：下层 / 载货 / 车头下视）。"""
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from modules.sensor_model import a04_camera_roles, camera_for_payload
from modules.vision import classify_qr
from tools.validate_b_camera_route import (
    build_camera_to_categories,
    build_category_to_camera,
    validate,
)


class CameraRouteTests(unittest.TestCase):
    def test_camera_roles_three_cameras(self):
        roles = a04_camera_roles()
        self.assertEqual(set(roles), {"lower_layer_camera", "inward_cargo_camera",
                                      "front_down_camera", "top_camera"})
        self.assertEqual(roles["lower_layer_camera"], ["shelf"])
        self.assertEqual(roles["inward_cargo_camera"], ["cargo"])
        self.assertEqual(roles["front_down_camera"], ["landmark"])
        self.assertEqual(roles["top_camera"], [])

    def test_camera_to_categories_mapping(self):
        cam_cats = build_camera_to_categories()
        # top_camera 预留无读码任务，不参与路由
        self.assertEqual(cam_cats, {
            "lower_layer_camera": {"shelf"},
            "inward_cargo_camera": {"cargo"},
            "front_down_camera": {"landmark"},
        })
        self.assertEqual(build_category_to_camera(), {
            "cargo": "inward_cargo_camera",
            "shelf": "lower_layer_camera",
            "landmark": "front_down_camera",
        })

    def test_classify_matches_camera_role(self):
        cam_cats = build_camera_to_categories()
        for code, cat, cam in (
            ("AGV-BIN-001", "cargo", "inward_cargo_camera"),
            ("RACK-A1-L6", "shelf", "lower_layer_camera"),
            ("LMK-A01", "landmark", "front_down_camera"),
        ):
            self.assertEqual(classify_qr(code), cat)
            self.assertIn(cat, cam_cats[cam])
            self.assertEqual(camera_for_payload(code), cam)

    def test_dataset_route_validation_all_pass(self):
        # 不写盘：validate() 只做内存统计，单元测试不刷新 data/qr_dataset_three/camera_route_validation.json
        res = validate(write_output=False)
        self.assertEqual(res["total_frames"], 162)
        self.assertEqual(res["overall"]["route_ok"], 162)
        self.assertEqual(res["overall"]["route_ok_rate"], 1.0)
        self.assertEqual(res["overall"]["decode_ok"], 162)
        self.assertEqual(res["overall"]["class_ok"], 162)
        self.assertEqual(res["overall"]["cross_camera_frames"], 0)
        self.assertEqual(set(res["by_camera"]), {"lower_layer_camera", "inward_cargo_camera",
                                                 "front_down_camera"})
        for cam in res["by_camera"]:
            self.assertEqual(res["by_camera"][cam]["frames"], 54)
            self.assertEqual(res["by_camera"][cam]["route_ok"], 54)
            self.assertEqual(res["by_camera"][cam]["cross_camera"], 0)
        self.assertEqual(res["category_to_camera"],
                         {"cargo": "inward_cargo_camera", "shelf": "lower_layer_camera",
                          "landmark": "front_down_camera"})


if __name__ == "__main__":
    unittest.main()
