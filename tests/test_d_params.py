"""参数口径测试：当前主线 A03 与历史 D4 驿站分离，主线单一参数源。"""
import json
import unittest
from pathlib import Path

from modules import station_map
from modules.params import ACTIVE_PARAMS_FILE, STATION_PARAMS_FILE, active_params, station_params

ROOT = Path(__file__).resolve().parents[1]


class ParameterProfileTests(unittest.TestCase):
    def test_active_params_match_a03_spec(self):
        p = active_params()
        self.assertEqual((p["map_width_cells"], p["map_height_cells"]), (50, 40))
        self.assertAlmostEqual(p["resolution_m"], 0.20)
        self.assertEqual(p["inflation_radius_cells"], 2)
        self.assertAlmostEqual(p["design_radius_m"], 0.40)
        self.assertAlmostEqual(p["wheel_base_m"], 0.37)
        self.assertAlmostEqual(p["track_width_m"], 0.35)
        self.assertAlmostEqual(p["wheel_radius_m"], 0.06117)
        self.assertAlmostEqual(p["max_linear_speed_mps"], 0.50)
        self.assertAlmostEqual(p["max_angular_speed_radps"], 1.0)
        self.assertAlmostEqual(p["max_accel_mps2"], 0.30)
        self.assertAlmostEqual(p["dt_s"], 0.05)
        self.assertEqual(p["qr_max_retries"], 3)
        self.assertAlmostEqual(p["qr_target_success_rate"], 0.90)

    def test_station_params_keep_d4_frozen_values(self):
        p = station_params()
        self.assertAlmostEqual(p["resolution_m"], 0.10)
        self.assertEqual(p["inflation_radius_cells"], 1)
        self.assertAlmostEqual(p["wheel_base_m"], 0.16)
        self.assertAlmostEqual(p["max_linear_speed_mps"], 0.20)
        self.assertEqual(station_map.load_parameters(), p)
        self.assertTrue(station_map.check_start_goal()["start_passable"])
        self.assertTrue(station_map.check_start_goal()["goal_passable"])

    def test_virtual_laser_shared_across_profiles(self):
        self.assertEqual(active_params()["virtual_laser"],
                         station_params()["virtual_laser"])

    def test_order_configs_have_no_duplicate_motion_values(self):
        p = active_params()
        for name in ("d_delivery_example.json", "d_orders_30.json"):
            cfg = json.loads((ROOT / "config" / name).read_text(encoding="utf-8-sig"))
            self.assertEqual(cfg["motion"], {}, f"{name} 不应重复定义运动参数")
            self.assertIn("parameters.json", cfg["_parameter_source"])
        self.assertEqual(p["wheel_base_m"], 0.37)

    def test_param_files_exist_at_expected_paths(self):
        self.assertTrue(ACTIVE_PARAMS_FILE.is_file())
        self.assertTrue(STATION_PARAMS_FILE.is_file())


if __name__ == "__main__":
    unittest.main()
