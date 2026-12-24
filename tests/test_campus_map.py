"""成员A正式地图模块测试：接口、膨胀、起终点、手绘路径连续性、参数结构一致性。"""
import json
import unittest
from pathlib import Path

from modules import campus_map as cm

ROOT = Path(__file__).resolve().parents[1]


class TestCampusMap(unittest.TestCase):

    def test_load_map_size_and_binary(self):
        g = cm.load_map()
        self.assertEqual(len(g), 30)
        self.assertTrue(all(len(row) == 30 for row in g))
        self.assertTrue(all(v in (0, 1) for row in g for v in row))
        self.assertGreater(sum(v for row in g for v in row), 0)

    def test_inflate_grows_obstacles(self):
        raw = cm.load_map()
        inf = cm.inflate_map(1)
        self.assertGreaterEqual(sum(v for row in inf for v in row),
                                sum(v for row in raw for v in row))
        self.assertEqual(len(inf), len(raw))

    def test_get_passable_mask_inverse_of_inflate(self):
        inf = cm.inflate_map(1)
        mask = cm.get_passable_mask(1)
        for y in range(len(inf)):
            for x in range(len(inf[0])):
                self.assertEqual(mask[y][x], inf[y][x] == 0)

    def test_start_goal_passable_after_inflation(self):
        r = cm.check_start_goal(1)
        self.assertEqual(r["start"], (10, 28))
        self.assertEqual(r["goal"], (17, 18))
        self.assertTrue(r["start_passable"])
        self.assertTrue(r["goal_passable"])

    def test_hand_path_endpoints_match_config(self):
        start, goal, ordered, cells = cm.load_hand_path()
        self.assertEqual(start, (10, 28))
        self.assertEqual(goal, (17, 18))
        self.assertEqual(ordered[0], start)
        self.assertEqual(ordered[-1], goal)
        self.assertEqual(len(cells), 52)

    def test_hand_path_continuous(self):
        """修复重点：有序路径相邻曼哈顿距离必须为1，0断点。"""
        ct = cm.check_path_continuity()
        self.assertTrue(ct["start_ok"])
        self.assertTrue(ct["goal_ok"])
        self.assertEqual(ct["gap_count"], 0, f"存在断点: {ct['gaps']}")
        self.assertTrue(ct["in_original_set"])

    def test_hand_path_not_on_building(self):
        hp = cm.check_hand_path(1)
        self.assertEqual(hp["on_building"], 0, "行驶路径不应压在建筑/永久障碍上")

    def test_inflation_radius_from_parameters(self):
        a = cm.inflate_map()
        b = cm.inflate_map(cm.load_parameters()["inflation_radius_cells"])
        self.assertEqual(a, b)

    def test_parameters_structure_matches_main(self):
        """参数表必须与最新 main 的 D2 结构完全一致（A 不改动公共参数）。"""
        p = cm.load_parameters()
        # main 新增的 D2 字段必须保留
        self.assertIn("_basis", p)
        self.assertEqual(p["sensor_spec_file"], "data/b_sensor_spec.json")
        self.assertIn("virtual_laser", p)
        # A 不应把传感参数塞进公共参数表
        self.assertNotIn("camera", p)
        self.assertNotIn("laser", p)
        self.assertNotIn("perturbation", p)
        # 成员 B 的 D2 参数值
        self.assertEqual(p["wheel_base_m"], 0.16)
        self.assertEqual(p["max_linear_speed_mps"], 0.20)
        self.assertEqual(p["max_angular_speed_radps"], 1.0)
        self.assertEqual(p["dt_s"], 0.05)
        self.assertEqual(p["resolution_m"], 0.10)
        self.assertEqual(p["inflation_radius_cells"], 1)

    def test_b_sensor_spec_preserved(self):
        """B 的传感规格文件保持 main 原样，未被 A 覆盖。"""
        d = json.loads((ROOT / "data" / "b_sensor_spec.json").read_text(encoding="utf-8"))
        self.assertEqual((d["camera"]["width_px"], d["camera"]["height_px"]), (640, 480))
        self.assertEqual(d["camera"]["color_space"], "BGR")
        self.assertIn("d2_evaluation", d)
        self.assertEqual(d["d2_evaluation"]["blur_kernels"], [1, 3, 5])

    def test_campus_meta_from_official_map(self):
        """官方雁塔校区老区图的登记信息完整可追溯。"""
        m = cm.load_campus_meta()
        self.assertEqual(m["postal_code"], "710061")
        self.assertIn("长安南路563号", m["address"])
        self.assertEqual(len(m["express_gates"]), 2)
        self.assertEqual(m["underpass"]["near"], "图书馆南侧")
        self.assertIn("2号公寓", m["geometry_note"])

    def test_campus_meta_does_not_change_geometry(self):
        """元信息仅登记，不改变已验证的栅格与起终点。"""
        cfg = cm.load_config()
        self.assertNotIn("campus_meta", cfg["features"])
        self.assertEqual(sum(v for row in cm.load_map() for v in row), 475)
        self.assertEqual(cm.start_goal(), ((10, 28), (17, 18)))
        ct = cm.check_path_continuity()
        self.assertEqual(ct["gap_count"], 0)
        self.assertEqual(ct["ordered_count"], 40)

    def test_inflation_radius_single_source(self):
        """D4 接口冻结：膨胀半径唯一来源为 parameters.json['inflation_radius_cells']。"""
        from modules.map_model import map_inflate
        r = cm.load_parameters()["inflation_radius_cells"]
        self.assertEqual(r, 1)
        raw = cm.load_map()
        default_inf = cm.inflate_map()
        explicit_inf = cm.inflate_map(r)
        shared_inf = map_inflate(raw, r)
        self.assertEqual(default_inf, explicit_inf)
        self.assertEqual(default_inf, shared_inf)
        self.assertEqual(map_inflate(raw), shared_inf)

    def test_inflation_radius_wiring_in_entrypoints(self):
        """入口规划与仿真碰撞判定必须读取同一个参数字段，不得写死半径。"""
        main_src = (ROOT / "main.py").read_text(encoding="utf-8")
        sim_src = (ROOT / "modules" / "simulation.py").read_text(encoding="utf-8")
        self.assertIn('campus_map.inflate_map(params["inflation_radius_cells"])', main_src)
        self.assertIn('map_inflate(grid, params["inflation_radius_cells"])', sim_src)


if __name__ == "__main__":
    unittest.main()
