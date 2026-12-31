import unittest

from modules.d_a03_planning import START, GOAL, load_a03_map, plan_a03, bfs_steps


class A03PlanningTests(unittest.TestCase):
    def test_document_map_and_optimal_path(self):
        grid, res = load_a03_map()
        self.assertEqual((len(grid[0]), len(grid), res), (50, 40, 0.2))
        # Rev.2：主地图 config/a03_map_raw.json 已同步3格货架，原136格+新增68格。
        self.assertEqual(sum(map(sum, grid)), 483)
        plan = plan_a03()
        self.assertEqual(plan["radius_cells"], 2)
        self.assertEqual(sum(map(sum, plan["inflated"])), 1192)
        self.assertEqual((plan["path"][0], plan["path"][-1]), (START, GOAL))
        self.assertTrue(plan["analysis"]["valid"])
        self.assertTrue(plan["optimal_match"])
        # 主线终点为 B1 前对接位（图像 (14,16) / 世界 (14,23)）：R=2 下 27 步 = 5.4 m
        self.assertEqual(plan["steps"], 27)
        self.assertAlmostEqual(plan["analysis"]["length_m"], 5.4)

    def test_radius_boundary(self):
        # B1 前对接位距货架前立面 0.50 m：R=0.40 m（2 格）可达，R=0.60 m（3 格）目标格被膨胀覆盖
        self.assertTrue(plan_a03(radius_m=0.4)["analysis"]["found"])
        self.assertFalse(plan_a03(radius_m=0.6)["analysis"]["found"])
        self.assertFalse(plan_a03(radius_m=0.8)["analysis"]["found"])
        self.assertIsNone(bfs_steps([[1]], (0, 0), (0, 0)))
        with self.assertRaises(ValueError):
            plan_a03(radius_m=-0.1)
