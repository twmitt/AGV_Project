"""坐标统一测试：全链路共用世界坐标（左下原点、+y 向上）。"""
import unittest
from pathlib import Path

from modules.astar import astar_plan
from modules.contracts import cell_to_pose
from modules.d_a03_planning import (
    A03_IMAGE_HEIGHT, GOAL, GOAL_A03_IMAGE, START, START_A03_IMAGE,
    a03_image_cell_to_world, a03_world_cell_to_image, load_a03_map,
    load_world_map, plan_a03,
)
from modules.map_model import map_inflate

ROOT = Path(__file__).resolve().parents[1]


class CoordinateUnityTests(unittest.TestCase):
    def test_conversion_is_involutive_and_matches_image_convention(self):
        self.assertEqual(A03_IMAGE_HEIGHT, 40)
        for cell in ((0, 0), (14, 35), (37, 6), (49, 39), (23, 20)):
            world = a03_image_cell_to_world(cell)
            self.assertEqual(a03_world_cell_to_image(world), cell)
            self.assertEqual(world[0], cell[0])
            self.assertEqual(world[1], A03_IMAGE_HEIGHT - 1 - cell[1])

    def test_start_goal_constants_are_world_coordinates(self):
        self.assertEqual(START, (14, 4))
        self.assertEqual(GOAL, (37, 33))
        self.assertEqual(START, a03_image_cell_to_world(START_A03_IMAGE))
        self.assertEqual(GOAL, a03_image_cell_to_world(GOAL_A03_IMAGE))

    def test_load_world_map_is_the_single_flip_point(self):
        raw, res = load_a03_map()
        grid, res2 = load_world_map()
        self.assertEqual(res, res2)
        self.assertEqual(len(raw), len(grid))
        self.assertEqual(grid, list(reversed(raw)))
        # 世界坐标格值与 A03 图像坐标格值按行翻转对应
        self.assertEqual(grid[START[1]][START[0]], raw[START_A03_IMAGE[1]][START_A03_IMAGE[0]])
        self.assertEqual(grid[GOAL[1]][GOAL[0]], raw[GOAL_A03_IMAGE[1]][GOAL_A03_IMAGE[0]])

    def test_plan_and_cell_to_pose_share_world_frame(self):
        """plan_a03 的路径与 contracts.cell_to_pose 使用同一套世界坐标。"""
        plan = plan_a03()
        self.assertEqual(plan["path"][0], START)
        self.assertEqual(plan["path"][-1], GOAL)
        self.assertEqual(len(plan["path"]) - 1, 52)
        pose = cell_to_pose(GOAL, plan["resolution_m"])
        self.assertAlmostEqual(pose.x_m, (GOAL[0] + 0.5) * plan["resolution_m"])
        self.assertAlmostEqual(pose.y_m, (GOAL[1] + 0.5) * plan["resolution_m"])
        # 与独立 A* 在同一世界栅格上结果一致
        self.assertEqual(astar_plan(plan["inflated"], START, GOAL), plan["path"])

    def test_order_config_goal_round_trips_to_world(self):
        import json

        cfg = json.loads((ROOT / "config/d_delivery_example.json").read_text(encoding="utf-8"))
        goal_image = next(iter(cfg["orders"].values()))["goal_cell"]
        self.assertEqual(a03_image_cell_to_world(goal_image, A03_IMAGE_HEIGHT),
                         GOAL)
        self.assertEqual(a03_world_cell_to_image(GOAL), tuple(goal_image))
        inflated = map_inflate(load_world_map()[0], 2)
        self.assertEqual(inflated[GOAL[1]][GOAL[0]], 0)


if __name__ == "__main__":
    unittest.main()
