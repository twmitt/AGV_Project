import unittest

from demo_astar import example_grid, START, GOAL
from modules.astar import astar_plan
from modules.path_analysis import analyze_path


class DemoTests(unittest.TestCase):
    def test_wall_detour_matches_manual(self):
        grid = example_grid()
        path = astar_plan(grid, START, GOAL)
        self.assertEqual(path[0], START)
        self.assertEqual(path[-1], GOAL)
        self.assertEqual(len(path) - 1, 28)
        result = analyze_path(grid, path, 0.1)
        self.assertTrue(result["valid"])
        self.assertAlmostEqual(result["length_m"], 2.8)

    def test_closed_wall(self):
        grid = example_grid()
        for row in grid:
            row[9] = 1
        self.assertEqual(astar_plan(grid, START, GOAL), [])

    def test_same_cell(self):
        self.assertEqual(astar_plan([[0]], (0, 0), (0, 0)), [(0, 0)])

    def test_blocked_goal(self):
        self.assertEqual(astar_plan([[0, 1]], (0, 0), (1, 0)), [])
