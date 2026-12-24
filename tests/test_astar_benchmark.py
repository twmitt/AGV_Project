import unittest

from tools.benchmark_astar import bfs_distance, check_path
from modules.astar import astar_search


class BenchmarkChecks(unittest.TestCase):
    def test_manual_detour(self):
        grid = [[0] * 5 for _ in range(5)]
        grid[0][2] = grid[1][2] = 1
        start, goal = (0, 0), (4, 0)
        self.assertEqual(bfs_distance(grid, start, goal), 8)
        path, _ = astar_search(grid, start, goal)
        self.assertTrue(check_path(grid, start, goal, path, 8))
        self.assertFalse(check_path(grid, start, goal, [start, goal], 8))

    def test_unreachable(self):
        grid = [[int(x == 2) for x in range(5)] for _ in range(5)]
        self.assertIsNone(bfs_distance(grid, (0, 0), (4, 0)))
        path, _ = astar_search(grid, (0, 0), (4, 0))
        self.assertTrue(check_path(grid, (0, 0), (4, 0), path, None))


if __name__ == "__main__":
    unittest.main()
