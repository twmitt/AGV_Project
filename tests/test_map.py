"""A 负责的地图与尺寸测试：膨胀规则、边界处理、窄通道与非法输入。"""
import unittest

from modules.map_model import map_inflate
from modules.vehicle_model import radius_cells


class VehicleTests(unittest.TestCase):
    def test_radius(self):
        # 依据 D1 文档：半径 0.10m / 分辨率 0.10m = 1 格；0.11m 向上取整 = 2 格
        self.assertEqual(radius_cells(0.1, 0.1), 1)
        self.assertEqual(radius_cells(0.11, 0.1), 2)


class InflateTests(unittest.TestCase):
    def test_single_obstacle_radius_one(self):
        """单格障碍 R=1：3x3 邻域（含对角）全变禁行。"""
        grid = [[0] * 5 for _ in range(5)]
        grid[2][2] = 1
        out = map_inflate(grid, 1)
        for y in range(1, 4):
            for x in range(1, 4):
                self.assertEqual(out[y][x], 1, (x, y))
        self.assertEqual(out[0][0], 0)
        self.assertEqual(out[4][4], 0)

    def test_diagonal_corner_blocked(self):
        """含对角膨胀：障碍斜对角的格子也被封住，防 A* 切角。"""
        grid = [[0] * 3 for _ in range(3)]
        grid[1][1] = 1
        out = map_inflate(grid, 1)
        # (0,0) 是 (1,1) 的斜对角，必须被封
        self.assertEqual(out[0][0], 1)
        self.assertEqual(out[2][2], 1)

    def test_radius_zero_keeps_obstacles_only(self):
        """R=0 时只保留原障碍，不扩张。"""
        grid = [[0, 0, 0], [0, 1, 0], [0, 0, 0]]
        out = map_inflate(grid, 0)
        self.assertEqual(out, grid)

    def test_does_not_mutate_input(self):
        """必须返回新地图，不能改原地图。"""
        grid = [[0, 0], [0, 1]]
        snapshot = [row[:] for row in grid]
        map_inflate(grid, 1)
        self.assertEqual(grid, snapshot)

    def test_boundary_no_index_error(self):
        """障碍在角落时膨胀不越界、不报错。"""
        grid = [[1, 0], [0, 0]]
        out = map_inflate(grid, 2)  # 半径大于到边界距离
        self.assertEqual(out[0][0], 1)
        self.assertEqual(len(out), 2)

    def test_narrow_corridor_blocked(self):
        """窄通道：宽度 3 格、R=1 时膨胀后中间只剩 1 格可通行。"""
        # 5 行 5 列，第1列和第3列是墙，中间第2列是通道
        grid = [[0] * 5 for _ in range(5)]
        for y in range(5):
            grid[y][1] = 1
            grid[y][3] = 1
        out = map_inflate(grid, 1)
        # 通道列 x=2 被两侧墙的 R=1 膨胀夹住，全部禁行
        for y in range(5):
            self.assertEqual(out[y][2], 1, "窄通道应被膨胀堵死，y=%d" % y)

    def test_invalid_radius(self):
        with self.assertRaises(ValueError):
            map_inflate([[0]], -1)

    def test_non_rectangular_grid(self):
        with self.assertRaises(ValueError):
            map_inflate([[0, 0], [0]], 1)

    def test_empty_grid(self):
        self.assertEqual(map_inflate([], 1), [])


if __name__ == "__main__":
    unittest.main()
