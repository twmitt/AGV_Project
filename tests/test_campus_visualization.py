"""核对校园底图配色和路线坐标。"""
import importlib.util
import tempfile
import unittest
from pathlib import Path

import cv2
import numpy as np


@unittest.skipUnless(importlib.util.find_spec("modules.campus_map"), "A 的校园地图尚未合入")
class CampusVisualizationTests(unittest.TestCase):
    def test_route_uses_campus_coordinates_and_palette(self):
        from modules import campus_map
        from modules.astar import astar_plan
        from modules.campus_visualization import save_campus_path_image
        from tools.build_campus_map import PAD, CELL

        start, goal = campus_map.start_goal()
        path = astar_plan(campus_map.inflate_map(), start, goal)
        self.assertGreater(len(path), 2)
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory) / "campus.png"
            save_campus_path_image(path, output)
            image = cv2.imdecode(np.fromfile(str(output), dtype=np.uint8), cv2.IMREAD_COLOR)
            x, y = path[1]
            pixel = image[54 + PAD + y * CELL + CELL // 2, PAD + x * CELL + CELL // 2]
            self.assertTrue(np.array_equal(pixel, [210, 105, 30]))


if __name__ == "__main__":
    unittest.main()
