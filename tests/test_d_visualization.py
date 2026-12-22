import tempfile
import unittest
from pathlib import Path

import cv2
import numpy as np
from demo_astar import example_grid, START, GOAL
from modules.astar import astar_plan
from modules.path_visualization import save_path_image
from modules.vision_evaluation import GRADIENTS, standard_image, perturb


class DOutputTests(unittest.TestCase):
    def test_png(self):
        grid = example_grid()
        with tempfile.TemporaryDirectory() as folder:
            file = Path(folder) / "path.png"
            save_path_image(grid, astar_plan(grid, START, GOAL), START, GOAL, file)
            image = cv2.imdecode(np.fromfile(file, dtype=np.uint8), cv2.IMREAD_COLOR)
            self.assertIsNotNone(image)
            self.assertEqual(image.shape[2], 3)

    def test_b_image_and_disturbances(self):
        image, box = standard_image()
        self.assertEqual(image.shape, (480, 640, 3))
        for kind, values in GRADIENTS.items():
            with self.subTest(kind=kind):
                a = perturb(image, kind, values[-1], 42, box)
                b = perturb(image, kind, values[-1], 42, box)
                self.assertEqual(a.shape, image.shape)
                self.assertTrue(np.array_equal(a, b))
