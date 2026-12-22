"""B 负责扩展传感器及图像扰动测试。"""
import unittest
import numpy as np

from modules.contracts import Velocity, Pose
from modules.actuator import limit_velocity, velocity_to_wheels, wheels_to_velocity
from modules.image_disturbance import disturb_image
from modules.sensor_model import obstacle_detected, perturb_image


def _blank_grid(size=20):
    return [[0] * size for _ in range(size)]


class ActuatorTests(unittest.TestCase):
    def test_limit(self):
        self.assertEqual(limit_velocity(Velocity(2, -3), 0.4, 1.2),
                         Velocity(0.4, -1.2))

    def test_limit_within_bounds(self):
        self.assertEqual(limit_velocity(Velocity(0.2, 0.5), 0.4, 1.2),
                         Velocity(0.2, 0.5))

    def test_wheels_roundtrip(self):
        cmd = Velocity(0.2, 0.8)
        left, right = velocity_to_wheels(cmd, 0.16)
        self.assertAlmostEqual(wheels_to_velocity(left, right, 0.16).v_mps, 0.2)
        self.assertAlmostEqual(wheels_to_velocity(left, right, 0.16).omega_radps, 0.8)


class ImageDisturbanceTests(unittest.TestCase):
    def setUp(self):
        self.base = np.full((300, 300), 128, dtype=np.uint8)
        self.base[100:200, 100:200] = 255

    def test_brightness_darkens_and_brightens(self):
        dark = disturb_image(self.base, seed=1, brightness=0.6)
        bright = disturb_image(self.base, seed=1, brightness=1.4)
        self.assertLess(dark.mean(), self.base.mean())
        self.assertGreater(bright.mean(), self.base.mean())

    def test_rotation_changes_image_and_keeps_shape(self):
        rotated = disturb_image(self.base, seed=1, angle_deg=20.0)
        self.assertEqual(rotated.shape, self.base.shape)
        self.assertFalse(np.array_equal(rotated, self.base))

    def test_blur_reduces_variance(self):
        noisy = self.base.copy()
        rng = np.random.default_rng(0)
        noisy = np.clip(noisy.astype(np.int16) + rng.integers(-40, 40, noisy.shape),
                        0, 255).astype(np.uint8)
        blurred = disturb_image(noisy, seed=0, blur_kernel=5)
        self.assertLess(blurred.std(), noisy.std())

    def test_seed_reproducible(self):
        a = disturb_image(self.base, seed=42, brightness=0.8, angle_deg=15, blur_kernel=3)
        b = disturb_image(self.base, seed=42, brightness=0.8, angle_deg=15, blur_kernel=3)
        self.assertTrue(np.array_equal(a, b))

    def test_input_unchanged(self):
        copy = self.base.copy()
        disturb_image(self.base, seed=1, brightness=0.7, angle_deg=10, blur_kernel=3)
        self.assertTrue(np.array_equal(self.base, copy))

    def test_perturb_image_compat(self):
        out = perturb_image(self.base, seed=1, brightness=0.9, angle_deg=5)
        self.assertEqual(out.shape, self.base.shape)

    def test_empty_image_raises(self):
        with self.assertRaises(ValueError):
            disturb_image(np.array([]), seed=1)


class ObstacleTests(unittest.TestCase):
    def test_clear_ahead(self):
        grid = _blank_grid()
        self.assertFalse(obstacle_detected(grid, (5, 5), 0.0, 0.5, 0.10))

    def test_obstacle_ahead(self):
        grid = _blank_grid()
        grid[5][10] = 1  # 正前方 +x 方向 5 格
        self.assertTrue(obstacle_detected(grid, (5, 5), 0.0, 1.0, 0.10))

    def test_obstacle_out_of_range(self):
        grid = _blank_grid()
        grid[5][18] = 1  # 13 格远，超出 0.5m(5格)
        self.assertFalse(obstacle_detected(grid, (5, 5), 0.0, 0.5, 0.10))

    def test_obstacle_behind_not_detected(self):
        grid = _blank_grid()
        grid[10][7] = 1  # 身后，扇形之外（放地图中央避免边界干扰）
        self.assertFalse(obstacle_detected(grid, (10, 10), 0.0, 0.5, 0.10))

    def test_obstacle_in_fov_side(self):
        grid = _blank_grid()
        grid[8][8] = 1  # 前方 45° 附近，在 ±60° 扇形内
        self.assertTrue(obstacle_detected(grid, (5, 5), 0.0, 0.6, 0.10))

    def test_pose_input(self):
        grid = _blank_grid()
        # Pose 换算为格坐标 (5.5,5.5)，正前方 ~0.5m 处铺一段障碍带确保命中
        for gy in (5, 6):
            for gx in (10, 11):
                grid[gy][gx] = 1
        pose = Pose(0.55, 0.55, 0.0)
        self.assertTrue(obstacle_detected(grid, pose, 0.0, 1.0, 0.10))

    def test_near_boundary_no_false_alarm(self):
        grid = _blank_grid()
        self.assertFalse(obstacle_detected(grid, (19, 5), 0.0, 0.5, 0.10))


if __name__ == "__main__":
    unittest.main()
