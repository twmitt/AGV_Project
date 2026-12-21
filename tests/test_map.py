"""A 在实现 map_inflate 后补充测试。"""
import unittest
from modules.vehicle_model import radius_cells


class VehicleTests(unittest.TestCase):
    def test_radius(self):
        self.assertEqual(radius_cells(0.1, 0.1), 1)
        self.assertEqual(radius_cells(0.11, 0.1), 2)
