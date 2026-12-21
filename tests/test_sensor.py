"""B 负责扩展传感器及图像扰动测试。"""
import unittest
from modules.contracts import Velocity
from modules.actuator import limit_velocity


class ActuatorTests(unittest.TestCase):
    def test_limit(self):
        self.assertEqual(limit_velocity(Velocity(2, -3), 0.4, 1.2),
                         Velocity(0.4, -1.2))
