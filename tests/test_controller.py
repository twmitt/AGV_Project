"""C 负责扩展轨迹跟踪测试。"""
import unittest
from modules.contracts import Pose
from modules.kinematics import integrate_pose


class KinematicsTests(unittest.TestCase):
    def test_forward(self):
        self.assertAlmostEqual(integrate_pose(Pose(0, 0, 0), 0.4, 0, 0.1).x_m, 0.04)
