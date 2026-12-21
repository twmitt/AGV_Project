import unittest
from math import pi
from modules.contracts import Pose, Velocity, cell_to_pose
from modules.controller import integrate_pose
from modules.sensor_model import limit_velocity
from modules.state_machine import State, next_state
from modules.vision import decode_qr


class ContractTests(unittest.TestCase):
    def test_cell_center(self):
        self.assertEqual(cell_to_pose((1, 2), 0.1), Pose(0.15000000000000002, 0.25, 0.0))

    def test_motion_manual(self):
        p = integrate_pose(Pose(0, 0, 0), 0.4, 0, 0.1)
        self.assertAlmostEqual(p.x_m, 0.04)
        self.assertAlmostEqual(p.y_m, 0)
        p = integrate_pose(Pose(0, 0, pi / 2), 0.4, 0, 0.1)
        self.assertAlmostEqual(p.y_m, 0.04)

    def test_limits(self):
        self.assertEqual(limit_velocity(Velocity(1, -2), 0.4, 1.2), Velocity(0.4, -1.2))

    def test_safe_stop(self):
        self.assertEqual(next_state(State.PLAN), State.SAFE_STOP)
        self.assertEqual(next_state(State.IDENTIFY, retries=3), State.SAFE_STOP)
        self.assertEqual(next_state(State.DRIVE, timeout=True), State.SAFE_STOP)

    def test_success_flow(self):
        self.assertEqual(next_state(State.START), State.PLAN)
        self.assertEqual(next_state(State.PLAN, path_found=True), State.DRIVE)
        self.assertEqual(next_state(State.DRIVE, arrived=True), State.IDENTIFY)
        self.assertEqual(next_state(State.IDENTIFY, qr_success=True), State.DROP)
        self.assertEqual(next_state(State.DROP), State.DONE)

    def test_empty_image(self):
        self.assertFalse(decode_qr(None)["success"])


if __name__ == "__main__":
    unittest.main()
