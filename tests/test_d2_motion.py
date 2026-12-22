import unittest
from modules.actuator import velocity_to_wheels, wheels_to_velocity
from modules.contracts import Velocity


class DifferentialDriveTests(unittest.TestCase):
    def test_b_parameters(self):
        command = Velocity(0.20, 1.0)
        left, right = velocity_to_wheels(command, 0.16)
        self.assertAlmostEqual(left, 0.12)
        self.assertAlmostEqual(right, 0.28)
        recovered = wheels_to_velocity(left, right, 0.16)
        self.assertAlmostEqual(recovered.v_mps, command.v_mps)
        self.assertAlmostEqual(recovered.omega_radps, command.omega_radps)

    def test_invalid_wheelbase(self):
        with self.assertRaises(ValueError):
            velocity_to_wheels(Velocity(), 0)
