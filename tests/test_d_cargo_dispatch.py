import unittest

from modules.d_a03_planning import GOAL, START
from modules.d_cargo_dispatch import plan_cargo_delivery
from modules.vision_evaluation import standard_image


class CargoDispatchTests(unittest.TestCase):
    def test_cargo_selects_target_and_plans(self):
        image, _ = standard_image("AGV-BIN-001")
        result = plan_cargo_delivery(image, {"AGV-BIN-001": GOAL})
        self.assertTrue(result["ok"])
        self.assertEqual(result["path"][0], START)
        self.assertEqual(result["path"][-1], GOAL)
        self.assertAlmostEqual(result["length_m"], 10.4)

    def test_missing_or_wrong_code_does_not_dispatch(self):
        shelf, _ = standard_image("RACK-A1-L1")
        cargo, _ = standard_image("AGV-BIN-002")
        self.assertEqual(plan_cargo_delivery(shelf, {})["reason"], "not_cargo_code")
        self.assertEqual(plan_cargo_delivery(cargo, {})["reason"], "destination_not_found")
        self.assertFalse(plan_cargo_delivery(None, {})["ok"])

    def test_blocked_destination_does_not_dispatch(self):
        image, _ = standard_image("AGV-BIN-001")
        result = plan_cargo_delivery(image, {"AGV-BIN-001": (0, 0)})
        self.assertEqual(result["reason"], "destination_unreachable")
        self.assertEqual(result["path"], [])
