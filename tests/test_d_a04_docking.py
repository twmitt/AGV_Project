"""A04 六层分层对接格枚举、几何门控与主线接线测试。"""
import copy
import json
import unittest
from pathlib import Path

from modules.contracts import Pose, Velocity
from modules.d_a04_docking import (A04_SPEC, docking_audit, enumerate_dock_cells,
                                   lift_mm_for_layer, make_pickplace_executor)
from modules.d_a03_planning import load_world_map
from modules.d_delivery_task import run_delivery_task
from modules.vision_evaluation import standard_image

ROOT = Path(__file__).resolve().parents[1]


class A04DockingTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.grid, cls.res = load_world_map()
        cls.docks = enumerate_dock_cells(cls.grid, cls.res)
        cls.cfg = json.loads((ROOT / "config/d_delivery_example.json").read_text(encoding="utf-8"))

    def test_dock_cells_are_enumerated_and_face_shelf(self):
        self.assertEqual(len(self.docks), 136)
        self.assertEqual(len({d["shelf_id"] for d in self.docks}), 6)
        for d in self.docks:
            self.assertAlmostEqual(d["face_m"], 0.5, places=3)
            self.assertGreaterEqual(d["steps_from_start"], 0)

    def test_layer_lift_table(self):
        expected = {0.3: -170.0, 0.6: 130.0, 0.9: 430.0,
                    1.2: 730.0, 1.5: 1030.0, 1.8: 1330.0}
        for h, lift in expected.items():
            self.assertAlmostEqual(lift_mm_for_layer(h), lift)

    def test_docking_geometry_nominal_and_slot_clearance(self):
        dock = self.docks[0]
        pose = Pose((dock["cell_world"][0] + 0.5) * self.res,
                    (dock["cell_world"][1] + 0.5) * self.res, dock["theta_rad"])
        ok, reason, detail = docking_audit(pose, dock["theta_rad"], 1.8)
        self.assertTrue(ok, reason)
        self.assertEqual(detail["tote_in_mm"], [0.0, 276.0])
        self.assertEqual(detail["tine_in_mm"], [-45.0, 320.0])
        self.assertEqual(detail["tine_bottom_extended_mm"], 8.0)
        self.assertEqual(detail["tine_bottom_after_lower_mm"], -12.0)
        self.assertEqual(detail["lip_bottom_after_lower_mm"], 0.0)
        self.assertEqual(detail["slot_side_margin_mm"], 3.0)
        self.assertEqual(len(detail["frames"]), 6)

    def test_parking_overshoot_allowed_but_undershoot_rejected(self):
        dock = self.docks[0]
        cx = (dock["cell_world"][0] + 0.5) * self.res
        cy = (dock["cell_world"][1] + 0.5) * self.res
        theta = dock["theta_rad"]
        # 朝货架前冲 0.075 m（T2 到位误差内）仍可完整落板
        forward = Pose(cx + 0.075 * __import__("math").cos(theta),
                       cy + 0.075 * __import__("math").sin(theta), theta)
        ok, reason, detail = docking_audit(forward, theta, 1.8)
        self.assertTrue(ok, reason)
        self.assertGreaterEqual(detail["tine_tip_margin_mm"], 0)
        # 后溜 0.075 m 时料箱后壁过不了层口，必须拒绝
        backward = Pose(cx - 0.075 * __import__("math").cos(theta),
                        cy - 0.075 * __import__("math").sin(theta), theta)
        ok, reason, _ = docking_audit(backward, theta, 1.8)
        self.assertFalse(ok)
        self.assertEqual(reason, "tote_not_fully_on_shelf")

    def test_executor_rejects_moving_and_misaligned(self):
        dock = self.docks[0]
        pose = Pose((dock["cell_world"][0] + 0.5) * self.res,
                    (dock["cell_world"][1] + 0.5) * self.res, dock["theta_rad"])
        ex = make_pickplace_executor({"goal_theta_rad": dock["theta_rad"], "height_m": 1.8})
        ok, reason, _ = ex(pose, Velocity(0.1, 0.0), [])
        self.assertFalse(ok)
        self.assertIn("未停稳", reason)
        bad = Pose(pose.x_m, pose.y_m, dock["theta_rad"] + 0.2)
        ok, reason, _ = ex(bad, Velocity(), [])
        self.assertFalse(ok)
        self.assertIn("航向", reason)
        ok, reason, _ = ex(pose, Velocity(), [])
        self.assertTrue(ok, reason)

    def test_delivery_task_a04_gate_enabled_and_disabled(self):
        cargo = standard_image("AGV-BIN-001")[0]
        target = next(iter(self.cfg["orders"].values()))["target_qr"]
        arrival = standard_image(target)[0]
        enabled = run_delivery_task(cargo, arrival, self.cfg)
        self.assertEqual(enabled["state"], "DONE")
        self.assertTrue(enabled["deploy_check"]["pickplace_ok"])
        self.assertEqual(enabled["deploy_check"]["pickplace_reason"], "a04_docking_ok")
        self.assertIn("frames", enabled["pickplace_execution"])
        disabled_cfg = copy.deepcopy(self.cfg)
        disabled_cfg.pop("a04_shelf_access")
        disabled = run_delivery_task(cargo, arrival, disabled_cfg)
        self.assertEqual(disabled["state"], "DONE")
        self.assertNotIn("pickplace_execution", disabled)


if __name__ == "__main__":
    unittest.main()
