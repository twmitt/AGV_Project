"""A04 六层分层对接格枚举、几何门控与主线接线测试。"""
import copy
import json
import unittest
from pathlib import Path

from modules.contracts import Pose, Velocity
from modules.d_a04_docking import (A04_SPEC, docking_audit, enumerate_dock_cells,
                                   lift_mm_for_layer, load_world_map_rev2,
                                   make_pickplace_executor, shelf_back_side,
                                   shelf_blocks_for_spec)
from modules.d_a03_planning import GOAL, START, bfs_steps, load_world_map
from modules.d_delivery_task import run_delivery_task
from modules.vision_evaluation import standard_image

ROOT = Path(__file__).resolve().parents[1]


class A04DockingTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.grid, cls.res = load_world_map_rev2()
        cls.docks = enumerate_dock_cells(cls.grid, cls.res)
        cls.cfg = json.loads((ROOT / "config/d_delivery_example.json").read_text(encoding="utf-8"))

    def test_dock_cells_are_enumerated_and_face_shelf(self):
        # Rev.2：只保留正面（朝中央通道）60 格：A1 13 / A2 11 / A3 6 / B1 13 / B2 11 / B3 6
        self.assertEqual(len(self.docks), 60)
        self.assertEqual(len({d["shelf_id"] for d in self.docks}), 6)
        per_shelf = {}
        for d in self.docks:
            per_shelf[d["shelf_id"]] = per_shelf.get(d["shelf_id"], 0) + 1
        self.assertEqual(per_shelf, {"RACK_A1": 13, "RACK_A2": 11, "RACK_A3": 6,
                                     "RACK_B1": 13, "RACK_B2": 11, "RACK_B3": 6})
        import math as _m
        for d in self.docks:
            self.assertAlmostEqual(d["face_m"], 0.5, places=3)
            self.assertGreaterEqual(d["steps_from_start"], 0)
            # A 排正面朝北（theta=+90°）、B 排正面朝南（theta=-90°），绝不取背面朝向
            want = _m.pi / 2 if d["shelf_id"].startswith("RACK_A") else -_m.pi / 2
            self.assertAlmostEqual(d["theta_rad"], want)
        # 含背面时共 144 格（60 正面 + 84 背面），背面格被 front_only 剔除
        every = enumerate_dock_cells(self.grid, self.res, front_only=False)
        self.assertEqual(len(every), 144)

    def test_shelf_occupancy_is_three_cells_and_loader_idempotent(self):
        # A包parameters.json与主线config/a03_map_raw.json均已按Rev.2写成3格：
        # A1世界y=28..30、B1世界y=18..20。此时shelf_blocks_for_spec不再外扩，
        # D的load_world_map_rev2也不应再增加障碍。
        blocks, extra = shelf_blocks_for_spec()
        self.assertEqual(len(extra), 0)
        a1 = [b for b in blocks if b[4] == "RACK_A1"][0]
        b1 = [b for b in blocks if b[4] == "RACK_B1"][0]
        self.assertEqual((a1[2], a1[3]), (28, 30))
        self.assertEqual((b1[2], b1[3]), (18, 20))
        self.assertEqual(self.grid[30][5], 1)
        self.assertEqual(self.grid[18][5], 1)
        raw, _ = load_world_map()
        self.assertEqual(self.grid, raw)
        # 原始栅格（未膨胀）四邻域最短路 23 步：曼哈顿 19 步 + 绕 B 排 3 格货架 4 步；
        # 膨胀 R=2 后主线为 27 步（见 test_d_a03_planning）。
        self.assertEqual(bfs_steps(self.grid, START, GOAL), 23)
        # 兼容旧2格块（400投影）：仍自动向背面补1格，共68格；对3格块幂等。
        two_cell = [(b[0], b[1], b[2], b[3] - 1, b[4]) if shelf_back_side(b[4]) > 0
                    else (b[0], b[1], b[2] + 1, b[3], b[4]) for b in blocks]
        extended, added = shelf_blocks_for_spec(blocks=two_cell)
        self.assertEqual(len(added), 68)
        self.assertEqual([b[:5] for b in extended], [b[:5] for b in blocks])
        _, again = shelf_blocks_for_spec(blocks=extended)
        self.assertEqual(len(again), 0)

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
        # Rev.2 名义停靠（面距 500）：料箱后壁进层口 102、叉尖进 390
        self.assertEqual(detail["tote_in_mm"], [102.0, 378.0])
        self.assertEqual(detail["tine_in_mm"], [-140.0, 390.0])
        self.assertEqual(detail["tine_tip_margin_mm"], 110.0)
        self.assertEqual(detail["tote_tip_margin_mm"], 122.0)
        self.assertEqual(detail["tine_bottom_extended_mm"], 8.0)
        self.assertEqual(detail["tine_bottom_after_lower_mm"], -12.0)
        self.assertEqual(detail["lip_bottom_after_lower_mm"], 0.0)
        self.assertEqual(detail["slot_side_margin_mm"], 3.0)
        self.assertEqual(len(detail["frames"]), 6)

    def test_parking_overshoot_and_rollback_within_tolerance(self):
        dock = self.docks[0]
        cx = (dock["cell_world"][0] + 0.5) * self.res
        cy = (dock["cell_world"][1] + 0.5) * self.res
        theta = dock["theta_rad"]
        # Rev.2 ±75 mm：前冲 75 叉尖仍有 35 mm 余量；后溜 75 料箱后壁仍进层口 27 mm
        forward = Pose(cx + 0.075 * __import__("math").cos(theta),
                       cy + 0.075 * __import__("math").sin(theta), theta)
        ok, reason, detail = docking_audit(forward, theta, 1.8)
        self.assertTrue(ok, reason)
        self.assertEqual(detail["tine_tip_margin_mm"], 35.0)
        backward = Pose(cx - 0.075 * __import__("math").cos(theta),
                        cy - 0.075 * __import__("math").sin(theta), theta)
        ok, reason, detail = docking_audit(backward, theta, 1.8)
        self.assertTrue(ok, reason)
        self.assertEqual(detail["tote_in_mm"][0], 27.0)
        # 超出 ±80 mm 到位公差：门控直接拒绝（面距超限）
        far = Pose(cx - 0.10 * __import__("math").cos(theta),
                   cy - 0.10 * __import__("math").sin(theta), theta)
        ok, reason, _ = docking_audit(far, theta, 1.8)
        self.assertFalse(ok)
        self.assertEqual(reason, "dock_face_distance_out_of_range")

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
