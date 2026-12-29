"""C 控制模块：AGV-A03-R2 改装方案载货姿态与低重心控制专项测试。"""
import math
import unittest

from modules.contracts import Pose
from modules.controller_a03_r2 import (
    A03R2_SPEC, CargoStowState, check_cargo_stow, gripper_clearance,
    r2_compare_table, r2_motion_guard, r2_params,
)
from modules.d_a03_planning import GOAL, START, load_world_map
from modules.state_machine import State, next_state


class R2StructureTests(unittest.TestCase):
    def test_gripper_clearance_gain(self):
        clr = gripper_clearance(A03R2_SPEC)
        self.assertAlmostEqual(clr["legacy_length_m"], 0.255)
        self.assertAlmostEqual(clr["new_length_m"], 0.185)
        self.assertAlmostEqual(clr["shorten_m"], 0.070)
        self.assertAlmostEqual(clr["legacy_tip_z_m"], -0.060)
        self.assertAlmostEqual(clr["new_tip_z_m"], 0.010)
        self.assertAlmostEqual(clr["design_radius_m"], 0.40)  # 不缩小安全圆

    def test_compare_table_covers_four_items(self):
        rows = r2_compare_table(A03R2_SPEC)
        self.assertEqual(len(rows), 4)
        self.assertEqual([r[0] for r in rows], ["货物位置", "中轴货架", "下挂抓爪", "载货姿态"])
        self.assertIn("260×220", rows[1][2])
        self.assertIn("185", rows[2][2])

    def test_params_match_main_baseline(self):
        p = r2_params(A03R2_SPEC)
        self.assertEqual(p["resolution_m"], 0.20)
        self.assertEqual(p["inflation_radius_cells"], 2)
        self.assertEqual(p["max_accel_mps2"], 0.30)
        self.assertEqual(p["max_linear_speed_mps"], 0.50)
        self.assertAlmostEqual(p["goal_theta_rad"], math.pi / 2.0)
        self.assertEqual(p["shelf_slot_m"], [0.260, 0.220])


class R2CargoStowGateTests(unittest.TestCase):
    def test_default_stow_passes(self):
        ok, reason, clr = check_cargo_stow(CargoStowState(), A03R2_SPEC)
        self.assertTrue(ok, reason)
        self.assertIn("允许载货行驶", reason)
        self.assertAlmostEqual(clr["clearance_gain_m"], 0.070)

    def test_all_violations_blocked(self):
        cases = [
            ("臂未收拢", CargoStowState(arm_mode="deployed")),
            ("双爪未张开", CargoStowState(gripper_mode="closed")),
            ("货物悬吊臂端", CargoStowState(cargo_on_board=False)),
            ("货物超出槽位", CargoStowState(cargo_in_slot=False)),
            ("托盘挡 LiDAR", CargoStowState(lidar_clear=False)),
            ("速度超限", CargoStowState(speed_mps=0.60)),
            ("加速度超限", CargoStowState(accel_mps2=0.45)),
        ]
        for label, state in cases:
            with self.subTest(label):
                ok, reason, _ = check_cargo_stow(state, A03R2_SPEC)
                self.assertFalse(ok, f"{label} 应被拦截")
                self.assertIn("禁止", reason)

    def test_motion_guard(self):
        p0, p1 = Pose(0.0, 0.0, 0.0), Pose(0.02, 0.0, 0.0)  # 0.40 m/s
        self.assertTrue(r2_motion_guard(p0, p1, 0.05, A03R2_SPEC))
        self.assertFalse(r2_motion_guard(p0, Pose(0.10, 0.0, 0.0), 0.05, A03R2_SPEC))
        self.assertFalse(r2_motion_guard(p0, p1, 0.0, A03R2_SPEC))


class R2StateMachineAndMapTests(unittest.TestCase):
    def test_frozen_flow_unchanged(self):
        flow = [State.START, State.PLAN, State.DRIVE, State.IDENTIFY, State.DROP, State.DONE]
        events = [{}, {"path_found": True}, {"arrived": True}, {"qr_success": True}, {}]
        for state, ev in zip(flow, events):
            self.assertEqual(next_state(state, **ev), flow[flow.index(state) + 1])

    def test_cargo_stow_ready_gate(self):
        self.assertEqual(next_state(State.DROP, cargo_stow_ready=True), State.DONE)
        self.assertEqual(next_state(State.DROP, cargo_stow_ready=False), State.SAFE_STOP)

    def test_official_world_map_alignment(self):
        grid, res = load_world_map()
        self.assertEqual((len(grid[0]), len(grid)), (50, 40))
        self.assertAlmostEqual(res, 0.20)
        self.assertEqual(START, (14, 4))
        self.assertEqual(GOAL, (37, 33))


class R2EndToEndTests(unittest.TestCase):
    def test_r2_mission_pass(self):
        from modules.controller_a03_r2_mission import run_a03_r2_mission
        result, _ = run_a03_r2_mission(draw=False)
        stats = result["avoidance"]["stats"]
        self.assertEqual(result["state"], "DONE")
        self.assertEqual(stats["total_collisions"], 0)
        self.assertTrue(result["cargo_stow_check"]["ok"])
        self.assertTrue(result["deploy_check"]["safe"])
        self.assertGreater(stats["replan_count"], 0)
        self.assertLessEqual(stats["min_pedestrian_distance_m"], 1.0)
        last = result["track"][-1]
        x_m, y_m = (GOAL[0] + 0.5) * 0.20, (GOAL[1] + 0.5) * 0.20
        self.assertLessEqual(math.hypot(last["x_m"] - x_m, last["y_m"] - y_m), 0.10)
        self.assertLessEqual(
            math.degrees(abs((last["theta_rad"] - A03R2_SPEC.goal_theta_rad + math.pi) % (2 * math.pi) - math.pi)),
            5.0)


if __name__ == "__main__":
    unittest.main()
