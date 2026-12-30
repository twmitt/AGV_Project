"""C 控制模块：AGV-A03-R2 落地模型、动作链/层位角与包络审计专项测试。"""
import math
import unittest

from modules.contracts import Pose
from modules.controller_a03_r2 import (
    A03R2_SPEC, CargoStowState, arm_motion_timeline, camera_roles,
    cargo_within_platform, check_cargo_stow, gripper_clearance,
    ik_angles, inflation_audit, layer_angle_table, layer_joint_angles,
    r2_compare_table, r2_motion_guard, r2_params, required_inflation_cells,
)
from modules.d_a03_planning import GOAL, START, load_world_map
from modules.state_machine import State, next_state


class R2StructureTests(unittest.TestCase):
    def test_landed_model_clearance(self):
        clr = gripper_clearance(A03R2_SPEC)
        self.assertAlmostEqual(clr["arm_shift_x_m"], -0.090)
        self.assertEqual(clr["platform_size_m"], [0.400, 0.320])
        self.assertEqual(clr["cargo_size_m"], [0.260, 0.220, 0.160])
        self.assertAlmostEqual(clr["gripper_opening_m"], 0.380)
        self.assertAlmostEqual(clr["gripper_closed_inner_m"], 0.110)
        self.assertEqual(clr["jaw_stroke_per_finger_mm"], 80.0)
        self.assertAlmostEqual(clr["gripper_cargo_margin_m"], 0.160)
        self.assertAlmostEqual(clr["finger_length_m"], 0.255)
        self.assertAlmostEqual(clr["lidar_clearance_below_platform_m"], 0.070)
        self.assertEqual(clr["down_camera_ref_m"], [0.595, 0.320, 0.0])
        self.assertAlmostEqual(clr["down_camera_front_bumper_clearance_m"], 0.007)
        self.assertEqual(clr["camera_module_count"], 2)
        self.assertFalse(clr["lidar_is_camera"])
        self.assertAlmostEqual(clr["design_radius_m"], 0.40)  # 冻结主线仿真基线

    def test_mechanical_envelope_and_inflation(self):
        spec = A03R2_SPEC
        self.assertAlmostEqual(spec.engineering_mass_kg, 302.85)
        self.assertAlmostEqual(spec.tipping_accel_stow_mps2, 4.561)
        self.assertAlmostEqual(spec.stow_half_diagonal_m, 0.89478)
        self.assertAlmostEqual(spec.stow_rear_overhang_m, -0.85770)
        self.assertEqual(required_inflation_cells(0.20, spec), 5)
        self.assertFalse(spec.radius_conservative_for_r2)

    def test_compare_table_covers_four_items(self):
        rows = r2_compare_table(A03R2_SPEC)
        self.assertEqual(len(rows), 4)
        self.assertEqual([r[0] for r in rows],
                         ["货物位置", "车载货台", "夹爪外观", "相机与臂"])
        self.assertIn("400×320", rows[1][2])
        self.assertIn("380", rows[2][2])

    def test_params_match_main_baseline(self):
        p = r2_params(A03R2_SPEC)
        self.assertEqual(p["resolution_m"], 0.20)
        self.assertEqual(p["inflation_radius_cells"], 2)
        self.assertEqual(p["max_accel_mps2"], 0.30)
        self.assertEqual(p["max_linear_speed_mps"], 0.50)
        self.assertAlmostEqual(p["goal_theta_rad"], math.pi / 2.0)
        self.assertEqual(p["platform_size_m"], [0.400, 0.320])
        self.assertEqual(p["camera_module_count"], 2)
        self.assertFalse(p["lidar_is_camera"])
        self.assertEqual(p["required_inflation_cells_0_20m"], 5)
        self.assertFalse(p["radius_conservative_for_r2"])

    def test_camera_roles_and_cargo_category(self):
        roles = camera_roles(A03R2_SPEC)
        self.assertEqual([r["name"] for r in roles], ["WristCameraHead", "DownCamera"])
        self.assertEqual(roles[0]["codes"], ["AGV-BIN-*", "RACK-*"])
        self.assertEqual(roles[1]["codes"], ["LMK-*"])
        self.assertEqual(roles[1]["ref_m"], [0.595, 0.320, 0.0])
        self.assertAlmostEqual(roles[1]["working_distance_m"], 0.320)

    def test_cargo_fits_on_platform(self):
        self.assertTrue(cargo_within_platform(A03R2_SPEC))
        spec = A03R2_SPEC
        self.assertGreater(spec.cargo_x_min_m, spec.platform_x_min_m)
        self.assertLess(spec.cargo_x_max_m, spec.platform_x_max_m)
        self.assertAlmostEqual(spec.platform_top_y_m, 0.505)
        self.assertLess(spec.lidar_ref_m[2], spec.platform_bottom_z_m)

    def test_layer_angles_ik_and_motion_timeline(self):
        table = layer_angle_table()
        self.assertEqual(sorted(table), ["L1", "L2", "L3", "L4", "L5", "L6"])
        for layer in ("L1", "L3", "L6"):
            row = layer_joint_angles(layer, A03R2_SPEC)
            angles, reach = ik_angles(*row["wrist_axis_target_mm"][:2], A03R2_SPEC)
            self.assertAlmostEqual(angles[0], row["absolute_angles_deg"]["J2_shoulder"], places=4)
            self.assertAlmostEqual(angles[1], row["absolute_angles_deg"]["J3_forearm"], places=4)
            self.assertEqual(angles[2], -90.0)
            self.assertAlmostEqual(reach, row["reach_r_mm"], delta=0.01)
        with self.assertRaises(ValueError):
            layer_joint_angles("L7", A03R2_SPEC)
        timeline = arm_motion_timeline(A03R2_SPEC)
        self.assertEqual([p["phase"] for p in timeline],
                         ["STOW 运输态", "STOW→展开", "展开保持"])
        self.assertAlmostEqual(timeline[-1]["t_s"][1], 4.0)
        with self.assertRaises(ValueError):
            ik_angles(5000.0, 5000.0, A03R2_SPEC)

    def test_inflation_audit_on_official_map(self):
        grid, _ = load_world_map()
        audit = inflation_audit(grid, A03R2_SPEC, start=START, goal=GOAL)
        self.assertEqual(audit["baseline_radius_cells"], 2)
        self.assertEqual(audit["required_radius_cells"], 5)
        self.assertTrue(audit["baseline_reachable"])
        self.assertFalse(audit["required_reachable"])
        self.assertIn("缩短 STOW", audit["conclusion"])


class R2CargoStowGateTests(unittest.TestCase):
    def test_default_stow_passes(self):
        ok, reason, clr = check_cargo_stow(CargoStowState(), A03R2_SPEC)
        self.assertTrue(ok, reason)
        self.assertIn("允许载货行驶", reason)
        self.assertAlmostEqual(clr["gripper_opening_m"], 0.380)
        self.assertIn("400×320", reason)

    def test_all_violations_blocked(self):
        cases = [
            ("臂未收拢", CargoStowState(arm_mode="deployed")),
            ("双爪未张开", CargoStowState(gripper_mode="closed")),
            ("货物悬吊臂端", CargoStowState(cargo_on_board=False)),
            ("货物超出货台", CargoStowState(cargo_in_slot=False)),
            ("LiDAR 被遮挡", CargoStowState(lidar_clear=False)),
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
        self.assertTrue(result["visual_check"]["ok"])
        self.assertEqual(result["visual_check"]["category"], "cargo")
        self.assertGreater(stats["replan_count"], 0)
        self.assertLessEqual(stats["min_pedestrian_distance_m"], 1.0)
        meta = result["a03_r2"]
        self.assertIn("design_checks.json", meta["model_source"])
        self.assertIn("r2_layer_angles.json", meta["motion_source"])
        self.assertEqual(len(meta["camera_roles"]), 2)
        self.assertEqual(len(meta["arm_layer_table"]), 6)
        self.assertEqual(len(meta["arm_motion_timeline"]), 3)
        self.assertEqual(meta["inflation_audit"]["required_radius_cells"], 5)
        self.assertIn("AGV-BIN-001..008", meta["qr_category_policy"])
        last = result["track"][-1]
        x_m, y_m = (GOAL[0] + 0.5) * 0.20, (GOAL[1] + 0.5) * 0.20
        self.assertLessEqual(math.hypot(last["x_m"] - x_m, last["y_m"] - y_m), 0.10)
        self.assertLessEqual(
            math.degrees(abs((last["theta_rad"] - A03R2_SPEC.goal_theta_rad + math.pi) % (2 * math.pi) - math.pi)),
            5.0)


if __name__ == "__main__":
    unittest.main()
