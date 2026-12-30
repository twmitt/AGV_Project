"""C 控制模块：AGV-A03-R2 落地模型、动作链/层位角与包络审计专项测试。"""
import math
import unittest

from modules.contracts import Pose
from modules.controller_a03_r2 import (
    A03R2_SPEC, CargoStowState, _fk_joints_xy, arm_motion_timeline, camera_roles,
    cargo_within_platform, check_cargo_stow, check_pickplace_gate,
    execute_pickplace, gripper_clearance, ik_angles, inflation_audit,
    layer_angle_table, layer_clearance_audit, layer_joint_angles,
    pickplace_audit, pickplace_cargo_states, pickplace_clearance_audit,
    pickplace_events, pickplace_phase_at, pickplace_phases, pickplace_plan,
    pickplace_timeline, pickplace_waypoints, r2_compare_table, r2_motion_guard,
    r2_params, required_inflation_cells,
)
from modules.controller_a03 import check_deploy_safety
from modules.d_a03_planning import GOAL, START, load_world_map
from modules.map_model import map_inflate
from modules.simulation import run_mission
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
        self.assertEqual(clr["required_inflation_cells_0_10m"], 9)
        self.assertEqual(clr["docking_tcp_x_mm"], 700.0)
        self.assertEqual(clr["docking_wrist_axis_x_mm"], 650.0)
        self.assertEqual(clr["tool_tcp_offset_from_wrist_mm"], [50.0, -497.0])
        self.assertEqual(clr["arm_reach_limit_mm"], 1800.0)
        self.assertAlmostEqual(clr["pickplace_duration_s"], 8.0)

    def test_mechanical_envelope_and_inflation(self):
        spec = A03R2_SPEC
        self.assertAlmostEqual(spec.engineering_mass_kg, 302.85)
        self.assertAlmostEqual(spec.tipping_accel_stow_mps2, 4.561)
        self.assertAlmostEqual(spec.stow_half_diagonal_m, 0.89478)
        self.assertAlmostEqual(spec.stow_rear_overhang_m, -0.85770)
        self.assertEqual(required_inflation_cells(0.20, spec), 5)
        self.assertEqual(required_inflation_cells(0.10, spec), 9)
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
            self.assertEqual(row["docking_tcp_x_mm"], 700.0)
            self.assertEqual(row["docking_wrist_axis_x_mm"], 650.0)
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
        self.assertFalse(r2_motion_guard(p0, Pose(0.0, 0.0, 0.10), 0.05, A03R2_SPEC))  # 角速度超限
        self.assertFalse(r2_motion_guard(p0, p1, 0.0, A03R2_SPEC))


class R2PickPlaceClosedLoopTests(unittest.TestCase):
    def test_pickplace_plan_and_audit(self):
        plan = pickplace_plan("L3")
        self.assertEqual(plan["selected_layer"], "L3")
        self.assertEqual(len(pickplace_phases(plan)), 9)
        self.assertEqual(len(pickplace_events(plan)), 6)
        self.assertEqual(len(pickplace_cargo_states(plan)), 4)
        self.assertEqual(len(pickplace_waypoints(plan)), 10)
        self.assertAlmostEqual(plan["duration_s"], 8.0)
        self.assertEqual(plan["frame_count"], 81)
        audit = pickplace_audit(A03R2_SPEC)
        self.assertTrue(audit["consistent"], audit)
        self.assertEqual(audit["shoulder_world_xy_mm"], [10.0, 650.0])
        self.assertEqual(audit["tool_tcp_offset_from_wrist_mm"], [50.0, -497.0])
        self.assertEqual(audit["tightest_layer"], "L6")
        self.assertAlmostEqual(audit["min_frame_reach_margin_mm"], 33.02, delta=0.01)
        self.assertAlmostEqual(audit["ik_fk_max_error_mm"], 0.0)
        with self.assertRaises(ValueError):
            pickplace_plan("L7")

    def test_phase_event_and_cargo_state_lookup(self):
        plan = pickplace_plan()
        self.assertEqual(pickplace_phase_at(0.2, plan)["phase"], "STOW_HOLD")
        self.assertEqual(pickplace_phase_at(2.4, plan)["phase"], "GRASP")
        self.assertEqual(pickplace_phase_at(2.6, plan)["events"], ["GRASP_COMPLETE"])
        self.assertEqual(pickplace_phase_at(2.6, plan)["cargo_state"], "GRASPED")
        self.assertEqual(pickplace_phase_at(5.4, plan)["events"], ["RELEASE_COMPLETE"])
        self.assertEqual(pickplace_phase_at(5.4, plan)["cargo_state"], "ON_SHELF")
        self.assertEqual(pickplace_phase_at(8.0, plan)["phase"], "RESTOW")
        self.assertEqual(pickplace_phase_at(8.0, plan)["cargo_state"], "ON_SHELF")

    def test_state_switch_gates(self):
        spec = A03R2_SPEC
        for action, event in (
                ("LIFT", "GRASP_COMPLETE"), ("TRANSFER", "DECK_CLEAR"),
                ("RETRACT", "RELEASE_COMPLETE"), ("DRIVE", "RESTOW_COMPLETE")):
            ok, why = check_pickplace_gate([], action, spec)
            self.assertFalse(ok, f"空事件不应放行 {action}")
            self.assertIn("禁止", why)
            ok, why = check_pickplace_gate([event], action, spec)
            self.assertTrue(ok, why)
            self.assertIn(event, why)
        ok, _ = check_pickplace_gate(["RELEASE_COMPLETE"], "DRIVE", spec)
        self.assertFalse(ok)  # 未回 STOW 不得行驶
        self.assertFalse(check_pickplace_gate(["FAKE_EVENT"], "LIFT", spec)[0])
        self.assertFalse(check_pickplace_gate([], "JUMP", spec)[0])

    def test_builtin_fallback_matches_a_plan(self):
        import modules.controller_a03_r2 as r2
        old = r2._R2_PICKPLACE_FILE
        try:
            r2._R2_PICKPLACE_FILE = old.parent / "__missing_pickplace_plan.json"
            plan = pickplace_plan()
            self.assertEqual(plan["source"], "builtin_fallback")
            self.assertEqual(len(pickplace_phases(plan)), 9)
            self.assertEqual(len(pickplace_events(plan)), 6)
            self.assertEqual(len(pickplace_cargo_states(plan)), 4)
            self.assertEqual(len(pickplace_waypoints(plan)), 10)
            self.assertTrue(pickplace_audit(A03R2_SPEC)["consistent"])
        finally:
            r2._R2_PICKPLACE_FILE = old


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


class R2PickplaceExecutionTests(unittest.TestCase):
    """A 的 81 帧逐帧下发、事件门控与 A 文档 §6 车体/货台避让复核。"""

    def test_timeline_matches_a_csv(self):
        frames = pickplace_timeline()
        self.assertEqual(len(frames), A03R2_SPEC.pickplace_frame_count)
        self.assertAlmostEqual(frames[0]["t_s"], 0.0)
        self.assertAlmostEqual(frames[-1]["t_s"], A03R2_SPEC.pickplace_duration_s)
        self.assertEqual(frames[0]["angles_deg"], [140.0, 45.0, -90.0])
        grasp = [f for f in frames if abs(f["t_s"] - 2.6) < 1e-6][0]
        self.assertEqual(grasp["cargo_state"], "GRASPED")
        self.assertAlmostEqual(grasp["jaw_open_mm"], 220.0)
        self.assertAlmostEqual(grasp["tcp_xy_mm"][1], 505.0, places=1)
        self.assertEqual(frames[-1]["cargo_state"], "ON_SHELF")

    def test_fk_reproduces_a_keyframes(self):
        for angles, elbow, wrist, tcp in (
            ((140.0, 45.0, -90.0), (-717.74, 1260.65), (-116.70, 1861.69), (-66.70, 1364.69)),
            ((113.419, -37.695, -90.0), (-367.59, 1521.74), (305.0, 1002.0), (355.0, 505.0)),
        ):
            e, w, t = _fk_joints_xy(angles)
            for got, want in ((e, elbow), (w, wrist), (t, tcp)):
                self.assertAlmostEqual(got[0], want[0], places=1)
                self.assertAlmostEqual(got[1], want[1], places=1)

    def test_execute_pickplace_all_gates_pass(self):
        ok, reason, detail = execute_pickplace()
        self.assertTrue(ok, reason)
        self.assertEqual(detail["executed_frames"], 81)
        self.assertEqual(len(detail["events_fired"]), 6)
        self.assertEqual(len(detail["gate_checks"]), 4)
        self.assertTrue(all(detail["gate_checks"].values()))
        self.assertLessEqual(detail["max_joint_rate_dps"], 180.0)
        self.assertGreaterEqual(len(detail["frames_sample"]), 8)

    def test_execute_pickplace_rejects_invalid_inputs(self):
        ok, reason, _ = execute_pickplace("L9")
        self.assertFalse(ok)
        self.assertIn("未知层号", reason)
        frames = pickplace_timeline()
        bad_jaw = [dict(f) for f in frames]
        bad_jaw[30]["jaw_open_mm"] = 500.0
        ok, reason, _ = execute_pickplace(timeline=bad_jaw)
        self.assertFalse(ok)
        self.assertIn("夹爪开口", reason)
        bad_rate = [dict(f) for f in frames]
        bad_rate[30]["angles_deg"] = [30.0, 30.0, -90.0]
        ok, reason, _ = execute_pickplace(timeline=bad_rate)
        self.assertFalse(ok)
        self.assertIn("角速率", reason)

    def test_clearance_audit_default_and_all_layers(self):
        audit = pickplace_clearance_audit()
        self.assertTrue(audit["ok"], audit["reason"])
        self.assertEqual(audit["frames_checked"], 81)
        self.assertEqual(audit["max_penetration_mm"], 0.0)
        self.assertEqual(audit["expected_contact_frames"], 5)
        self.assertGreater(audit["min_noncontact_clearance_mm"], 0.0)
        layers = layer_clearance_audit()
        self.assertTrue(layers["all_layers_clear"])
        self.assertEqual(len(layers["layers"]), 6)
        self.assertEqual(layers["tightest_layer"], "L6")
        self.assertEqual(layers["layers"]["L6"]["reach_margin_mm"], 33.02)

    def test_simulation_executor_failure_enters_safe_stop(self):
        from pathlib import Path as _FsPath
        grid, _ = load_world_map()
        qr = _FsPath(__file__).resolve().parents[1] / "data" / "qr_dataset" / "base.png"
        result = run_mission(
            grid, START, GOAL, str(qr),
            r2_params(), goal_theta_rad=A03R2_SPEC.goal_theta_rad,
            arm_enabled=True, deploy_checker=check_deploy_safety,
            pickplace_executor=lambda pose, cmd, ped: (False, "测试门控拒绝", {"tag": "reject"}),
        )
        self.assertEqual(result["state"], "SAFE_STOP")
        self.assertFalse(result["deploy_check"]["safe"])
        self.assertFalse(result["deploy_check"]["pickplace_ok"])
        self.assertIn("测试门控拒绝", result["deploy_check"]["reason"])
        self.assertEqual(result["pickplace_execution"], {"tag": "reject"})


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
        pp = meta["arm_pickplace"]
        self.assertTrue(pp["audit"]["consistent"])
        self.assertEqual(len(pp["phases"]), 9)
        self.assertEqual(len(pp["events"]), 6)
        self.assertEqual(len(pp["cargo_state_machine"]), 4)
        self.assertEqual(len(pp["waypoints"]), 10)
        self.assertEqual(len(pp["layer_variants"]), 6)
        self.assertTrue(all(pp["gate_checks"].values()))
        self.assertTrue(result["deploy_check"]["pickplace_ok"])
        self.assertEqual(pp["execution"]["executed_frames"], 81)
        self.assertEqual(len(pp["execution"]["events_fired"]), 6)
        self.assertTrue(pp["clearance_audit"]["ok"])
        self.assertTrue(pp["layer_clearance_audit"]["all_layers_clear"])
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
