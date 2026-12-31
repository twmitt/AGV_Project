"""AGV-A04 控制模块单元测试（C 负责，切换车型后的主回归用例）。"""
import math
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from modules.contracts import Pose, Velocity
from modules.controller_a03 import (
    a03_avoidance_config, check_deploy_safety, limit_acceleration,
    mecanum_forward, mecanum_inverse,
)
from modules.controller_a04 import (
    A04_PHASES, A04_SPEC, A04TaskController, A04Lidar, A04StowState,
    a04_motion_guard, a04_params, check_a04_stow, inflation_audit,
    layer_height_mm, lift_duration_s, lift_to_scan_mm,
)
from modules.contracts import cell_to_pose
from modules.d_a03_planning import GOAL, START, load_world_map
from modules.map_model import map_inflate
from modules.state_machine import State, next_state


class A04GeometryTests(unittest.TestCase):
    def test_stowed_footprint_covered_by_r2(self):
        grid, _ = load_world_map()
        audit = inflation_audit(grid, A04_SPEC, START, GOAL)
        self.assertLessEqual(audit["half_diagonal_mm"], A04_SPEC.design_radius_m * 1000)
        self.assertTrue(audit["geometry_covered"])
        self.assertTrue(audit["reachable"])
        self.assertEqual(audit["astar_steps"], 52)

    def test_layer_lift_range(self):
        self.assertEqual(layer_height_mm("L1"), 300.0)
        self.assertEqual(layer_height_mm("L6"), 1800.0)
        self.assertEqual(lift_to_scan_mm("L1"), -178.0)
        self.assertEqual(lift_to_scan_mm("L6"), 1322.0)
        self.assertAlmostEqual(lift_duration_s(1322.0), 4.0, places=3)
        with self.assertRaises(ValueError):
            lift_to_scan_mm("L9")

    def test_camera_roles_a04(self):
        from modules.controller_a04 import camera_roles
        roles = camera_roles()
        self.assertTrue(roles["lower_camera"]["reads_layer_qr"])
        self.assertFalse(roles["top_camera"]["reads_1p8m_layer_qr"])
        self.assertTrue(roles["lidar_not_camera"])


class A04ChassisAndGatesTests(unittest.TestCase):
    def test_mecanum_roundtrip_and_accel_limit(self):
        w = mecanum_inverse(0.30, 0.10, 0.40)
        vx, vy, omega = mecanum_forward(w)
        self.assertAlmostEqual(vx, 0.30, places=9)
        self.assertAlmostEqual(vy, 0.10, places=9)
        self.assertAlmostEqual(omega, 0.40, places=9)
        self.assertAlmostEqual(limit_acceleration(0.0, 1.0, A04_SPEC.dt_s), 0.015)

    def test_stow_gate_branches(self):
        self.assertTrue(check_a04_stow(A04StowState())[0])
        self.assertIn("货叉", check_a04_stow(A04StowState(fork_extended_mm=50))[1])
        self.assertIn("托台", check_a04_stow(A04StowState(lift_mm=100))[1])
        self.assertIn("线速度", check_a04_stow(A04StowState(speed_mps=0.8))[1])
        self.assertIn("LiDAR", check_a04_stow(A04StowState(lidar_clear=False))[1])

    def test_lidar_sector_19_rays(self):
        grid, _ = load_world_map()
        lidar = A04Lidar()
        frame = lidar.scan(grid, cell_to_pose(START, A04_SPEC.resolution_m),
                           inflated=map_inflate(grid, 2))
        self.assertEqual(frame["ray_count"], 19)
        self.assertEqual(frame["fov_deg"], 180.0)
        ok, _, _ = lidar.clearance_gate(frame)
        self.assertIsInstance(ok, bool)

    def test_motion_guard(self):
        _, ok, _ = a04_motion_guard(0.0, 2.0, 0.05, lift_mm=1322.0, fork_mm=300.0)
        self.assertTrue(ok)
        _, ok2, reason = a04_motion_guard(0.0, 2.0, 0.05, lift_mm=2000.0)
        self.assertFalse(ok2)
        self.assertIn("越界", reason)

    def test_deploy_safety_compatibility(self):
        pose = Pose(7.5, 1.1, 0.0)
        self.assertTrue(check_deploy_safety(pose, Velocity(0.0, 0.0), [])[0])
        self.assertFalse(check_deploy_safety(pose, Velocity(0.1, 0.0), [])[0])
        self.assertIsInstance(a03_avoidance_config(), object)


class A04TaskControllerTests(unittest.TestCase):
    def _controller(self, lateral_error_mm=42.0):
        grid, _ = load_world_map()
        ctrl = A04TaskController(layer="L6", expected_qr="AGV-BIN-001",
                                 lateral_error_mm=lateral_error_mm)
        ctrl.lidar_feedback(grid, cell_to_pose(START, A04_SPEC.resolution_m),
                            inflated=map_inflate(grid, 2))
        return ctrl

    def test_six_phase_all_pass(self):
        ctrl = self._controller()
        for phase in A04_PHASES:
            ok, _, _ = ctrl.step(phase)
            self.assertTrue(ok, f"{phase} 门控拒绝")
        audit = ctrl.audit()
        self.assertTrue(audit["all_gates_pass"])
        self.assertEqual(audit["target_lift_mm"], 1322.0)
        self.assertEqual(audit["fork_stroke_mm"], 300.0)
        self.assertEqual(audit["lateral_residual_mm"], 0.0)
        self.assertTrue(audit["geometry"]["radius_covers_body"])

    def test_lateral_align_rejects_large_error(self):
        ctrl = self._controller(lateral_error_mm=120.0)
        self.assertTrue(ctrl.step("RAISE")[0])
        ok, reason, _ = ctrl.step("ALIGN")
        self.assertFalse(ok)
        self.assertIn("横向对准失败", reason)

    def test_fork_rejects_when_lidar_blocked(self):
        ctrl = self._controller()
        ctrl.step("RAISE")
        ctrl.step("IDENTIFY")
        ctrl.step("ALIGN")
        ctrl.last_lidar["lidar_clear"] = False
        ok, _, _ = ctrl.step("FORK")
        self.assertFalse(ok)
        self.assertEqual(ctrl.fork_extended_mm, 0.0)


class A04StateMachineTests(unittest.TestCase):
    def test_frozen_flow_unchanged(self):
        flow = [State.START, State.PLAN, State.DRIVE, State.IDENTIFY,
                State.DROP, State.DONE]
        events = [{}, {"path_found": True}, {"arrived": True},
                  {"qr_success": True}, {}]
        for st, ev in zip(flow, events):
            self.assertEqual(next_state(st, **ev), flow[flow.index(st) + 1])

    def test_a04_flow_and_failure(self):
        flow = [State.START, State.PLAN, State.DRIVE, State.RAISE, State.IDENTIFY,
                State.ALIGN, State.FORK, State.RETRACT, State.LOWER, State.DONE]
        events = [{}, {"path_found": True},
                  {"arrived": True, "a04_enabled": True},
                  {"a04_step_ok": True, "a04_enabled": True},
                  {"qr_success": True, "a04_enabled": True},
                  {"a04_step_ok": True, "a04_enabled": True},
                  {"a04_step_ok": True, "a04_enabled": True},
                  {"a04_step_ok": True, "a04_enabled": True},
                  {"a04_step_ok": True, "a04_enabled": True}]
        for st, ev in zip(flow, events):
            self.assertEqual(next_state(st, **ev), flow[flow.index(st) + 1])
        self.assertEqual(next_state(State.FORK, a04_enabled=True,
                                    a04_step_ok=False), State.SAFE_STOP)
        self.assertEqual(next_state(State.IDENTIFY, a04_enabled=True,
                                    qr_success=False, retries=3), State.SAFE_STOP)


class A04MissionTests(unittest.TestCase):
    def test_end_to_end_mission(self):
        from modules.controller_a04_mission import run_a04_mission
        result, _ = run_a04_mission(draw=False)
        self.assertEqual(result["state"], "DONE")
        self.assertEqual(result["avoidance"]["stats"]["total_collisions"], 0)
        self.assertTrue(result["cargo_stow_check"]["ok"])
        self.assertTrue(result["lidar_check"]["lidar_clear"])
        self.assertTrue(result["a04_execution"]["all_gates_pass"])
        self.assertEqual(len(result["a04_execution"]["timeline"]), 6)
        self.assertGreater(result["avoidance"]["stats"]["replan_count"], 0)

    def test_wrong_qr_triggers_safe_stop(self):
        from modules.simulation import run_mission
        grid, _ = load_world_map()
        params = a04_params(A04_SPEC)
        ctrl = A04TaskController(layer="L6", expected_qr="AGV-BIN-001")
        result = run_mission(grid, START, GOAL,
                             str(ROOT / "data" / "qr_dataset" / "base.png"),
                             params, goal_theta_rad=0.0,
                             expected_payload="AGV-BIN-999",
                             a04_enabled=True, a04_controller=ctrl)
        self.assertEqual(result["state"], "SAFE_STOP")


if __name__ == "__main__":
    unittest.main()
