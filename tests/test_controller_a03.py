"""C 控制模块：AGV-A03 结构与机构改型适配层单元测试。"""
import math
import unittest
from pathlib import Path

from modules import station_map
from modules.astar import astar_plan
from modules.contracts import Pose, Velocity, cell_to_pose
from modules.controller_a03 import (
    A03_SPEC, A03_GOAL_THETA_RAD, a03_params, a03_validation_grid,
    a03_avoidance_config, a03_default_pedestrians,
    mecanum_inverse, mecanum_forward, track_result_to_mecanum,
    limit_acceleration, deploy_zone_samples, check_deploy_safety,
)
from modules.map_model import map_inflate
from modules.simulation import run_mission
from modules.state_machine import State, next_state
from modules.controller_a03_mission import run_a03_mission

ROOT = Path(__file__).resolve().parents[1]
QR = str(ROOT / "data" / "qr_dataset" / "base.png")


class A03StructureProfileTests(unittest.TestCase):
    def test_spec_matches_member_a_document(self):
        s = A03_SPEC
        self.assertEqual((s.map_width_cells, s.map_height_cells), (50, 40))
        self.assertAlmostEqual(s.resolution_m, 0.20)
        self.assertEqual(s.inflation_radius_cells, 2)
        self.assertAlmostEqual(s.design_radius_m, 0.40)
        self.assertAlmostEqual(s.wheel_base_m, 0.37)
        self.assertAlmostEqual(s.track_width_m, 0.35)
        self.assertAlmostEqual(s.wheel_radius_m, 0.06117)
        self.assertAlmostEqual(s.mass_full_kg, 33.0)
        self.assertAlmostEqual(s.design_accel_mps2, 0.30)
        self.assertAlmostEqual(s.side_tilt_threshold_mps2, 5.34)
        self.assertAlmostEqual(s.deploy_forward_ext_m, 0.357)

    def test_validation_map_and_astar_bfs_consistency(self):
        grid = a03_validation_grid()
        inflated = map_inflate(grid, A03_SPEC.inflation_radius_cells)
        self.assertEqual(sum(map(sum, grid)), 415)
        start, goal = A03_SPEC.start_cell, A03_SPEC.goal_cell
        self.assertEqual(inflated[start[1]][start[0]], 0)
        self.assertEqual(inflated[goal[1]][goal[0]], 0)
        path = astar_plan(inflated, start, goal)
        self.assertEqual(len(path) - 1, A03_SPEC.bfs_steps)

    def test_a03_params_do_not_mutate_frozen_parameters(self):
        frozen = (ROOT / "parameters.json").read_text(encoding="utf-8-sig")
        params = a03_params()
        self.assertAlmostEqual(params["resolution_m"], 0.20)
        self.assertEqual(params["inflation_radius_cells"], 2)
        self.assertEqual((ROOT / "parameters.json").read_text(encoding="utf-8-sig"), frozen)


class MecanumAndStabilityTests(unittest.TestCase):
    def test_inverse_forward_round_trip(self):
        vx, vy, omega = 0.30, 0.10, 0.40
        wheels = mecanum_inverse(vx, vy, omega)
        self.assertEqual(set(wheels), {"FL", "FR", "RL", "RR"})
        rvx, rvy, romega = mecanum_forward(wheels)
        self.assertAlmostEqual(rvx, vx)
        self.assertAlmostEqual(rvy, vy)
        self.assertAlmostEqual(romega, omega)

    def test_pure_rotation_and_strafe(self):
        rot = mecanum_inverse(0.0, 0.0, 0.5)
        self.assertAlmostEqual(rot["FL"], -rot["FR"])
        self.assertAlmostEqual(rot["FL"], rot["RL"])
        self.assertAlmostEqual(rot["FR"], rot["RR"])
        strafe = mecanum_forward(mecanum_inverse(0.0, 0.2, 0.0))
        self.assertAlmostEqual(strafe[0], 0.0)
        self.assertAlmostEqual(strafe[1], 0.2)
        self.assertAlmostEqual(strafe[2], 0.0)

    def test_frozen_velocity_to_mecanum(self):
        w = track_result_to_mecanum(0.20, 0.0)
        self.assertTrue(all(abs(v - 0.20) < 1e-9 for v in w.values()))

    def test_acceleration_limit(self):
        dt = A03_SPEC.dt_s
        self.assertAlmostEqual(limit_acceleration(0.0, 1.0, dt), 0.015)
        self.assertAlmostEqual(limit_acceleration(0.4, -0.4, dt), 0.385)
        with self.assertRaises(ValueError):
            limit_acceleration(0.0, 0.1, 0.0)


class DeploySafetyTests(unittest.TestCase):
    def setUp(self):
        self.pose = cell_to_pose(A03_SPEC.goal_cell, A03_SPEC.resolution_m,
                                 theta_rad=A03_GOAL_THETA_RAD)

    def test_zone_extends_north_toward_locker(self):
        pts = deploy_zone_samples(self.pose, A03_SPEC, A03_GOAL_THETA_RAD)
        self.assertEqual(len(pts), 15)
        self.assertLess(min(y for _, y in pts), self.pose.y_m)  # 北侧自提柜方向（世界 y 减小）

    def test_safe_when_stopped_and_clear(self):
        ok, reason, dist = check_deploy_safety(self.pose, Velocity(), [],
                                               goal_theta_rad=A03_GOAL_THETA_RAD)
        self.assertTrue(ok)
        self.assertIn("允许展开", reason)
        self.assertTrue(math.isinf(dist))

    def test_blocked_when_not_stopped(self):
        ok, reason, _ = check_deploy_safety(self.pose, Velocity(0.05, 0.0), [],
                                            goal_theta_rad=A03_GOAL_THETA_RAD)
        self.assertFalse(ok)
        self.assertIn("未停稳", reason)

    def test_blocked_when_heading_misaligned(self):
        ok, reason, _ = check_deploy_safety(self.pose, Velocity(), [],
                                            goal_theta_rad=0.0)
        self.assertFalse(ok)
        self.assertIn("航向", reason)

    def test_blocked_by_pedestrian_in_deploy_zone(self):
        pts = deploy_zone_samples(self.pose, A03_SPEC, A03_GOAL_THETA_RAD)
        wx, wy = pts[len(pts) // 2]
        ok, reason, dist = check_deploy_safety(
            self.pose, Velocity(), [Pose(wx, wy, 0.0)],
            goal_theta_rad=A03_GOAL_THETA_RAD)
        self.assertFalse(ok)
        self.assertIn("行人", reason)
        self.assertLess(dist, 0.17)

    def test_state_machine_arm_deploy_gate(self):
        self.assertEqual(
            next_state(State.IDENTIFY, qr_success=True, arm_enabled=True),
            State.ARM_DEPLOY,
        )
        self.assertEqual(
            next_state(State.ARM_DEPLOY, arm_enabled=True, deploy_safe=True),
            State.DROP,
        )
        self.assertEqual(
            next_state(State.ARM_DEPLOY, arm_enabled=True, deploy_safe=False),
            State.SAFE_STOP,
        )
        # 冻结流仍直接 IDENTIFY -> DROP
        self.assertEqual(next_state(State.IDENTIFY, qr_success=True), State.DROP)


class A03EndToEndTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.params = a03_params()
        cls.grid = a03_validation_grid()
        cls.start, cls.goal = A03_SPEC.start_cell, A03_SPEC.goal_cell

    def test_full_mission_zero_collision_and_deploy_gate(self):
        result, metrics = run_a03_mission(draw=False)
        stats = result["avoidance"]["stats"]
        self.assertEqual(result["state"], "DONE")
        self.assertEqual(stats["total_collisions"], 0)
        self.assertEqual(stats["pedestrian_collisions"], 0)
        self.assertEqual(stats["static_collisions"], 0)
        self.assertGreater(stats["wait_steps"], 0)
        self.assertGreater(stats["replan_count"], 0)
        self.assertTrue(result["deploy_check"]["safe"])
        self.assertIn("ARM_DEPLOY", [row["state"] for row in result["logs"]])
        last = result["track"][-1]
        self.assertAlmostEqual(last["v_mps"], 0.0, places=9)  # 门控前已停稳
        goal_pose = cell_to_pose(self.goal, A03_SPEC.resolution_m)
        self.assertLessEqual(math.hypot(last["x_m"] - goal_pose.x_m,
                                        last["y_m"] - goal_pose.y_m), 0.10)
        self.assertLessEqual(abs((last["theta_rad"] - A03_GOAL_THETA_RAD + math.pi)
                                 % (2 * math.pi) - math.pi), math.radians(5.0))
        self.assertIsNone(metrics)

    def test_unsafe_deploy_triggers_safe_stop(self):
        cfg = a03_avoidance_config()
        result = run_mission(
            self.grid, self.start, self.goal, QR, self.params,
            goal_theta_rad=A03_GOAL_THETA_RAD,
            pedestrians=a03_default_pedestrians(), avoidance_config=cfg,
            arm_enabled=True,
            deploy_checker=lambda pose, vel, peds: (False, "作业区前方有行人，禁止展开", 0.05),
            accel_limit_mps2=A03_SPEC.design_accel_mps2,
        )
        self.assertEqual(result["state"], "SAFE_STOP")
        self.assertFalse(result["deploy_check"]["safe"])
        self.assertIn("ARM_DEPLOY", [row["state"] for row in result["logs"]])

    def test_a03_avoidance_config_uses_040m_radius(self):
        self.assertAlmostEqual(a03_avoidance_config().robot_radius_m, 0.40)


if __name__ == "__main__":
    unittest.main()
