"""C 控制模块：移动行人模型与动态避障（安全停等 + 局部重规划）单元测试。

统一使用 A04 六组六层货架主线地图（50×40、0.20 m/格、R=2 格）与
``a04_default_pedestrians`` 行人场景。
"""
import math
import unittest
from pathlib import Path

from modules.contracts import cell_to_pose
from modules.controller_a04 import (
    A04_SPEC, a04_avoidance_config, a04_default_pedestrians, a04_params,
)
from modules.d_a03_planning import GOAL, START, load_world_map
from modules.map_model import map_inflate
from modules.params import active_params
from modules.pedestrian_avoidance import Pedestrian, PedestrianFleet
from modules.simulation import run_mission

ROOT = Path(__file__).resolve().parents[1]
QR = str(ROOT / "data" / "qr_dataset" / "base.png")
RES = A04_SPEC.resolution_m


class PedestrianModelTests(unittest.TestCase):
    def test_patrol_and_dynamic_obstacle_grid(self):
        peds = [Pedestrian("P1", ((3, 10), (20, 10)), speed_mps=0.22, radius_m=0.12)]
        fleet = PedestrianFleet(peds, RES, 0.05, a04_avoidance_config())
        inflated = map_inflate(load_world_map()[0], A04_SPEC.inflation_radius_cells)
        agv = cell_to_pose((10, 14), RES)
        p0 = fleet.poses[0]
        for _ in range(20):
            fleet.step(agv)
        p1 = fleet.poses[0]
        self.assertGreater(math.hypot(p1.x_m - p0.x_m, p1.y_m - p0.y_m), 0.05)
        dyn = fleet.dynamic_obstacle_grid(inflated)
        added = sum(1 for y in range(len(inflated)) for x in range(len(inflated[0]))
                    if inflated[y][x] == 0 and dyn[y][x] == 1)
        self.assertGreater(added, 0)
        self.assertEqual(sum(sum(r) for r in inflated),
                         sum(1 for r in dyn for v in r if v) - added)

    def test_yield_keeps_safe_distance(self):
        cfg = a04_avoidance_config()
        peds = [Pedestrian("P1", ((3, 10), (20, 10)), speed_mps=0.22, radius_m=0.12)]
        fleet = PedestrianFleet(peds, RES, 0.05, cfg)
        agv = cell_to_pose((10, 10), RES)
        for _ in range(300):
            fleet.step(agv)
            self.assertGreaterEqual(fleet.min_distance(agv),
                                    cfg.robot_radius_m + 0.12)


class DynamicAvoidanceTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.grid = load_world_map()[0]
        cls.start, cls.goal = START, GOAL
        cls.params = a04_params(A04_SPEC)
        cls.cfg = a04_avoidance_config(A04_SPEC)

    def _run(self):
        return run_mission(self.grid, self.start, self.goal, QR, self.params,
                           pedestrians=a04_default_pedestrians(),
                           avoidance_config=self.cfg)

    def test_zero_collision_and_goal_accuracy(self):
        r = self._run()
        self.assertEqual(r["state"], "DONE")
        self.assertIn("avoidance", r)
        stats = r["avoidance"]["stats"]
        self.assertEqual(stats["total_collisions"], 0)
        self.assertEqual(stats["pedestrian_collisions"], 0)
        self.assertEqual(stats["static_collisions"], 0)
        # A04 行驶圆 0.40 m + 行人半径 0.12 m
        self.assertGreaterEqual(stats["min_pedestrian_distance_m"],
                                self.cfg.robot_radius_m + 0.12)
        goal_pose = cell_to_pose(self.goal, self.params["resolution_m"])
        last = r["track"][-1]
        self.assertLessEqual(math.hypot(last["x_m"] - goal_pose.x_m,
                                        last["y_m"] - goal_pose.y_m), 0.10)
        self.assertLessEqual(abs((last["theta_rad"] + math.pi) % (2 * math.pi) - math.pi),
                             math.radians(5.0))

    def test_wait_and_replan_triggered(self):
        r = self._run()
        stats = r["avoidance"]["stats"]
        self.assertGreater(stats["wait_steps"], 0)
        self.assertGreater(stats["wait_time_s"], 0.0)
        self.assertGreater(stats["replan_count"], 0)
        self.assertTrue(any(e["action"] == "WAIT" for e in r["avoidance"]["events"]))
        self.assertTrue(any(e["action"] == "REPLAN" for e in r["avoidance"]["events"]))
        self.assertTrue(r["avoidance"]["replanned_paths"])

    def test_deterministic_reproducibility(self):
        a, b = self._run(), self._run()
        self.assertEqual(a["state"], b["state"])
        self.assertEqual(a["avoidance"]["stats"], b["avoidance"]["stats"])
        self.assertEqual(a["track"], b["track"])
        self.assertEqual(a["avoidance"]["pedestrian_tracks"],
                         b["avoidance"]["pedestrian_tracks"])

    def test_frozen_interface_unchanged_without_pedestrians(self):
        r = run_mission(self.grid, self.start, self.goal, QR, active_params())
        self.assertEqual(set(r), {"state", "path", "track", "logs"})
        self.assertEqual(set(r["track"][0]), {
            "time_s", "x_m", "y_m", "theta_rad", "v_mps", "omega_radps",
            "left_mps", "right_mps", "collision",
        })
        self.assertEqual(set(r["logs"][0]), {"time_s", "state", "next"})
        self.assertEqual(r["state"], "DONE")

    def test_unreachable_goal_safe_stop_with_pedestrians(self):
        r = run_mission(self.grid, self.start, (0, 0), QR, self.params,
                        pedestrians=a04_default_pedestrians(),
                        avoidance_config=self.cfg)
        self.assertEqual(r["state"], "SAFE_STOP")
        self.assertEqual(r["track"], [])


if __name__ == "__main__":
    unittest.main()
