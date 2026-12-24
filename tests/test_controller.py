"""C 负责扩展轨迹跟踪测试：手算对标、差速运动学、端到端跟踪精度与零碰撞。"""
import inspect
import math
import random
import sys
import unittest
from pathlib import Path as _FsPath

try:
    from modules.astar import astar_plan
    from modules.campus_map import inflate_map, load_parameters, start_goal
    from modules.contracts import Pose, Velocity, cell_to_pose
    from modules.controller import track_step
    from modules.kinematics import integrate_pose
    from modules.simulation import run_mission
    from modules.state_machine import State
except ImportError:  # 在 PyCharm 中直接右键运行本文件时无项目根，回退为绝对导入
    sys.path.insert(0, str(_FsPath(__file__).resolve().parents[1]))
    from modules.astar import astar_plan
    from modules.campus_map import inflate_map, load_parameters, start_goal
    from modules.contracts import Pose, Velocity, cell_to_pose
    from modules.controller import track_step
    from modules.kinematics import integrate_pose
    from modules.simulation import run_mission
    from modules.state_machine import State


def _simulate(path, res, dt, max_v, max_omega, start_pose=None,
              goal_theta_rad=0.0, inflated=None, timeout_s=180.0):
    """按 simulation.py 的闭环调用 track_step，返回轨迹统计。"""
    pose = start_pose or cell_to_pose(path[0], res)
    idx, t, collisions = 0, 0.0, 0
    arrived = False
    while t < timeout_s:
        r = track_step(pose, path, idx, res, dt, max_v, max_omega, goal_theta_rad)
        idx = r.waypoint_index
        cmd = r.velocity
        if r.arrived:
            cmd = Velocity()
        cmd = Velocity(max(-max_v, min(max_v, cmd.v_mps)),
                       max(-max_omega, min(max_omega, cmd.omega_radps)))
        pose = integrate_pose(pose, cmd.v_mps, cmd.omega_radps, dt)
        if inflated:
            x, y = int(pose.x_m // res), int(pose.y_m // res)
            h, w = len(inflated), len(inflated[0])
            if x < 0 or y < 0 or y >= h or x >= w or inflated[y][x] != 0:
                collisions += 1
        t += dt
        if r.arrived:
            arrived = True
            break
    return {"arrived": arrived, "pose": pose, "time_s": t,
            "collisions": collisions, "waypoint_index": idx}


def _wrap(angle):
    return (angle + math.pi) % (2 * math.pi) - math.pi


class KinematicsTests(unittest.TestCase):
    def test_forward(self):
        self.assertAlmostEqual(integrate_pose(Pose(0, 0, 0), 0.4, 0, 0.1).x_m, 0.04)

    def test_turn_and_angle_wrap(self):
        # theta = (pi-0.01) + 0.4*0.1 = pi+0.03 -> 归一化为 -(pi-0.03)
        p = integrate_pose(Pose(0, 0, math.pi - 0.01), 0.0, 0.4, 0.1)
        self.assertAlmostEqual(_wrap(p.theta_rad), -(math.pi - 0.03), places=6)

    def test_negative_dt_raises(self):
        with self.assertRaises(ValueError):
            integrate_pose(Pose(0, 0, 0), 0.2, 0.0, -0.1)


class HandCalculationTests(unittest.TestCase):
    """手算对标：用解析公式核对单步控制量，杜绝黑箱跑数。"""

    def setUp(self):
        self.res, self.dt = 0.1, 0.05
        self.max_v, self.max_omega = 0.2, 1.0

    def test_single_point_arrived_immediately(self):
        r = track_step(Pose(0.05, 0.05, 0.0), [(0, 0)], 0,
                       self.res, self.dt, self.max_v, self.max_omega, 0.0)
        self.assertTrue(r.arrived)
        self.assertEqual(r.velocity, Velocity(0.0, 0.0))

    def test_straight_first_step_analytic(self):
        # 起点与 path[0] 重合 -> 推进到 path[1]，dist=0.1，alpha=0
        # v=min(2*0.1, 0.2)*cos0=0.2, omega=0
        r = track_step(Pose(0.05, 0.05, 0.0), [(0, 0), (1, 0), (2, 0)], 0,
                       self.res, self.dt, self.max_v, self.max_omega, 0.0)
        self.assertFalse(r.arrived)
        self.assertEqual(r.waypoint_index, 1)
        self.assertAlmostEqual(r.velocity.v_mps, 0.2)
        self.assertAlmostEqual(r.velocity.omega_radps, 0.0)

    def test_large_heading_error_turns_in_place(self):
        # 朝向 0，目标在 +y，alpha=90°>20° 死区 -> v=0, omega=clip(4*pi/2,1)=1.0
        r = track_step(Pose(0.05, 0.05, 0.0), [(0, 0), (0, 1)], 0,
                       self.res, self.dt, self.max_v, self.max_omega, 0.0)
        self.assertFalse(r.arrived)
        self.assertEqual(r.waypoint_index, 1)
        self.assertAlmostEqual(r.velocity.v_mps, 0.0)
        self.assertAlmostEqual(r.velocity.omega_radps, self.max_omega)

    def test_invalid_params_raise(self):
        with self.assertRaises(ValueError):
            track_step(Pose(0, 0, 0), [(0, 0)], 0, 0, 0.05, 0.2, 1.0)

    def test_empty_path_is_not_arrival(self):
        """空路径视为规划异常，不得返回 arrived=True 误判为到达。"""
        with self.assertRaisesRegex(ValueError, "路径不能为空"):
            track_step(Pose(0, 0, 0), [], 0, self.res, self.dt,
                       self.max_v, self.max_omega)


class ControllerTrackingTests(unittest.TestCase):
    def setUp(self):
        p = load_parameters()
        self.res = p["resolution_m"]
        self.dt = p["dt_s"]
        self.max_v = p["max_linear_speed_mps"]
        self.max_omega = p["max_angular_speed_radps"]

    def _assert_arrival(self, stats, goal, goal_theta_rad=0.0):
        self.assertTrue(stats["arrived"], "未在时限内到达终点")
        self.assertEqual(stats["collisions"], 0, "轨迹进入障碍/膨胀区")
        goal_pose = cell_to_pose(goal, self.res)
        pos_err = math.hypot(stats["pose"].x_m - goal_pose.x_m,
                             stats["pose"].y_m - goal_pose.y_m)
        heading_err = abs(_wrap(stats["pose"].theta_rad - goal_theta_rad))
        self.assertLessEqual(pos_err, 0.10, "位置误差超过 0.10 m")
        self.assertLessEqual(math.degrees(heading_err), 5.0, "航向误差超过 5°")
        self.assertLessEqual(stats["time_s"] / 60.0, 3.0, "单次耗时超过 3 min")
        return pos_err, math.degrees(heading_err)

    def test_straight_line_tracking(self):
        path = [(x, 0) for x in range(6)]
        stats = _simulate(path, self.res, self.dt, self.max_v, self.max_omega)
        self._assert_arrival(stats, path[-1])

    def test_right_angle_corner_no_collision(self):
        # 含直角拐弯的 L 形路径，膨胀图中相邻通道可通行
        path = [(0, 0), (1, 0), (2, 0), (2, 1), (2, 2), (3, 2)]
        inflated = [[0] * 6 for _ in range(6)]
        stats = _simulate(path, self.res, self.dt, self.max_v, self.max_omega,
                          inflated=inflated)
        self._assert_arrival(stats, path[-1])

    def test_goal_heading_alignment(self):
        path = [(0, 0), (1, 0), (2, 0), (2, 1)]
        inflated = [[0] * 5 for _ in range(5)]
        for deg in (0, 90, 180, -90):
            with self.subTest(goal_theta_deg=deg):
                theta = math.radians(deg)
                stats = _simulate(path, self.res, self.dt, self.max_v,
                                  self.max_omega, goal_theta_rad=theta,
                                  inflated=inflated)
                self._assert_arrival(stats, path[-1], theta)

    def test_campus_map_multiple_targets(self):
        """T2： campus 地图 5 个可达目标，各导航 2 次（>=10 次）。"""
        inflated = inflate_map()
        start, _ = start_goal()
        goals = [(17, 26), (12, 26), (10, 28), (10, 20), (16, 10)]
        for goal in goals:
            path = astar_plan(inflated, start, goal)
            self.assertTrue(path, f"目标 {goal} 应可达")
            for _ in range(2):
                with self.subTest(goal=goal):
                    stats = _simulate(path, self.res, self.dt, self.max_v,
                                      self.max_omega, inflated=inflated)
                    self._assert_arrival(stats, goal)

    def test_full_campus_mission_path(self):
        """正式起终点端到端跟踪：零碰撞、位置与航向达标。"""
        inflated = inflate_map()
        start, goal = start_goal()
        path = astar_plan(inflated, start, goal)
        stats = _simulate(path, self.res, self.dt, self.max_v, self.max_omega,
                          inflated=inflated)
        self._assert_arrival(stats, goal)
        self.assertEqual(stats["waypoint_index"], len(path) - 1)

    def test_random_targets_reproducible(self):
        """T2 随机目标：固定种子真正随机抽可达目标，各导航 2 次，结果可复现。"""
        inflated = inflate_map()
        start, _ = start_goal()
        goals = random_reachable_goals(inflated, start, count=5, seed=20261223)
        self.assertEqual(len(goals), 5, "随机抽样未凑够 5 个可达目标")
        for goal in goals:
            path = astar_plan(inflated, start, goal)
            self.assertTrue(path)
            for _ in range(2):
                with self.subTest(goal=goal):
                    stats = _simulate(path, self.res, self.dt, self.max_v,
                                      self.max_omega, inflated=inflated)
                    self._assert_arrival(stats, goal)


class D4FrozenInterfaceTests(unittest.TestCase):
    """D4 接口冻结与端到端状态机最小基线（对接 A 地图 / B 参数 / D 路径与识别）。"""

    def setUp(self):
        self.root = _FsPath(__file__).resolve().parents[1]
        self.params = load_parameters()
        self.qr_base = str(self.root / "data" / "qr_dataset" / "base.png")

    def test_track_step_frozen_signature(self):
        sig = inspect.signature(track_step)
        self.assertEqual(list(sig.parameters), [
            "pose", "path", "waypoint_index", "resolution_m", "dt_s",
            "max_v", "max_omega", "goal_theta_rad",
        ])
        self.assertEqual(sig.parameters["goal_theta_rad"].default, 0.0)

    def test_end_to_end_state_machine_baseline(self):
        """正式地图 + B 冻结参数 + D 标准二维码：跑通完整状态流并满足精度。"""
        from modules.campus_map import load_map

        grid = load_map()
        start, goal = start_goal()
        result = run_mission(grid, start, goal, self.qr_base, self.params)
        self.assertEqual(result["state"], "DONE")
        self.assertEqual(set(result), {"state", "path", "track", "logs"})
        seq = []
        for row in result["logs"]:
            if not seq or seq[-1] != row["state"]:
                seq.append(row["state"])
        self.assertEqual(seq, ["START", "PLAN", "DRIVE", "IDENTIFY", "DROP"])
        self.assertEqual(result["logs"][-1]["next"], "DONE")
        track = result["track"]
        self.assertEqual(sum(bool(row["collision"]) for row in track), 0)
        self.assertEqual(set(track[0]), {
            "time_s", "x_m", "y_m", "theta_rad", "v_mps", "omega_radps",
            "left_mps", "right_mps", "collision",
        })
        self.assertEqual(set(result["logs"][0]), {"time_s", "state", "next"})
        last = track[-1]
        target = cell_to_pose(goal, self.params["resolution_m"])
        pos_err = math.hypot(last["x_m"] - target.x_m, last["y_m"] - target.y_m)
        heading_err = math.degrees(abs(_wrap(last["theta_rad"])))
        self.assertLessEqual(pos_err, 0.10)
        self.assertLessEqual(heading_err, 5.0)
        self.assertLessEqual(last["time_s"] / 60.0, 3.0)

    def test_unreachable_goal_safe_stop(self):
        """不可达目标在 PLAN 阶段直接 SAFE_STOP，不产生轨迹。"""
        from modules.campus_map import load_map

        grid = load_map()
        start, _ = start_goal()
        result = run_mission(grid, start, (1, 1), self.qr_base, self.params)
        self.assertEqual(result["state"], "SAFE_STOP")
        self.assertEqual(result["track"], [])
        self.assertEqual(result["logs"][-1]["state"], "PLAN")
        self.assertEqual(result["logs"][-1]["next"], "SAFE_STOP")

    def test_blank_qr_safe_stop(self):
        """连续识别失败达 qr_max_retries 后进入 SAFE_STOP。"""
        import numpy as np
        from modules.campus_map import load_map

        grid = load_map()
        start, goal = start_goal()
        blank = np.zeros((300, 300, 3), dtype=np.uint8)
        result = run_mission(grid, start, goal, blank, self.params)
        self.assertEqual(result["state"], "SAFE_STOP")
        attempts = sum(row["state"] == State.IDENTIFY.value for row in result["logs"])
        self.assertEqual(attempts, self.params["qr_max_retries"])


def random_reachable_goals(inflated, start, count=5, seed=20261223):
    """用固定种子从膨胀后可通行格中真正随机抽取 count 个 A* 可达目标。

    固定种子保证测试可复现（任务书铁律③）；换 seed 即可得到另一组随机目标。
    """
    rng = random.Random(seed)
    h, w = len(inflated), len(inflated[0])
    candidates = [(x, y) for y in range(h) for x in range(w)
                  if inflated[y][x] == 0 and (x, y) != start]
    rng.shuffle(candidates)
    goals = []
    for cell in candidates:
        if astar_plan(inflated, start, cell):
            goals.append(cell)
            if len(goals) == count:
                break
    return goals


if __name__ == "__main__":
    unittest.main()
