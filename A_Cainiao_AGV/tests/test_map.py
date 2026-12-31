# -*- coding: utf-8 -*-
"""成员A 地图模块单元测试 / T1 地图合法性与膨胀检查证据。

仅使用标准库 unittest，命令：
    python -m unittest discover -s tests -v
"""
from __future__ import annotations

import os
import sys
import unittest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if ROOT not in sys.path:
    sys.path.insert(0, ROOT)

from modules.map_model import (  # noqa: E402
    load_parameters, grid_shape, build_grid, map_inflate, display_grid,
    check_points, bfs_reachable, bfs_shortest_path, count_values,
    verify_wall_and_entrance, to_ascii, to_display_ascii,
)


class InflateCoreTests(unittest.TestCase):
    def test_zero_radius_returns_copy(self):
        grid = [[0, 1, 0], [0, 0, 0], [0, 0, 0]]
        out = map_inflate(grid, 0)
        self.assertEqual(out, grid)
        self.assertIsNot(out, grid)
        self.assertIsNot(out[0], grid[0])

    def test_single_obstacle_expands_square_including_diagonal(self):
        grid = [[0] * 5 for _ in range(5)]
        grid[2][2] = 1
        out = map_inflate(grid, 1)
        self.assertEqual(count_values(out)["blocked"], 9)
        for y in (1, 2, 3):
            for x in (1, 2, 3):
                self.assertEqual(out[y][x], 1, (x, y))
        self.assertEqual(out[0][0], 0)
        self.assertEqual(out[1][1], 1, "对角相邻格也必须被阻挡")

    def test_input_is_not_mutated(self):
        grid = [[0] * 4 for _ in range(4)]
        grid[1][1] = 1
        before = [row[:] for row in grid]
        _ = map_inflate(grid, 1)
        self.assertEqual(grid, before)

    def test_invalid_radius_rejected(self):
        grid = [[0, 0], [0, 0]]
        for bad in (-1, 1.5, True, "1"):
            with self.assertRaises((TypeError, ValueError)):
                map_inflate(grid, bad)

    def test_display_grid_distinguishes_band(self):
        grid = [[0] * 4 for _ in range(4)]
        grid[1][1] = 1
        inf = map_inflate(grid, 1)
        disp = display_grid(grid, inf)
        self.assertEqual(disp[1][1], 1)
        self.assertEqual(disp[0][0], 2)
        self.assertEqual(disp[3][3], 0)

    def test_bounds_are_not_inflated_outside(self):
        grid = [[1, 0], [0, 0]]
        out = map_inflate(grid, 3)
        self.assertEqual(len(out), 2)
        self.assertTrue(all(len(r) == 2 for r in out))
        self.assertEqual(out, [[1, 1], [1, 1]])


class T1NarrowAndDeadEndTests(unittest.TestCase):
    def test_narrow_one_cell_doorway_closes_under_R1(self):
        # 一列墙中间仅留 1 格门洞；R=0 能过，R=1 的安全带把门洞封死。
        grid = [[0] * 5 for _ in range(5)]
        for y in range(5):
            if y != 2:
                grid[y][2] = 1
        self.assertEqual(bfs_reachable(grid, (0, 2), (4, 2)), (True, 4))
        with_r1 = map_inflate(grid, 1)
        self.assertFalse(bfs_reachable(with_r1, (0, 2), (4, 2))[0])

    def test_wide_enough_corridor_keeps_center_lane(self):
        # 两道横墙之间留 3 格自由带；R=1 后仍剩 1 格中心通道。
        grid = [[0] * 7 for _ in range(7)]
        for x in range(1, 7):
            grid[1][x] = 1
            grid[5][x] = 1
        inf = map_inflate(grid, 1)
        self.assertTrue(all(inf[3][x] == 0 for x in range(7)))
        self.assertEqual(inf[2][3], 1)
        self.assertEqual(inf[4][3], 1)
        self.assertTrue(bfs_reachable(inf, (0, 3), (6, 3))[0])

    def test_dead_end_is_reported_unreachable(self):
        # 目标位于封闭孤岛；膨胀前后都不可达，BFS 必须终止而不是死循环。
        grid = [[0] * 7 for _ in range(7)]
        for y in range(2, 5):
            for x in range(2, 5):
                if (x, y) != (3, 3):
                    grid[y][x] = 1
        self.assertEqual(grid[3][3], 0)
        self.assertFalse(bfs_reachable(grid, (0, 0), (3, 3))[0])
        self.assertFalse(bfs_reachable(map_inflate(grid, 1), (0, 0), (3, 3))[0])
        self.assertIsNone(bfs_shortest_path(grid, (0, 0), (3, 3)))


class StationMapTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.p = load_parameters(os.path.join(ROOT, "parameters.json"))
        cls.base = build_grid(cls.p)
        cls.R = cls.p["robot"]["radius_cells"]
        cls.inf = map_inflate(cls.base, cls.R)

    def test_geometry_is_extended_and_consistent(self):
        W, H = grid_shape(self.p)
        self.assertEqual((W, H), (50, 40))
        self.assertAlmostEqual(self.p["map"]["resolution_m_per_cell"], 0.20)
        self.assertEqual(len(self.base), 40)
        self.assertTrue(all(len(r) == 50 for r in self.base))

    def test_robot_envelope_matches_radius_rounding(self):
        r = self.p["robot"]
        self.assertEqual(r["id"], "AGV-A03")
        # 抓取式升级后的机器人本体实测（不含货箱/低位取货台）
        self.assertEqual((r["overall_length_m"], r["overall_width_m"], r["overall_height_m"]), (0.64374, 0.44, 0.83601))
        half_diag = (r["overall_length_m"] ** 2 + r["overall_width_m"] ** 2) ** 0.5 / 2.0
        self.assertAlmostEqual(half_diag, 0.3899, places=4)
        self.assertLessEqual(half_diag, r["radius_m"])
        self.assertEqual(r["radius_m"], 0.40)
        self.assertEqual(r["radius_cells"], 2)
        self.assertAlmostEqual(r["radius_cells"] * self.p["map"]["resolution_m_per_cell"], r["radius_m"])
        self.assertLessEqual(r["curb_mass_kg"] + r["payload_kg"], r["gross_mass_kg"] + 1e-9)
        self.assertAlmostEqual(r["curb_mass_kg"] + r["payload_kg"], r["gross_mass_kg"])
        self.assertNotIn("screw_drive", r)
        self.assertEqual(r["drive_type"], "四轮麦克纳姆轮独立驱动（全向，概念）")
        self.assertEqual(r["wheel_count"], 4)
        self.assertEqual(r["arm"]["configuration"], "四轮麦克纳姆全向底盘 + 一体式三级电动升降躯干 + 四自由度关节臂（回转台+肩/肘/腕俯仰）+ 两节腕部伸缩臂 + 独立开合两指夹爪 + 腕部近距相机")
        self.assertEqual(r["arm"]["dof_arm"], 4)
        self.assertEqual(r["arm"]["actuated_in_motion"], 3)
        self.assertEqual(len(r["arm"]["joint_names"]), 4)
        lengths = r["arm"]["link_lengths_m"]
        self.assertEqual((lengths["shoulder_to_elbow"], lengths["elbow_to_wrist"]), (0.3, 0.27))
        self.assertEqual((lengths["telescope_stage_count"], lengths["telescope_stroke_per_stage"], lengths["telescope_stroke"]), (2, 0.06, 0.12))
        self.assertEqual((lengths["wrist_to_grasp_center_retracted"], lengths["wrist_to_grasp_center_extended"]), (0.204, 0.324))
        self.assertEqual(r["arm"]["rated_payload_kg"], 3.0)
        self.assertEqual((r["arm"]["gripper_opening_m"], r["arm"]["gripper_open_span_m"], r["arm"]["gripper_closed_span_m"]), (0.10, 0.164, 0.10))
        self.assertEqual(r["arm"]["jaw_stroke_m"], 0.032)
        self.assertEqual(r["arm"]["parcel_size_m"], [0.14, 0.09, 0.10])
        self.assertEqual(r["arm"]["grasp_center_deployed_retracted_m"], [0.498, 1.845, 0.0])
        self.assertEqual(r["arm"]["grasp_center_deployed_extended_m"], [0.618, 1.845, 0.0])
        self.assertEqual(len(r["arm"]["motion_relative_rotations_deg"]), 3)
        self.assertEqual(r["arm"]["shoulder_pivot_xy_m"], [0.035, 0.51])
        self.assertEqual(r["arm"]["shoulder_pivot_lifted_xy_m"], [0.035, 1.41])
        self.assertEqual((r["arm"]["stow_angles_deg"][2], r["arm"]["deployed_arm_angles_deg"][2]), (0.0, 0.0))
        self.assertEqual(r["top_shelf_layer_m"], 1.8)
        self.assertEqual(r["top_shelf_tool_target_xy_m"], [0.498, 1.845])
        lift = r["lift"]
        self.assertEqual(lift["stage_count"], 3)
        self.assertEqual(lift["stroke_per_stage_m"], 0.3)
        self.assertEqual(lift["total_stroke_m"], 0.9)
        self.assertEqual(lift["absolute_stage_lifts_m"], [0.3, 0.6, 0.9])
        self.assertEqual(lift["motion_duration_s"], 2.15)
        cam = r["vision_camera"]
        self.assertIn("固定车头", cam["mount"])
        self.assertIn("不随机械臂/升降躯干运动", cam["mount"])
        self.assertIn("投递点/格口", cam["qr_target"])
        self.assertIn("START→PLAN→DRIVE→IDENTIFY→DROP→DONE", cam["team_workflow"])
        self.assertEqual(cam["body_bbox_mm_xyz"], [282.0, 221.0, -48.0, 320.0, 347.0, 48.0])
        wc = cam["wrist_camera"]
        self.assertTrue(wc["enabled_in_model"])
        self.assertEqual(wc["lens_center_initial_mm"], [226.943, 667.548, 0.0])
        self.assertEqual(wc["lens_center_deployed_mm"], [387.2, 1923.0, 0.0])
        self.assertIn("不随伸缩段平移", wc["mount"])
        self.assertIn("FOV", wc["limitation"])
        up = self.p["a03_grasp_upgrade"]
        self.assertEqual((up["wrist_telescope_stages"], up["wrist_telescope_stroke_mm"], up["jaw_stroke_each_mm"]), (2, 120.0, 32.0))
        self.assertEqual((up["jaw_open_mm"], up["jaw_closed_mm"]), (164.0, 100.0))
        self.assertEqual((up["motion_duration_s"], up["motion_frame_count"], up["motion_motors"]), (5.0, 51, 10))
        self.assertIn("Lock", up["grasp_mode"])
        self.assertEqual(r["curb_mass_kg"], 33.3)
        self.assertEqual(r["gross_mass_kg"], 36.3)
        self.assertIn("折叠", r["radius_semantics"])
        self.assertLessEqual(r["stowed_height_m"], r["overall_height_m"])
        self.assertGreater(r["deployed_height_m"], r["stowed_height_m"])
        self.assertGreater(r["deployed_max_length_m"], r["overall_length_m"])
        self.assertIn("FrontCarrierBeam/RearCarrierBeam", r["bumper_mount"])
        self.assertIn("33实体", r["bumper_mount"])
        self.assertIn("甲板立臂", r["wheel_mount"])
        self.assertEqual(r["wheel_axis_y_m"], 0.06117)
        budget = r["mass_budget_kg"]
        self.assertAlmostEqual(sum(v for k, v in budget.items() if k != "payload"), r["curb_mass_kg"])
        self.assertAlmostEqual(sum(budget.values()), r["gross_mass_kg"])
        arm_keys = ("arm_turret", "upper_arm", "forearm", "wrist_gripper")
        self.assertAlmostEqual(r["arm"]["arm_moving_mass_kg"], sum(budget[k] for k in arm_keys))
        self.assertEqual(budget["lift_system"], 3.0)
        self.assertEqual(budget["vision_camera"], 0.3)

    def test_raw_counts(self):
        c = count_values(self.base)
        self.assertEqual(c["total"], 2000)
        # Rev.2: A排北扩1格、B排南扩1格，原136格货架 → 204格（净增68格）。
        self.assertEqual(c["blocked"], 483)
        self.assertEqual(self.p["robot"]["payload_kg"], 3.0)

    def test_wall_and_south_entrance(self):
        checks = verify_wall_and_entrance(self.base, self.p)
        self.assertTrue(checks["border_wall_complete"], "除明确门洞外，四周墙体应连续")
        # verify_wall_and_entrance 对门洞格单独检查；墙体完整性由入口格以外的边界单独复核
        W, H = grid_shape(self.p)
        for x in range(W):
            if not (21 <= x <= 28):
                self.assertEqual(self.base[0][x], 1)
                self.assertEqual(self.base[H - 1][x], 1)
        for y in range(H):
            self.assertEqual(self.base[y][0], 1)
            self.assertEqual(self.base[y][W - 1], 1)
        for x in range(21, 29):
            self.assertEqual(self.base[39][x], 0)
        self.assertTrue(all(item["free"] for item in checks["entrances"]))

    def test_design_radius_and_connectivity(self):
        c = count_values(self.inf)
        self.assertEqual(c["blocked"], 1192)
        self.assertEqual(c["free"], 808)
        pts = check_points(self.inf, self.p["start"], self.p["goal"])
        self.assertTrue(pts["start_free"])
        self.assertTrue(pts["goal_free"])
        self.assertEqual(bfs_reachable(self.inf, self.p["start"], self.p["goal"]), (True, 27))

    def test_bfs_path_is_inside_safe_mask(self):
        path = bfs_shortest_path(self.inf, self.p["start"], self.p["goal"])
        self.assertIsNotNone(path)
        self.assertEqual(path[0], self.p["start"])
        self.assertEqual(path[-1], self.p["goal"])
        self.assertEqual(len(path), 28)
        for x, y in path:
            self.assertEqual(self.inf[y][x], 0)
        for (x0, y0), (x1, y1) in zip(path, path[1:]):
            self.assertEqual(abs(x1 - x0) + abs(y1 - y0), 1, "BFS 必须为 4 邻域相邻步")

    def test_all_registered_targets_reachable(self):
        self.assertGreaterEqual(len(self.p["test_targets"]), 6)
        for t in self.p["test_targets"]:
            with self.subTest(target=t["id"]):
                ok, steps = bfs_reachable(self.inf, self.p["start"], t["cell"])
                self.assertTrue(ok)
                self.assertEqual(self.inf[t["cell"][1]][t["cell"][0]], 0)
                self.assertGreater(steps, 0)

    def test_sensitivity_r1_r2_reachable_r3_blocked_by_dock_face(self):
        """B1前对接位面距0.50 m：R=1/2(0.20/0.40 m)可达，R=3(0.60 m)起目标格被膨胀覆盖。"""
        for R in (1, 2):
            with self.subTest(R=R):
                g = map_inflate(self.base, R)
                self.assertTrue(bfs_reachable(g, self.p["start"], self.p["goal"])[0])
        for R in (3, 4):
            with self.subTest(R=R):
                g = map_inflate(self.base, R)
                self.assertFalse(bfs_reachable(g, self.p["start"], self.p["goal"])[0])

    def test_shelves_are_two_rows_six_groups_six_layers(self):
        ss = self.p["shelf_system"]
        self.assertEqual(ss["rows"], 2)
        self.assertEqual(ss["columns"], 3)
        self.assertEqual(ss["groups"], 6)
        self.assertEqual(ss["layers_per_shelf"], 6)
        self.assertEqual(ss["layer_names"], ["L1", "L2", "L3", "L4", "L5", "L6"])
        self.assertEqual(len(ss["layer_levels_m"]), 6)
        self.assertEqual(ss["layer_levels_m"], sorted(ss["layer_levels_m"]))
        for a, b in zip(ss["layer_levels_m"], ss["layer_levels_m"][1:]):
            self.assertAlmostEqual(b - a, ss["layer_pitch_m"])
        self.assertGreaterEqual(ss["layer_clear_height_m"], self.p["robot"]["parcel_limit_m"][2])
        shelves = [o for o in self.p["obstacles"] if o.get("type") == "shelf"]
        self.assertEqual(len(shelves), ss["groups"])
        self.assertTrue(all(o["layers"] == 6 for o in shelves))
        self.assertEqual({o["name"][2] for o in shelves}, {"A", "B"})

    def test_rev2_shelf_three_cell_footprint_and_orientation(self):
        shelves = {o["id"]: o for o in self.p["obstacles"] if o.get("type") == "shelf"}
        for key in ("RACK_A1", "RACK_A2", "RACK_A3"):
            self.assertEqual((shelves[key]["y0"], shelves[key]["y1"]), (9, 11))
        for key in ("RACK_B1", "RACK_B2", "RACK_B3"):
            self.assertEqual((shelves[key]["y0"], shelves[key]["y1"]), (19, 21))
        self.assertEqual(self.p["robot"]["radius_cells"], 2)
        # 3格是货架物理占位向上取整，不是把R从2改成3。
        self.assertIn("R仍为2格", self.p["shelf_system"]["rev2_footprint_note"])

    def test_ascii_round_trip_markers(self):
        a = to_ascii(self.base, self.p["start"], self.p["goal"])
        lines = a.splitlines()
        self.assertEqual(lines[self.p["start"][1]][self.p["start"][0]], "S")
        self.assertEqual(lines[self.p["goal"][1]][self.p["goal"][0]], "G")
        b = to_display_ascii(self.base, self.inf, self.p["start"], self.p["goal"]).splitlines()
        self.assertEqual(len(b), 40)
        self.assertIn("+", "".join(b))


if __name__ == "__main__":
    unittest.main(verbosity=2)
