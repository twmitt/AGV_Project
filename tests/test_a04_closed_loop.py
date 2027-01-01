# -*- coding: utf-8 -*-
"""C 侧控制模块：A04 全流程连续闭环（取箱→载箱转运→放箱）回归。

验收口径（对应仿真器「全流程闭环演示」与答辩口径）：
1. 两段 run_mission 均以 DONE 结束，料箱最终在目标货架层板；
2. 第 2 段以第 1 段末位姿连续出发（continuity_gap_m ≈ 0），
   A* 起点为取箱对接格而非世界起点 START=(14,4)——不存在"瞬移回起点"；
3. 全程 0 碰撞。
"""
import unittest


class A04ClosedLoopTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        from modules.controller_a04_mission import run_a04_closed_loop_mission
        cls.result = run_a04_closed_loop_mission(draw=False)
        cls.cl = cls.result["closed_loop"]

    def test_both_legs_done_and_tote_placed(self):
        self.assertEqual(self.cl["leg1_state"], "DONE", "取箱段未完成")
        self.assertEqual(self.cl["leg2_state"], "DONE", "转运+放箱段未完成")
        self.assertTrue(self.cl["tote_on_shelf_after_place"], "放箱后料箱不在目标层板")

    def test_pose_continuous_between_legs(self):
        """第 2 段起始位姿与第 1 段末位姿一致（不重置、不瞬移）。"""
        self.assertLessEqual(self.cl["continuity_gap_m"], 1e-6,
                             "两段之间位姿不连续，出现重置跳变")
        end1, start2 = self.cl["leg1_end_pose_m"], self.cl["leg2_start_pose_m"]
        self.assertAlmostEqual(end1["x"], start2["x"], places=4)
        self.assertAlmostEqual(end1["y"], start2["y"], places=4)

    def test_leg2_starts_at_pick_dock_not_world_start(self):
        """第 2 段 A* 起点为取箱对接格 (24,23)，而非世界起点 START=(14,4)。"""
        self.assertFalse(self.cl["leg2_start_is_world_start"],
                         "第 2 段从世界起点出发，说明位姿被重置")
        self.assertEqual(self.cl["leg2_start_cell"], [24, 23],
                         "第 2 段起点格不是取箱对接格")

    def test_no_collision(self):
        self.assertEqual(self.cl["total_collisions"], 0, "闭环全程出现碰撞")


if __name__ == "__main__":
    unittest.main()
