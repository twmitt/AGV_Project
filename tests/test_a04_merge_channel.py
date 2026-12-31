"""方案一合并通道测试：C 侧七相位控制器为主控 + D 侧实际到位几何门控。"""
import json
import math
import unittest
from pathlib import Path

from modules.contracts import Pose, cell_to_pose
from modules.controller_a04 import A04_PHASES, A04_RETRIEVE_PHASES, A04TaskController
from modules.d_a04_docking import make_a04_docking_auditor
from modules.d_a03_planning import a03_image_cell_to_world, load_world_map
from modules.d_delivery_task import run_delivery_task
from modules.vision_evaluation import standard_image

ROOT = Path(__file__).resolve().parents[1]


class A04MergeChannelTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.grid, cls.res = load_world_map()
        cfg = json.loads((ROOT / "config/d_orders_30.json").read_text(encoding="utf-8-sig"))
        cls.cfg = cfg
        cls.cargo, cls.order = next((c, o) for c, o in cfg["orders"].items()
                                    if o["layer"] == 6)
        cls.goal_world = a03_image_cell_to_world(cls.order["goal_cell"], len(cls.grid))
        cls.theta = float(cls.order["goal_theta_rad"])
        cls.target = cell_to_pose(cls.goal_world, cls.res, cls.theta)
        cls.height = float(cls.order["height_m"])
        cls.auditor = staticmethod(make_a04_docking_auditor(cls.target, cls.theta, cls.height))

    def _shifted(self, forward_m=0.0, lateral_m=0.0, heading_deg=0.0):
        lat = (-math.sin(self.theta), math.cos(self.theta))
        fwd = (math.cos(self.theta), math.sin(self.theta))
        x = self.target.x_m + forward_m * fwd[0] + lateral_m * lat[0]
        y = self.target.y_m + forward_m * fwd[1] + lateral_m * lat[1]
        return Pose(x, y, self.theta + math.radians(heading_deg))

    def _run_phases(self, pose, mode):
        """按状态机口径逐相位推进：任一相位失败即刻停（等价 SAFE_STOP），不再走后续相位。"""
        ctrl = A04TaskController(layer="L6", expected_qr=self.order["target_qr"],
                                 mode=mode, docking_auditor=self.auditor)
        results = []
        for phase in (A04_RETRIEVE_PHASES if mode == "retrieve" else A04_PHASES):
            ok, reason, _ = ctrl.step(phase, pose)
            results.append((phase, ok, reason))
            if not ok:
                break
        return ctrl, results

    def test_auditor_measures_actual_pose_geometry(self):
        info = self.auditor(self.target)
        self.assertTrue(info["ok"])
        self.assertAlmostEqual(info["face_distance_mm"], 500.0, delta=1.0)
        self.assertAlmostEqual(info["heading_error_deg"], 0.0, places=6)
        self.assertAlmostEqual(info["lateral_error_mm"], 0.0, places=6)
        lat = self.auditor(self._shifted(lateral_m=0.03))
        self.assertTrue(lat["ok"])
        self.assertAlmostEqual(abs(lat["lateral_error_mm"]), 30.0, delta=0.6)
        # 前进 60 mm（面距 440 mm）仍可完整落板（前冲容差 ±0.08 m 内）
        near = self.auditor(self._shifted(forward_m=0.06))
        self.assertTrue(near["ok"])
        self.assertAlmostEqual(near["face_distance_mm"], 440.0, delta=1.0)
        bad = self.auditor(self._shifted(heading_deg=4.0))
        self.assertFalse(bad["ok"])
        self.assertEqual(bad["reason_code"], "E_HEADING")
        far = self.auditor(self._shifted(forward_m=-0.10))
        self.assertFalse(far["ok"])
        self.assertEqual(far["reason_code"], "E_FACE_DIST")

    def test_seven_phase_deposit_and_retrieve_pass_with_actual_pose(self):
        for mode, phase_cls in (("deposit", A04_PHASES), ("retrieve", A04_RETRIEVE_PHASES)):
            ctrl, results = self._run_phases(self._shifted(lateral_m=0.02), mode)
            self.assertTrue(all(ok for _, ok, _ in results), (mode, results))
            self.assertEqual([p for p, _, _ in results], list(phase_cls))
            repo = ctrl.audit()
            self.assertTrue(repo["all_gates_pass"], repo["failures"])
            self.assertTrue(repo["handoff"]["handoff_ok"])
            self.assertEqual(len(repo["timeline"]), 7)
            self.assertEqual(repo["docking"]["docking_source"], "actual_pose")
            self.assertEqual([t["phase"] for t in repo["timeline"]], list(phase_cls))
        self.assertIn("LOWER", A04_PHASES)
        self.assertNotIn("PICKUP", A04_PHASES)
        self.assertIn("PICKUP", A04_RETRIEVE_PHASES)

    def test_actual_gate_rejects_heading_that_nominal_gate_would_pass(self):
        # C 侧名义航向 0° 会放行；注入实际到位后 4°（超 3°、仍在 C 名义 5° 内）必须拒绝
        ctrl, _ = self._run_phases(self._shifted(heading_deg=4.0), "deposit")
        repo = ctrl.audit()
        self.assertFalse(repo["all_gates_pass"])
        self.assertFalse(repo["gates"]["IDENTIFY"])
        self.assertEqual(repo["reason_code"], "E_HEADING")
        self.assertEqual(len(repo["timeline"]), 2)  # RAISE 通过后 IDENTIFY 立即挡下

    def test_align_consumes_actual_lateral_offset(self):
        # 横向 25 mm -> ALIGN 残差 1.25 mm 通过；横向 80 mm -> 残差 4 mm 超 ±3 mm 被拒
        ctrl, results = self._run_phases(self._shifted(lateral_m=0.025), "deposit")
        self.assertTrue(all(ok for _, ok, _ in results), results)
        self.assertAlmostEqual(ctrl.audit()["lateral_residual_mm"], 0.0, places=6)
        ctrl2, results2 = self._run_phases(self._shifted(lateral_m=0.08), "deposit")
        self.assertEqual([ok for _, ok, _ in results2[:3]], [True, True, False])
        self.assertEqual(ctrl2.audit()["reason_code"], "E_LATERAL")

    def test_delivery_task_a04_channel_deposit_and_retrieve(self):
        cargo = standard_image(self.cargo)[0]
        arrival = standard_image(self.order["target_qr"])[0]
        for mode, must_have in (("deposit", "LOWER"), ("retrieve", "PICKUP")):
            result = run_delivery_task(cargo, arrival, self.cfg,
                                       channel="a04", a04_mode=mode)
            self.assertEqual(result["state"], "DONE", result.get("reason"))
            ae = result["a04_execution"]
            self.assertEqual(ae["mode"], mode)
            self.assertTrue(ae["all_gates_pass"], ae["failures"])
            self.assertTrue(ae["handoff"]["handoff_ok"])
            phases = [t["phase"] for t in ae["timeline"]]
            self.assertEqual(len(phases), 7)
            self.assertIn(must_have, phases)
            self.assertEqual(ae["docking"]["docking_source"], "actual_pose")
            self.assertAlmostEqual(ae["docking"]["actual"]["face_distance_mm"], 500.0,
                                   delta=80.0)
            self.assertNotIn("pickplace_execution", result)
        # 旧通道默认行为保持不变
        legacy = run_delivery_task(cargo, arrival, self.cfg)
        self.assertEqual(legacy["state"], "DONE")
        self.assertIn("pickplace_execution", legacy)
        self.assertNotIn("a04_execution", legacy)


if __name__ == "__main__":
    unittest.main()
