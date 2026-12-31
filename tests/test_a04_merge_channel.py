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
        from modules.d_a04_docking import load_world_map_rev2
        cls.grid, cls.res = load_world_map_rev2()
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
        # 横向 25 mm -> 一步残差 1.25 mm 通过；80 mm -> C 侧迭代 80→4→0.2 mm 两步收敛通过；
        # 超过允许的初始横偏上限 100 mm 才在 ALIGN 被拒（E_LATERAL）
        ctrl, results = self._run_phases(self._shifted(lateral_m=0.025), "deposit")
        self.assertTrue(all(ok for _, ok, _ in results), results)
        self.assertAlmostEqual(ctrl.audit()["lateral_residual_mm"], 0.0, places=6)
        self.assertEqual(ctrl.audit()["lateral_iterations"], 1)
        ctrl2, results2 = self._run_phases(self._shifted(lateral_m=0.08), "deposit")
        self.assertTrue(all(ok for _, ok, _ in results2), results2)
        self.assertEqual(ctrl2.audit()["lateral_iterations"], 2)
        self.assertAlmostEqual(abs(ctrl2.audit()["actual_docking"]["lateral_error_mm"]), 80.0, delta=0.6)
        ctrl3, results3 = self._run_phases(self._shifted(lateral_m=0.12), "deposit")
        self.assertEqual([ok for _, ok, _ in results3[:3]], [True, True, False])
        self.assertEqual(ctrl3.audit()["reason_code"], "E_LATERAL")

    def test_orders_carry_rack_and_layer_code(self):
        # D 订单的 rack/layer_code 与 136 个合规对接格、B 侧 plate_code_for_order 三方一致
        from modules.a04_camera_feed import plate_code_for_order
        from modules.d_a04_docking import enumerate_dock_cells, remap_orders
        docks = enumerate_dock_cells(self.grid, self.res)
        by_cell = {tuple(d["cell_image"]): d for d in docks}
        self.assertEqual(len(docks), 60)
        for cargo, order in self.cfg["orders"].items():
            dock = by_cell[tuple(order["goal_cell"])]
            rack = dock["shelf_id"].split("_", 1)[-1]
            expected = f"RACK-{rack}-L{order['layer']}"
            self.assertEqual(order["rack"], rack, cargo)
            self.assertEqual(order["layer_code"], expected, cargo)
            self.assertEqual(plate_code_for_order(order), expected, cargo)
            self.assertEqual(order["shelf_id"], dock["shelf_id"], cargo)
            # Rev.2：对接格必须是货架正面（朝中央通道），不得落在背面
            import math as _m
            want = _m.pi / 2 if order["shelf_id"].startswith("RACK_A") else -_m.pi / 2
            self.assertAlmostEqual(order["goal_theta_rad"], want, msg=cargo)
            self.assertEqual(order["fork_x_mm"], 670.0, cargo)
        # 重映射可复现：对现订单表再跑 remap_orders，rack/layer_code 与既有值一致
        remapped, summary = remap_orders(self.cfg)
        self.assertEqual(summary["dock_count"], 60)
        for cargo, order in remapped["orders"].items():
            self.assertEqual(order["rack"], self.cfg["orders"][cargo]["rack"], cargo)
            self.assertEqual(order["layer_code"], self.cfg["orders"][cargo]["layer_code"], cargo)
        self.assertEqual({o["rack"] for o in self.cfg["orders"].values()},
                         {"A1", "A2", "A3", "B1", "B2", "B3"})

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
            # B 侧码校验已接入：货物码 + 层口牌 RACK-<rack>-L<层>（frozenset 由本单 rack 决定）
            gate = ae["code_gate"]
            self.assertTrue(gate["gate_enabled"])
            self.assertEqual(gate["cargo_target_code"], self.order["target_qr"])
            self.assertEqual(gate["layer_plate_code"], self.order["layer_code"])
            self.assertTrue(gate["cargo_check"]["ok"], gate["cargo_check"])
            self.assertTrue(gate["layer_check"]["ok"], gate["layer_check"])
            self.assertNotIn("pickplace_execution", result)
        # 旧通道默认行为保持不变
        legacy = run_delivery_task(cargo, arrival, self.cfg)
        self.assertEqual(legacy["state"], "DONE")
        self.assertIn("pickplace_execution", legacy)
        self.assertNotIn("a04_execution", legacy)


if __name__ == "__main__":
    unittest.main()
