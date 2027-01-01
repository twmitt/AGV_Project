"""C5 故障分级应急处置与恢复闭环单元测试。"""
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from modules.controller_a04 import (
    A04_REASON_CODES, A04_SPEC, A04TaskController, a04_params,
)
from modules.controller_fault_recovery import (
    CLEAR_FORK, CLEAR_WAIT, FaultRecoveryManager, MANUAL_INTERVENTION,
    RE_ALIGN, RE_DOCK, RE_SCAN, RECOVERY_POLICY, STOW_AND_STOP,
)
from modules.d_a03_planning import GOAL, START, load_world_map
from modules.simulation import run_mission


class FaultRecoveryPolicyTests(unittest.TestCase):
    def test_policy_covers_all_a04_reason_codes(self):
        self.assertTrue(set(A04_REASON_CODES) <= set(RECOVERY_POLICY))
        for code, (action, max_attempts, _, _) in RECOVERY_POLICY.items():
            self.assertTrue(action)
            self.assertGreaterEqual(max_attempts, 0)

    def test_retry_limit_escalates_to_safe_stop(self):
        mgr = FaultRecoveryManager()
        decisions = [mgr.plan("E_QR", "IDENTIFY") for _ in range(5)]
        self.assertEqual([d.retry_allowed for d in decisions], [True, True, True, False, False])
        self.assertEqual(decisions[2].action, RE_SCAN)
        self.assertEqual(decisions[3].action, STOW_AND_STOP)
        self.assertFalse(decisions[3].retry_allowed)
        self.assertTrue(decisions[3].manual_required)

    def test_out_of_range_and_mast_height_require_manual(self):
        mgr = FaultRecoveryManager()
        for code in ("E_LIFT_RANGE", "E_MAST_HEIGHT", "E_STOW"):
            d = mgr.plan(code, "RAISE")
            self.assertFalse(d.retry_allowed)
            self.assertTrue(d.manual_required)

    def test_preview_plan_does_not_consume_retry_budget(self):
        mgr = FaultRecoveryManager()
        mgr.plan("E_LIDAR", "FORK", record=False)
        self.assertEqual(mgr.attempts, {})
        self.assertTrue(mgr.plan("E_LIDAR", "FORK").retry_allowed)


class FaultRecoveryExecutionTests(unittest.TestCase):
    def test_can_resume_requires_stow_empty_powered_and_clear(self):
        ctrl = A04TaskController(layer="L6")
        ok, reason, detail = FaultRecoveryManager.can_resume(ctrl)
        self.assertTrue(ok, reason)
        ctrl.fork_extended_mm = 100.0
        self.assertFalse(FaultRecoveryManager.can_resume(ctrl)[0])
        ctrl.fork_extended_mm = 0.0
        self.assertTrue(FaultRecoveryManager.can_resume(ctrl)[0])
        ctrl.tote_on_fork = True
        self.assertFalse(FaultRecoveryManager.can_resume(ctrl, require_empty=True)[0])
        self.assertTrue(FaultRecoveryManager.can_resume(ctrl)[0])  # 放箱去程载箱属正常任务态
        ctrl.tote_on_fork = False
        ctrl.tote_on_fork = False
        ctrl.actuator.set_estop(True)
        self.assertFalse(FaultRecoveryManager.can_resume(ctrl)[0])
        ctrl.actuator.set_estop(False)
        ctrl.actuator.set_power(False)
        self.assertFalse(FaultRecoveryManager.can_resume(ctrl)[0])
        ctrl.actuator.set_power(True)
        ctrl.last_lidar = {"lidar_clear": False}
        self.assertFalse(FaultRecoveryManager.can_resume(ctrl)[0])

    def test_lateral_realign_recovers_small_offset_but_not_over_limit(self):
        ctrl = A04TaskController(layer="L6", lateral_error_mm=20.0)
        rec = ctrl.recover("E_LATERAL", "ALIGN")
        self.assertEqual(rec["decision"]["action"], RE_ALIGN)
        self.assertEqual(rec["retry_phase"], "ALIGN")
        self.assertAlmostEqual(ctrl.lateral_residual_mm, 0.0, places=6)
        ctrl2 = A04TaskController(layer="L6", lateral_error_mm=120.0)
        rec2 = ctrl2.recover("E_LATERAL", "ALIGN")
        self.assertEqual(rec2["retry_phase"], "")
        self.assertTrue(rec2["execution"]["manual_required"])

    def test_rescan_returns_to_scan_height(self):
        ctrl = A04TaskController(layer="L6")
        ctrl.lift_mm = 1330.0
        ctrl.actuator.lift_mm = 1330.0
        rec = ctrl.recover("E_QR", "IDENTIFY")
        self.assertEqual(rec["decision"]["action"], RE_SCAN)
        self.assertEqual(rec["retry_phase"], "IDENTIFY")
        self.assertAlmostEqual(ctrl.lift_mm, ctrl.target_lift_scan_mm, places=4)

    def test_fork_jam_empty_fork_returns_to_stow(self):
        ctrl = A04TaskController(layer="L6")
        ctrl.tote_on_fork = False  # 空叉卡滞
        ctrl.lift_mm = ctrl.target_lift_scan_mm
        ctrl.fork_extended_mm = A04_SPEC.fork_stroke_mm
        ctrl.actuator.lift_mm = ctrl.lift_mm
        ctrl.actuator.fork_mm = ctrl.fork_extended_mm
        rec = ctrl.recover("E_ACTUATOR", "FORK")
        self.assertEqual(rec["decision"]["action"], CLEAR_FORK)
        self.assertTrue(rec["resume"]["ok"], rec["resume"]["reason"])
        self.assertEqual(ctrl.fork_extended_mm, 0.0)
        self.assertEqual(ctrl.lift_mm, 0.0)

    def test_drop_failure_with_tote_never_retracts_loaded_fork(self):
        """落箱失败（料箱仍在叉上）严禁带箱收叉，仅降至 H−504 让位位并请求人工。"""
        ctrl = A04TaskController(layer="L6", mode="deposit")
        ctrl.tote_on_fork = True
        ctrl.tote_on_shelf = False
        ctrl.lift_mm = ctrl.target_lift_release_mm
        ctrl.fork_extended_mm = A04_SPEC.fork_stroke_mm
        ctrl.actuator.lift_mm = ctrl.lift_mm
        ctrl.actuator.fork_mm = ctrl.fork_extended_mm
        rec = ctrl.recover("E_HANDOFF", "LOWER")
        self.assertTrue(rec["execution"]["manual_required"])
        self.assertFalse(rec["resume"]["ok"])
        self.assertEqual(ctrl.fork_extended_mm, A04_SPEC.fork_stroke_mm)
        self.assertAlmostEqual(ctrl.lift_mm, ctrl.target_lift_clear_mm, places=3)

    def test_estop_lock_refuses_automatic_actuation(self):
        ctrl = A04TaskController(layer="L6")
        ctrl.lift_mm = 1300.0
        ctrl.actuator.lift_mm = 1300.0
        ctrl.actuator.set_estop(True)
        rec = ctrl.recover("E_ACTUATOR", "FORK")
        self.assertFalse(rec["execution"]["executed"])
        self.assertTrue(rec["execution"]["manual_required"])
        self.assertAlmostEqual(ctrl.lift_mm, 1300.0, places=4)

    def test_audit_exposes_recovery_evidence(self):
        ctrl = A04TaskController(layer="L6", face_distance_mm=650.0)
        ctrl.step("RAISE")
        ok, _, _ = ctrl.step("IDENTIFY")
        self.assertFalse(ok)
        audit = ctrl.audit()
        self.assertEqual(audit["reason_code"], "E_FACE_DIST")
        self.assertEqual(audit["fault_recovery"]["planned_actions"][0]["action"], RE_DOCK)
        self.assertGreaterEqual(len(audit["fault_recovery"]["can_resume"]), 2)


class MissionAutoRecoveryTests(unittest.TestCase):
    def test_transient_lidar_block_auto_recovers_to_done(self):
        """瞬时 LiDAR 遮挡：停等清障复测通过后自动恢复行驶并完成交接。"""
        grid, _ = load_world_map()
        params = a04_params(A04_SPEC)
        ctrl = A04TaskController(layer="L6", expected_qr="AGV-BIN-001")
        inflated = None
        from modules.map_model import map_inflate
        inflated = map_inflate(grid, A04_SPEC.inflation_radius_cells)
        calls = {"n": 0}

        def lidar_cb(pose, ped_poses):
            calls["n"] += 1
            frame = ctrl.lidar_feedback(grid, pose, ped_poses, inflated=inflated)
            if calls["n"] == 1:
                return False, "瞬时遮挡", dict(frame[2], lidar_clear=False)
            return frame

        result = run_mission(
            grid, START, GOAL, str(ROOT / "data" / "qr_base.png"), params,
            goal_theta_rad=0.0, expected_payload="AGV-BIN-001",
            identify_validator=lambda img, payload: {"ok": True},
            lidar_feedback=lidar_cb, cargo_stow_checker=ctrl.stow_checker,
            accel_limit_mps2=A04_SPEC.design_accel_mps2,
            a04_enabled=True, a04_controller=ctrl, fault_recovery=True)
        self.assertEqual(result["state"], "DONE", result.get("a04_check"))
        records = result["fault_recovery"]["records"]
        self.assertEqual(len(records), 1)
        self.assertEqual(records[0]["decision"]["action"], CLEAR_WAIT)
        self.assertEqual(records[0]["retry_phase"], "DRIVE")
        self.assertTrue(result["a04_execution"]["all_gates_pass"])

    def test_unrecoverable_fault_still_safe_stops(self):
        ctrl = A04TaskController(layer="L9")  # 不存在层：行程越界
        rec = ctrl.recover("E_LIFT_RANGE", "RAISE")
        self.assertEqual(rec["decision"]["action"], MANUAL_INTERVENTION)
        self.assertFalse(rec["retry_phase"])
        self.assertTrue(rec["decision"]["manual_required"])
        self.assertFalse(rec["execution"]["retry_phase"])
        self.assertEqual(rec["execution"]["details"]["policy"], "禁止自动动轴，等待人工确认与任务改派")


if __name__ == "__main__":
    unittest.main()
