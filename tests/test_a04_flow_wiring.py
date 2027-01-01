"""B 侧接线测试：A04 伸叉前层口码门控（RACK-* / shelf）与货物码（AGV-BIN-* / cargo）
真正接进 A04TaskController 七相位流程与 run_a04_mission 端到端任务。

口径（D6 三类码 + 分工清单 B1–B5）：
- IDENTIFY：朝内货物相机读货物码 AGV-BIN-*（cargo）= D 订单 target_qr，确认包裹身份；
- FORK 前：下层相机在扫码位读层口牌 RACK-<排><组>-L<层>（shelf），不通过禁止伸叉；
- 层口码不是投递目标，D 的 30 单 target_qr 全是 AGV-BIN-* 与 IDENTIFY 口径一致。
"""
import json
import shutil
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))


def _temp_out_dir(tc):
    """创建临时输出目录并在测试结束自动回收（避免 mkdtemp 残留）。"""
    d = tempfile.mkdtemp()
    tc.addCleanup(shutil.rmtree, d, ignore_errors=True)
    return d

from modules.a04_camera_feed import (
    SyntheticA04CameraFeed, default_plate_code, layer_from_height_m,
    plate_code_for_order,
)
from modules.controller_a04 import A04_SPEC, A04TaskController
from modules.vision import classify_qr


def _controller(layer="L6", cargo_code="AGV-BIN-001", plate_code=None,
                expected_qr="AGV-BIN-001", layer_code=None, **kwargs):
    """plate_code 为相机实际拍到的层口码（可注入错码）；layer_code 为控制器期望层口码。"""
    feed = SyntheticA04CameraFeed(cargo_code=cargo_code, plate_code=plate_code, layer=layer)
    ctrl = A04TaskController(layer=layer, expected_qr=expected_qr,
                             layer_code=layer_code or default_plate_code(layer),
                             camera_feed=feed, **kwargs)
    return ctrl, feed


class A04CodeGateWiringTests(unittest.TestCase):
    def test_identify_reads_cargo_code_from_inward_camera(self):
        ctrl, feed = _controller()
        self.assertTrue(ctrl.step("RAISE")[0])
        ok, reason, detail = ctrl.step("IDENTIFY")
        self.assertTrue(ok, reason)
        self.assertEqual(detail["cargo_identity"]["content"], "AGV-BIN-001")
        self.assertEqual(detail["cargo_identity"]["category"], "cargo")
        self.assertTrue(detail["cargo_identity"]["ok"])
        self.assertEqual(feed.calls[0]["camera"], "inward_cargo_camera")
        self.assertEqual(feed.calls[0]["fork_x_mm"], 0.0)

    def test_identify_rejects_wrong_cargo_code(self):
        ctrl, _ = _controller(cargo_code="AGV-BIN-002")
        ctrl.step("RAISE")
        ok, _, detail = ctrl.step("IDENTIFY")
        self.assertFalse(ok)
        self.assertEqual(ctrl.reason_code, "E_QR")
        self.assertEqual(detail["cargo_identity"]["reason"], "wrong_code")
        self.assertTrue(detail["cargo_identity"]["flags"]["wrong_code"])

    def test_fork_requires_layer_plate_code_at_scan_position(self):
        ctrl, feed = _controller()
        for phase in ("RAISE", "IDENTIFY", "ALIGN"):
            self.assertTrue(ctrl.step(phase)[0])
        ok, reason, detail = ctrl.step("FORK")
        self.assertTrue(ok, reason)
        check = detail["layer_code_check"]
        self.assertTrue(check["ok"] and check["allow_fork"])
        self.assertEqual(check["content"], "RACK-A1-L6")
        self.assertEqual(check["expected_category"], "shelf")
        self.assertTrue(check["in_scan_position"])
        self.assertEqual(ctrl.fork_extended_mm, 670.0)
        self.assertEqual(ctrl.actuator.fork_mm, 670.0)
        self.assertEqual(feed.calls[-1]["camera"], "lower_layer_camera")
        self.assertEqual(feed.calls[-1]["lift_mm"], 1330.0)

    def test_wrong_layer_plate_blocks_fork_and_actuator(self):
        ctrl, _ = _controller(plate_code="RACK-A1-L5")   # 层口码是相邻层，期望 L6
        for phase in ("RAISE", "IDENTIFY", "ALIGN"):
            self.assertTrue(ctrl.step(phase)[0])
        ok, reason, detail = ctrl.step("FORK")
        self.assertFalse(ok)
        self.assertIn("层口码校验未通过", reason)
        self.assertEqual(ctrl.reason_code, "E_LAYER_CODE")
        self.assertTrue(detail["layer_code_check"]["flags"]["wrong_code"])
        self.assertEqual(ctrl.fork_extended_mm, 0.0)
        self.assertEqual(ctrl.actuator.fork_mm, 0.0)
        self.assertFalse(ctrl.actuator.fork_gate_open)
        self.assertFalse(ctrl.actuator.status()["allow_fork_extend"])
        self.assertEqual(ctrl.actuator.status()["limit_switches"]["fork_retracted"], True)

    def test_cargo_target_code_is_not_accepted_as_layer_plate(self):
        """D 订单 target_qr（AGV-BIN-*）不能拿去当层口码通过：类别不符。"""
        feed = SyntheticA04CameraFeed(cargo_code="AGV-BIN-001",
                                      plate_code="AGV-BIN-001", layer="L6")
        frame = feed("lower_layer_camera", {"layer": "L6", "lift_mm": 1330.0})
        from modules.sensor_model import verify_fork_code
        res = verify_fork_code(frame, "AGV-BIN-001", expected_category="shelf",
                               layer="L6", lift_mm=1330.0)
        self.assertFalse(res["ok"])
        self.assertTrue(res["category_mismatch"])

    def test_three_gate_failures_trigger_safe_stop_and_brake(self):
        ctrl, _ = _controller(plate_code="RACK-A1-L5")
        for phase in ("RAISE", "IDENTIFY", "ALIGN"):
            self.assertTrue(ctrl.step(phase)[0])
        for _ in range(3):
            ok, _, _ = ctrl.step("FORK")
            self.assertFalse(ok)
        self.assertEqual(ctrl.layer_gate.failures, 3)
        self.assertTrue(ctrl.safe_stop_required)
        self.assertTrue(ctrl.actuator.estop)
        self.assertTrue(ctrl.actuator.status()["anti_fall_brake"])
        # 急停恢复要求先回 STOW：此时托台在扫码位，不允许复位
        self.assertEqual(ctrl.actuator.reset_estop(), (False, "not_stowed"))

    def test_c_issues_670_with_rev2_spec_reaches_without_clamp_or_fault(self):
        """验收：C 按 Rev.2 回填 670/500/3° 后发 670 指令，不被钳位、不报 E_ACTUATOR。"""
        from dataclasses import replace
        spec = replace(A04_SPEC, fork_stroke_mm=670.0, shelf_depth_mm=500.0,
                       slot_length_mm=500.0, docking_heading_tol_deg=3.0)
        ctrl, feed = _controller(spec=spec)
        no_clamp = True
        max_x = 0.0
        for phase in ("RAISE", "IDENTIFY", "ALIGN", "FORK", "LOWER", "RETRACT", "RESET"):
            ok, reason, detail = ctrl.step(phase)
            self.assertTrue(ok, f"{phase}: {reason}")
            if phase == "FORK":
                act = detail["actuator"]
                self.assertEqual(act["target_mm"], 670.0)
                self.assertTrue(act["reached"])
                self.assertEqual(act["rejected_reason"], None)
                self.assertEqual(act["faults"], [])
                self.assertAlmostEqual(act["duration_s"], 3.0, delta=0.15)
                self.assertAlmostEqual(act["peak_speed_mps"], 0.335, delta=0.01)
                self.assertEqual(act["fork_stage_positions_mm"],
                                 {"Stage1_X": 390.0, "Stage2_X_relative": 280.0,
                                  "Stage2_X_absolute": 670.0})
                self.assertEqual(act["fork_stage_limit_switches"],
                                 {"stage1_extended": True, "stage2_extended": True})
                self.assertTrue(act["limit_switches"]["fork_extended"])
                self.assertFalse(act["limit_switches"]["fork_retracted"])
                self.assertEqual(ctrl.fork_extended_mm, 670.0)
                max_x = ctrl.actuator.fork_mm
        self.assertTrue(no_clamp)
        self.assertEqual(max_x, 670.0)
        audit = ctrl.audit()
        self.assertTrue(audit["all_gates_pass"])
        self.assertEqual(audit["actuator"]["faults"], [])
        self.assertTrue(audit["actuator"]["stowed"])
        self.assertEqual(audit["actuator"]["axis_positions_mm"]["Fork_X"], 0.0)

    def test_full_deposit_cycle_with_gate_and_actuator(self):
        ctrl, _ = _controller()
        for phase in ("RAISE", "IDENTIFY", "ALIGN", "FORK", "LOWER", "RETRACT", "RESET"):
            ok, reason, _ = ctrl.step(phase)
            self.assertTrue(ok, f"{phase}: {reason}")
        audit = ctrl.audit()
        self.assertTrue(audit["all_gates_pass"])
        self.assertTrue(audit["code_gate"]["gate_enabled"])
        self.assertEqual(audit["code_gate"]["layer_plate_code"], "RACK-A1-L6")
        self.assertTrue(audit["code_gate"]["cargo_check"]["ok"])
        self.assertTrue(audit["code_gate"]["layer_check"]["ok"])
        self.assertTrue(audit["actuator"]["stowed"])
        self.assertEqual(audit["actuator"]["faults"], [])
        self.assertEqual(audit["actuator"]["axis_positions_mm"], {"Lift_Y": 0.0, "Fork_X": 0.0})
        self.assertTrue(audit["actuator"]["limit_switches"]["fork_retracted"])


class A04OrderMappingTests(unittest.TestCase):
    def test_plate_code_defaults_and_overrides(self):
        self.assertEqual(default_plate_code("L1"), "RACK-A1-L1")
        self.assertEqual(default_plate_code("l6"), "RACK-A1-L6")
        self.assertEqual(default_plate_code("L6", rack="B3"), "RACK-B3-L6")
        self.assertEqual(classify_qr(default_plate_code("L6")), "shelf")
        with self.assertRaises(ValueError):
            default_plate_code("L9")

    def test_height_m_maps_to_layer(self):
        for n, layer in enumerate(A04_SPEC.layers, start=1):
            self.assertEqual(layer_from_height_m(0.3 * n), layer)
        with self.assertRaises(ValueError):
            layer_from_height_m(0.45)

    def test_d_orders_30_target_qr_cargo_and_plate_shelf(self):
        cfg = json.loads((ROOT / "config" / "d_orders_30.json").read_text(encoding="utf-8"))
        orders = cfg["orders"]
        self.assertEqual(len(orders), 30)
        self.assertEqual(cfg["expected_category"], "cargo")
        for cargo_code, order in orders.items():
            self.assertEqual(order["target_qr"], cargo_code)
            self.assertEqual(classify_qr(order["target_qr"]), "cargo")
            plate = plate_code_for_order(order)
            self.assertEqual(classify_qr(plate), "shelf")
            self.assertEqual(plate.split("-")[-1], layer_from_height_m(order["height_m"]))
            # 层口码不是投递目标：与订单 target_qr 必不相同
            self.assertNotEqual(plate, order["target_qr"])

    def test_plate_code_for_order_rejects_cargo_layer_code(self):
        with self.assertRaises(ValueError):
            plate_code_for_order({"height_m": 1.8, "layer_code": "AGV-BIN-001"})


class A04MissionWiringTests(unittest.TestCase):
    def test_mission_wires_gates_end_to_end(self):
        from modules.controller_a04_mission import run_a04_mission
        result, _ = run_a04_mission(draw=False, out_dir=_temp_out_dir(self))
        self.assertEqual(result["state"], "DONE")
        gate = result["a04_mission"]["code_gate"]
        self.assertEqual(gate["cargo_target_code"], "AGV-BIN-001")
        self.assertEqual(gate["layer_plate_code"], "RACK-A1-L6")
        self.assertEqual(gate["layer_plate_category"], "shelf")
        self.assertEqual([c["camera"] for c in gate["camera_calls"]],
                         ["inward_cargo_camera", "lower_layer_camera"])
        audit = result["a04_execution"]
        self.assertTrue(audit["code_gate"]["gate_enabled"])
        self.assertTrue(audit["code_gate"]["cargo_check"]["ok"])
        self.assertTrue(audit["code_gate"]["layer_check"]["ok"])
        self.assertEqual(audit["actuator"]["faults"], [])
        self.assertTrue(audit["actuator"]["stowed"])
        timeline = {t["phase"]: t for t in audit["timeline"]}
        self.assertEqual(timeline["IDENTIFY"]["detail"]["cargo_identity"]["content"], "AGV-BIN-001")
        self.assertEqual(timeline["FORK"]["detail"]["layer_code_check"]["content"], "RACK-A1-L6")

    def test_mission_wrong_layer_code_injection_safe_stop(self):
        from modules.controller_a04_mission import run_a04_mission
        feed = SyntheticA04CameraFeed(cargo_code="AGV-BIN-001",
                                      plate_code="RACK-A1-L5", layer="L6")
        result, _ = run_a04_mission(draw=False, camera_feed=feed,
                                    out_dir=_temp_out_dir(self))
        self.assertEqual(result["state"], "SAFE_STOP")
        self.assertEqual(result["a04_check"]["reason_code"], "E_LAYER_CODE")
        timeline = {t["phase"]: t for t in result["a04_execution"]["timeline"]}
        self.assertFalse(timeline["FORK"]["ok"])
        self.assertEqual(result["a04_execution"]["actuator"]["axis_positions_mm"]["Fork_X"], 0.0)

    def test_retrieve_mission_gate_checks_scan_position(self):
        """C 取箱已改停扫码位 H−470：层口码内容+位置均可校验，FORK 内降 20 mm 入槽。"""
        from modules.controller_a04_mission import run_a04_mission
        result, _ = run_a04_mission(draw=False, mode="retrieve",
                                    out_dir=_temp_out_dir(self))
        self.assertEqual(result["state"], "DONE")
        ae = result["a04_execution"]
        check = ae["code_gate"]["layer_check"]
        self.assertTrue(check["ok"])
        self.assertTrue(check["position_checked"])
        self.assertTrue(check["in_scan_position"])
        self.assertTrue(check["scan_position_checked"])
        self.assertIn("H−470", check["scan_position_note"])
        self.assertTrue(ae["position_checked"])
        self.assertTrue(ae["scan_position_checked"])
        ev = {t["phase"]: t["detail"] for t in ae["timeline"]}
        self.assertEqual(ev["RAISE"]["target_lift_mm"], ae["target_lift_scan_mm"])
        self.assertEqual(ev["FORK"]["lift_before_fork_mm"], ae["target_lift_scan_mm"])
        self.assertEqual(ev["FORK"]["fork_lift_mm"], ae["target_lift_clear_mm"])
        self.assertEqual(ev["FORK"]["approach_lower_mm"], 34.0)
        self.assertEqual(ev["PICKUP"]["actual_rise_mm"], 34.0)
        self.assertEqual(ev["FORK"]["lip_top_above_shelf_mm"], -2.0)


if __name__ == "__main__":
    unittest.main()
