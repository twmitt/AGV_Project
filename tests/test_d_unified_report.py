"""D 侧统一报告、多订单回归、视觉误差接口与半径敏感性测试。"""
import csv
import json
import math
import tempfile
import unittest
from pathlib import Path

from modules.d_a03_planning import (GOAL, START, a03_image_cell_to_world,
                                    load_world_map)
from modules.d_delivery_task import run_delivery_task
from modules.d_unified_report import path_mask_rows, save_report, track_mask_rows
from modules.d_visual_error import evaluate_visual_errors, shift_image, summarize
from modules.d_visual_gate import visual_alignment
from modules.map_model import map_inflate
from modules.vision import classify_qr
from modules.vision_evaluation import standard_image
from tools.validate_d_multi_order import evaluate_order, inject_faults
from tools.validate_d_radius_sensitivity import RADII, analyze_radius

ROOT = Path(__file__).resolve().parents[1]


def load_config(name="d_delivery_example.json"):
    return json.loads((ROOT / "config" / name).read_text(encoding="utf-8"))


class UnifiedReportTests(unittest.TestCase):
    def test_report_outputs_all_evidence(self):
        cfg = load_config()
        with tempfile.TemporaryDirectory() as folder:
            out = Path(folder) / "中文输出"
            target_qr = next(iter(cfg["orders"].values()))["target_qr"]
            result = run_delivery_task(standard_image("AGV-BIN-001")[0],
                                       standard_image(target_qr)[0], cfg,
                                       report_dir=out)
            self.assertEqual(result["state"], "DONE")
            for name in ("mission.json", "summary.json", "path.csv", "track.csv",
                         "state_log.csv", "route_map.png", "trajectory.png", "report.md"):
                self.assertTrue((out / name).is_file(), name)
                self.assertGreater((out / name).stat().st_size, 0, name)
            summary = json.loads((out / "summary.json").read_text(encoding="utf-8"))
            self.assertTrue(summary["passed"])
            self.assertEqual(summary["planning"]["raw_blocked_cells"], 483)
            expected_distance = round((len(result["path"]) - 1)
                                      * summary["planning"]["resolution_m"], 4)
            self.assertEqual(summary["planning"]["planned_distance_m"], expected_distance)
            self.assertEqual(summary["planning"]["bfs_steps"], len(result["path"]) - 1)
            self.assertEqual(summary["motion"]["collision_count"], 0)
            self.assertEqual(summary["mechanism"]["release_decision"], "ALLOW")
            with (out / "path.csv").open(encoding="utf-8-sig", newline="") as f:
                path_rows = list(csv.DictReader(f))
            with (out / "track.csv").open(encoding="utf-8-sig", newline="") as f:
                track_rows = list(csv.DictReader(f))
            self.assertEqual(len(path_rows), len(result["path"]))
            self.assertEqual(len(track_rows), len(result["track"]))
            self.assertTrue(all(r["mask"] == "0" for r in path_rows))
            self.assertTrue(all(r["mask"] == "0" and r["body_clear"] == "1"
                                for r in track_rows))

    def test_failure_still_produces_report_with_deny_reason(self):
        cfg = load_config()
        with tempfile.TemporaryDirectory() as folder:
            result = run_delivery_task(standard_image("AGV-BIN-001")[0],
                                       standard_image("STN-OTHER-01")[0], cfg,
                                       report_dir=Path(folder))
            self.assertEqual(result["state"], "SAFE_STOP")
            self.assertEqual(result["reason"], "payload_mismatch")
            summary = json.loads((Path(folder) / "summary.json").read_text(encoding="utf-8"))
            self.assertFalse(summary["checks"]["arrival_qr_ok"])
            self.assertEqual(summary["mechanism"]["release_decision"], "DENY")
            self.assertTrue((Path(folder) / "trajectory.png").is_file())

    def test_a04_channel_summary_uses_a04_gates(self):
        cfg = load_config()
        with tempfile.TemporaryDirectory() as folder:
            out = Path(folder)
            target_qr = next(iter(cfg["orders"].values()))["target_qr"]
            result = run_delivery_task(standard_image("AGV-BIN-001")[0],
                                       standard_image(target_qr)[0], cfg,
                                       report_dir=out, channel="a04")
            self.assertEqual(result["state"], "DONE")
            self.assertTrue(result["a04_execution"]["all_gates_pass"])
            self.assertNotIn("pickplace_execution", result)
            summary = json.loads((out / "summary.json").read_text(encoding="utf-8"))
            self.assertEqual(summary["mechanism"]["release_decision"], "ALLOW")
            self.assertTrue(summary["checks"]["a04_gates_pass"])
            self.assertTrue(summary["checks"]["mechanism_release"])
            self.assertTrue(summary["passed"])
            self.assertTrue(summary["a04_channel"]["all_gates_pass"])
            self.assertEqual(summary["a04_channel"]["fork_stroke_mm"], 670.0)
            self.assertEqual(len(summary["a04_channel"]["phases"]), 7)
            md = (out / "report.md").read_text(encoding="utf-8")
            self.assertIn("A04七相位门控", md)

    def test_report_includes_a04_stow_and_avoidance(self):
        """D 统一报告可兼容并呈现 C 的 AGV-A04 收拢姿态与行人避障结果。"""
        from modules.controller_a04_mission import run_a04_mission

        result, _ = run_a04_mission(draw=False)
        grid, res = load_world_map()
        inflated = map_inflate(grid, 2)
        radius = 0.40
        evidence = {
            "grid": grid, "inflated": inflated, "resolution_m": res,
            "inflation_radius_cells": 2, "body_radius_m": radius,
            "start_world": START, "goal_world": GOAL,
            "goal_theta_rad": 0.0, "target_qr": "AGV-BIN-001",
            "plan_info": {},
            "path_masks": path_mask_rows(result.get("path", []), inflated, grid, res, radius),
            "track_masks": track_mask_rows(result["track"], inflated, grid, res, radius),
        }
        with tempfile.TemporaryDirectory() as folder:
            out = Path(folder)
            save_report(result, evidence, out)
            summary = json.loads((out / "summary.json").read_text(encoding="utf-8"))
            r2 = summary["r2_integration"]
            self.assertTrue(r2["cargo_stow_check"]["ok"])
            self.assertEqual(r2["avoidance_stats"]["total_collisions"], 0)
            self.assertGreater(r2["avoidance_stats"]["replan_count"], 0)
            self.assertTrue(summary["checks"]["cargo_stow_gate"])
            self.assertTrue(summary["checks"]["avoidance_no_collision"])
            # C 侧 A04 六相位作业门控随结果附带，兼容 D 报告不整块写入 summary
            self.assertTrue(result["a04_execution"]["all_gates_pass"])
            self.assertEqual(len(result["a04_execution"]["timeline"]), 7)
            md = (out / "report.md").read_text(encoding="utf-8")
            self.assertIn("载货姿态门控", md)
            self.assertIn("行人避障", md)


class MultiOrderTests(unittest.TestCase):
    def test_order_table_is_valid_and_reachable(self):
        cfg = load_config("d_orders_30.json")
        self.assertEqual(len(cfg["orders"]), 30)
        grid, res = load_world_map()
        inflated = map_inflate(grid, 2)
        self.assertEqual(cfg.get("expected_category"), "cargo")
        for cargo, order in cfg["orders"].items():
            self.assertEqual(classify_qr(cargo), "cargo")
            # 到站目标码按 B 的 D6 规范统一为货物码（cargo），取各订单货物码本身；
            # RACK- 货架对准码只作视觉漏检边界/异常注入素材，不作投递目标。
            self.assertEqual(classify_qr(order["target_qr"]), "cargo")
            self.assertEqual(order["target_qr"], cargo)
            world = a03_image_cell_to_world(order["goal_cell"], len(grid))
            self.assertEqual(inflated[world[1]][world[0]], 0)
            low, high = cfg["mechanism_limits"]["min_m"], cfg["mechanism_limits"]["max_m"]
            self.assertTrue(low <= order["height_m"] <= high)

    def test_three_orders_and_fault_injection(self):
        cfg = load_config("d_orders_30.json")
        grid, res = load_world_map()
        inflated = map_inflate(grid, 2)
        selected = list(cfg["orders"])[:3]
        with tempfile.TemporaryDirectory() as folder:
            for cargo in selected:
                row = evaluate_order(cargo, cfg["orders"][cargo], cfg, grid, inflated, res,
                                     0.40, report_dir=Path(folder) / cargo)
                self.assertTrue(row["passed"], (cargo, row["reason"], row["checks"]))
            faults = inject_faults(cfg, grid, inflated, res, 0.40, selected[0], Path(folder))
            self.assertEqual(len(faults), 5)
            self.assertTrue(all(f["passed"] for f in faults), faults)


class VisualErrorTests(unittest.TestCase):
    def test_shift_direction_and_gate_invariants(self):
        base, _ = standard_image("RACK-A1-L1")
        right = shift_image(base, 0.40, 0.0)
        check = visual_alignment(right, "RACK-A1-L1", 0.15)
        self.assertFalse(check["ok"])
        self.assertGreater(check["dx_norm"], 0.30)
        result = evaluate_visual_errors()
        summary = summarize(result["threshold"], result["payload"], result["cases"])
        self.assertEqual(summary["total_cases"], 36)
        self.assertTrue(summary["passed"])
        self.assertEqual(summary["safety_violations"], 0)
        self.assertEqual(summary["offset_gate_violations"], 0)
        self.assertEqual(summary["wrong_qr_leaks"], 0)
        self.assertFalse(summary["known_bad_qr"]["accepted"])


class RadiusSensitivityTests(unittest.TestCase):
    def test_design_radius_passes_and_large_radius_blocked(self):
        grid, res = load_world_map()
        start, goal = START, GOAL
        low = analyze_radius(grid, res, start, goal, 0.20)
        design = analyze_radius(grid, res, start, goal, 0.40)
        high = analyze_radius(grid, res, start, goal, 0.80)
        self.assertTrue(low["reachable"] and design["reachable"])
        self.assertFalse(high["reachable"])
        self.assertEqual(design["astar_steps"], 52)
        self.assertEqual(design["bfs_steps"], 52)
        self.assertEqual(design["path_length_m"], 10.4)
        self.assertTrue(design["body_clear"])
        self.assertGreater(design["blocked_cells"], low["blocked_cells"])

    def test_scan_covers_r2_conservative_radius(self):
        """扫描上限覆盖 A03-R2 实车保守半径 R=1.00 m（5 格），且当前地图不可达。"""
        grid, res = load_world_map()
        self.assertIn(1.00, RADII)
        r2 = analyze_radius(grid, res, START, GOAL, 1.00)
        self.assertEqual(r2["radius_cells"], 5)
        self.assertFalse(r2["reachable"])


if __name__ == "__main__":
    unittest.main()
