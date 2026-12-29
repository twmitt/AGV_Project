import copy
import json
import unittest
from pathlib import Path
from unittest.mock import patch

import numpy as np

from modules.contracts import Pose
from modules.d_body_safety import swept_circle_clear
from modules.d_delivery_task import _failure_reason, run_delivery_task
from modules.d_visual_gate import height_allowed, visual_alignment
from modules.vision_evaluation import standard_image

ROOT = Path(__file__).resolve().parents[1]


class DeliveryTaskTests(unittest.TestCase):
    def setUp(self):
        self.config = json.loads((ROOT / "config/d_delivery_example.json").read_text(encoding="utf-8"))
        self.cargo = standard_image("AGV-BIN-001")[0]
        # 目标码按 B 的 D6 规范为货物码（cargo），从订单表读取避免硬编码。
        self.target_qr = next(iter(self.config["orders"].values()))["target_qr"]
        self.arrival = standard_image(self.target_qr)[0]

    def test_complete_simulation(self):
        result = run_delivery_task(self.cargo, self.arrival, self.config)
        self.assertEqual(result["state"], "DONE")
        self.assertTrue(result["visual_check"]["ok"])
        self.assertFalse(any(t["collision"] for t in result["track"]))

    def test_unknown_cargo_and_unreachable_goal(self):
        unknown = standard_image("AGV-BIN-002")[0]
        self.assertEqual(run_delivery_task(unknown, self.arrival, self.config)["reason"],
                         "destination_not_found")
        self.config["orders"]["AGV-BIN-001"]["goal_cell"] = [0, 0]
        result = run_delivery_task(self.cargo, self.arrival, self.config)
        self.assertEqual(result["state"], "SAFE_STOP")
        self.assertEqual(result["reason"], "destination_unreachable")

    def test_wrong_target_never_drops(self):
        wrong = standard_image("STN-OTHER-01")[0]
        result = run_delivery_task(self.cargo, wrong, self.config)
        self.assertEqual(result["state"], "SAFE_STOP")
        self.assertEqual(result["reason"], "payload_mismatch")
        self.assertNotIn("DROP", [r["state"] for r in result["logs"]])

    def test_offset_never_drops(self):
        canvas = np.full((500, 500, 3), 255, dtype=np.uint8)
        canvas[100:400, 190:490] = self.arrival
        check = visual_alignment(canvas, self.target_qr, 0.1)
        self.assertEqual(check["reason"], "offset_exceeded")
        result = run_delivery_task(self.cargo, canvas, self.config)
        self.assertEqual(result["state"], "SAFE_STOP")
        self.assertNotIn("DROP", [r["state"] for r in result["logs"]])

    def test_height_limits_and_missing_limits(self):
        self.assertTrue(height_allowed(0.7, {"min_m": 0.3, "max_m": 0.7}))
        self.assertFalse(height_allowed(float("nan"), {"min_m": 0, "max_m": 1}))
        self.assertFalse(height_allowed(0.5, None))
        self.config["orders"]["AGV-BIN-001"]["height_m"] = 1.8
        result = run_delivery_task(self.cargo, self.arrival, self.config)
        self.assertEqual(result["reason"], "height_out_of_range")
        self.assertEqual(result["state"], "SAFE_STOP")
        self.assertEqual(result["track"], [])

    def test_swept_body_detects_between_samples_and_boundary(self):
        grid = [[0] * 5 for _ in range(5)]
        grid[2][2] = 1
        a, b = Pose(0.5, 2.5, 0), Pose(4.5, 2.5, 0)
        self.assertFalse(swept_circle_clear(grid, 1, 0.1, a, b))
        self.assertFalse(swept_circle_clear(grid, 1, 0.6, a, a))
        self.assertTrue(swept_circle_clear(grid, 1, 0.1, a, a))

    def test_deploy_rejection_is_not_masked_by_visual_alignment(self):
        """机构门控拒绝时，reason 不能残留上一次 IDENTIFY 的 aligned。"""
        def unsafe(pose, velocity, peds, **kwargs):
            return False, "作业区前方有行人", 0.01
        with patch("modules.d_delivery_task.check_deploy_safety", unsafe):
            result = run_delivery_task(self.cargo, self.arrival, self.config)
        self.assertEqual(result["state"], "SAFE_STOP")
        self.assertEqual(result["reason"], "deploy_rejected")
        self.assertTrue(result["visual_check"]["ok"])  # 视觉确实成功，但不该当失败原因
        self.assertFalse(result["deploy_check"]["safe"])
        self.assertNotIn("DROP", [r["state"] for r in result["logs"]])

    def test_malformed_config_stops_instead_of_raising(self):
        for label, mutate in (
            ("missing motion", lambda c: c.pop("motion")),
            ("missing theta", lambda c: c["orders"]["AGV-BIN-001"].pop("goal_theta_rad")),
            ("bad theta", lambda c: c["orders"]["AGV-BIN-001"].__setitem__("goal_theta_rad", "x")),
        ):
            with self.subTest(label=label):
                cfg = copy.deepcopy(self.config)
                mutate(cfg)
                result = run_delivery_task(self.cargo, self.arrival, cfg)
                self.assertEqual(result["state"], "SAFE_STOP")
                self.assertEqual(result["reason"], "invalid_task_config")

    def test_failure_reason_priority(self):
        self.assertEqual(_failure_reason({
            "state": "SAFE_STOP", "visual_check": {"ok": True, "reason": "aligned"},
            "deploy_check": {"safe": False, "reason": "未停稳"}}), "deploy_rejected")
        self.assertEqual(_failure_reason({
            "state": "SAFE_STOP", "visual_check": {"ok": False, "reason": "payload_mismatch"}}),
            "payload_mismatch")
        self.assertEqual(_failure_reason({
            "state": "SAFE_STOP", "track": [{"collision": True}]}), "collision")
        self.assertEqual(_failure_reason({
            "state": "SAFE_STOP", "logs": [{"state": "DRIVE", "next": "SAFE_STOP"}]}), "timeout")
        self.assertEqual(_failure_reason({"state": "SAFE_STOP"}), "motion_or_plan_failed")
