# -*- coding: utf-8 -*-
"""A04-L Rev.2 纯解析回归：不依赖SolidWorks，验证±75、槽、行程与时间轴。"""
from __future__ import annotations

import math
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))
if str(ROOT / "scripts") not in sys.path:
    sys.path.insert(0, str(ROOT / "scripts"))

import a04_layer_design as d  # noqa: E402


class A04LayerDesignTests(unittest.TestCase):
    def test_decision_values(self):
        self.assertEqual(d.FORK_TOTAL_STROKE_MM, 670.0)
        self.assertEqual(d.FORK_STAGE1_STROKE_MM + d.FORK_STAGE2_STROKE_MM, d.FORK_TOTAL_STROKE_MM)
        self.assertEqual(d.SHELF_DEPTH_MM, 500.0)
        self.assertTrue(d.SLOT_THROUGH)
        self.assertGreaterEqual(d.SLOT_LENGTH_MM, 400.0)
        self.assertEqual(d.SLOT_WIDTH_MM, 34.0)
        self.assertEqual(d.SLOT_CENTER_Z_MM, 80.0)

    def test_tote_contacts_lip_and_sits_on_tines(self):
        self.assertEqual(d.TOTE_FRONT_FACE_X_MM, d.FORK_LIP_LOCAL_X_MIN_MM)
        self.assertEqual(d.TOTE_BOTTOM_Y_MIN_MM, 490.0)
        self.assertGreaterEqual(d.TOTE_X_MIN_MM, d.TINE_LOCAL_X_MIN_MM)
        self.assertLessEqual(d.TOTE_X_MAX_MM, d.TINE_LOCAL_X_MAX_MM)

    def test_plus_minus_75_complete_support_and_back_clearance(self):
        t = d.tolerance_checks()
        self.assertAlmostEqual(t["lag75_tote_rear_inside_shelf_mm"], 27.0)
        self.assertGreater(t["lag75_tote_rear_inside_shelf_mm"], 0.0)
        self.assertGreater(t["lag75_tote_front_to_shelf_back_mm"], 0.0)
        self.assertAlmostEqual(t["over75_fork_tip_to_back_mm"], 35.0)
        self.assertGreater(t["over75_fork_tip_to_back_mm"], 0.0)
        self.assertAlmostEqual(t["over75_crossbar_front_to_shelf_front_clearance_mm"], 35.0)
        self.assertGreater(t["over75_cargo_camera_lens_to_shelf_front_clearance_mm"], 0.0)
        self.assertGreater(t["over75_tote_rear_inside_shelf_mm"], 0.0)
        self.assertGreater(t["over75_tote_front_to_shelf_back_mm"], 0.0)

    def test_slot_and_support(self):
        self.assertEqual((d.SLOT_Z_LEFT_INNER_MM, d.SLOT_Z_LEFT_OUTER_MM), (-97.0, -63.0))
        self.assertEqual((d.SLOT_Z_RIGHT_INNER_MM, d.SLOT_Z_RIGHT_OUTER_MM), (63.0, 97.0))
        self.assertEqual(d.slot_solid_support_under_tote_mm(), 126.0)
        self.assertEqual(d.SLOT_WIDTH_MM - d.TINE_WIDTH_MM, 6.0)

    def test_l1_lower_needs_minus_190_and_is_covered(self):
        self.assertEqual(d.raise_lift_mm(300.0), -170.0)
        self.assertEqual(d.lower_lift_mm(300.0), -190.0)
        self.assertLessEqual(d.LIFT_MIN_MM, -190.0)
        for h in d.LAYER_HEIGHTS_MM:
            self.assertLessEqual(d.raise_lift_mm(h), d.LIFT_MAX_MM)
            self.assertGreaterEqual(d.raise_lift_mm(h), d.LIFT_MIN_MM)
            self.assertGreaterEqual(d.lower_lift_mm(h), d.LIFT_MIN_MM)
            self.assertLessEqual(d.lower_lift_mm(h), d.LIFT_MAX_MM)

    def test_camera_and_vehicle_envelope(self):
        e = d.envelope_checks()
        self.assertEqual(e["overall_length_with_camera_mm"], 670.0)
        self.assertEqual(e["overall_width_mm"], 418.0)
        self.assertLess(e["overall_half_diagonal_mm"], d.RADIUS_M * 1000.0)
        self.assertEqual(d.RADIUS_CELLS, 2)
        c = d.camera_checks()
        for row in c["lower_layer_camera"]:
            self.assertAlmostEqual(row["horizontal_distance_mm"], 270.0)
            self.assertAlmostEqual(row["axis_down_deg"], 3.393, delta=0.01)
            self.assertGreater(row["slant_distance_mm"], 270.0)
        self.assertFalse(c["top_camera_example_L6"]["reads_layer_qr"])

    def test_sequence_end_state_and_decoupling(self):
        rows = d.sample_schedule("L3", 0.05)
        self.assertEqual(len(rows), 281)
        last = rows[-1]
        h = 900.0
        self.assertAlmostEqual(last["lift_y"], 0.0)
        self.assertAlmostEqual(last["stage1_x"], 0.0)
        self.assertAlmostEqual(last["stage2_x"], 0.0)
        self.assertAlmostEqual(last["fork_total_mm"], 0.0)
        self.assertAlmostEqual(last["tote_x"], d.FORK_TOTAL_STROKE_MM)
        self.assertAlmostEqual(last["tote_y"], d.lower_lift_mm(h))
        mid = next(r for r in rows if abs(r["t_s"] - 7.3) < 1e-6)
        self.assertAlmostEqual(mid["fork_total_mm"], d.FORK_TOTAL_STROKE_MM)
        self.assertAlmostEqual(mid["tote_x"], d.FORK_TOTAL_STROKE_MM)
        retracted = next(r for r in rows if abs(r["t_s"] - 10.6) < 1e-6)
        self.assertAlmostEqual(retracted["fork_total_mm"], 0.0)
        self.assertAlmostEqual(retracted["tote_x"], d.FORK_TOTAL_STROKE_MM)
        self.assertAlmostEqual(retracted["tote_y"], d.lower_lift_mm(h))

    def test_motion_phases_cover_duration(self):
        self.assertEqual(d.PHASES[0][1], 0.0)
        self.assertEqual(d.PHASES[-1][2], d.DURATION_S)
        for a, b in zip(d.PHASES, d.PHASES[1:]):
            self.assertAlmostEqual(a[2], b[1])
        self.assertEqual(int(round(d.DURATION_S * d.FPS)) + 1, 141)


if __name__ == "__main__":
    unittest.main()
