# -*- coding: utf-8 -*-
"""A04-L Rev.2 纯解析回归：不依赖SolidWorks，验证±80、槽、行程与时间轴。"""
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

    def test_plus_minus_80_complete_support_and_back_clearance(self):
        t = d.tolerance_checks()
        self.assertEqual(d.DOCK_ERROR_MM, 80.0)
        self.assertAlmostEqual(t["lag_tote_rear_inside_shelf_mm"], 22.0)
        self.assertGreater(t["lag_tote_rear_inside_shelf_mm"], 0.0)
        self.assertGreater(t["lag_tote_front_to_shelf_back_mm"], 0.0)
        self.assertAlmostEqual(t["over_fork_tip_to_back_mm"], 30.0)
        self.assertGreater(t["over_fork_tip_to_back_mm"], 0.0)
        self.assertAlmostEqual(t["over_crossbar_front_to_shelf_front_clearance_mm"], 30.0)
        self.assertAlmostEqual(t["over_cargo_camera_lens_to_shelf_front_clearance_mm"], 13.0)
        self.assertGreater(t["over_cargo_camera_lens_to_shelf_front_clearance_mm"], 0.0)
        self.assertGreater(t["over_tote_rear_inside_shelf_mm"], 0.0)
        self.assertGreater(t["over_tote_front_to_shelf_back_mm"], 0.0)
        self.assertEqual(t["geometric_lag_limit_mm"], 102.0)
        self.assertEqual(t["geometric_forward_limit_mm"], 110.0)

    def test_final_rack_direction_and_coordinates(self):
        layout = d.rack_layout()
        self.assertEqual(layout["mode_alias_in_A_direction_study"], "center_out")
        self.assertTrue(layout["official_A_parameters_synced"])
        self.assertTrue(layout["mainline_raw_map_synced"])
        racks = {r["id"]: r for r in layout["racks"]}
        self.assertEqual(len(racks), 6)
        for key in ("RACK_A1", "RACK_A2", "RACK_A3"):
            r = racks[key]
            self.assertEqual(r["image_cells_inclusive"]["y0"], 9)
            self.assertEqual(r["image_cells_inclusive"]["y1"], 11)
            self.assertEqual(r["world_rect_m"]["y0"], 5.6)
            self.assertEqual(r["world_rect_m"]["y1"], 6.2)
            self.assertEqual(r["front_side"], "south")
            self.assertAlmostEqual(r["approach_heading_rad"], math.pi / 2)
        for key in ("RACK_B1", "RACK_B2", "RACK_B3"):
            r = racks[key]
            self.assertEqual(r["image_cells_inclusive"]["y0"], 19)
            self.assertEqual(r["image_cells_inclusive"]["y1"], 21)
            self.assertEqual(r["world_rect_m"]["y0"], 3.6)
            self.assertEqual(r["world_rect_m"]["y1"], 4.2)
            self.assertEqual(r["front_side"], "north")
            self.assertAlmostEqual(r["approach_heading_rad"], -math.pi / 2)
        self.assertEqual(racks["RACK_A1"]["world_rect_m"]["x0"], 0.2)
        self.assertEqual(racks["RACK_A2"]["world_rect_m"]["x0"], 4.6)
        self.assertEqual(racks["RACK_A3"]["world_rect_m"]["x0"], 8.2)
        self.assertEqual(racks["RACK_A1"]["world_rect_m"]["x1"], 3.2)
        self.assertEqual(racks["RACK_A2"]["world_rect_m"]["x1"], 6.8)
        self.assertEqual(racks["RACK_A3"]["world_rect_m"]["x1"], 9.8)
        self.assertEqual(sum(r["front_dock_candidates_precheck"] for r in racks.values()), 60)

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
        self.assertEqual(e["overall_length_with_camera_mm"], 672.0)
        self.assertEqual(e["overall_width_mm"], 418.0)
        self.assertLess(e["overall_half_diagonal_mm"], d.RADIUS_M * 1000.0)
        self.assertEqual(d.RADIUS_CELLS, 2)
        c = d.camera_checks()
        for row in c["lower_layer_camera"]:
            self.assertAlmostEqual(row["horizontal_distance_mm"], 270.0)
            self.assertAlmostEqual(row["axis_down_deg"], 3.393, delta=0.01)
            self.assertGreater(row["slant_distance_mm"], 270.0)
        self.assertFalse(c["top_camera_example_L6"]["reads_layer_qr"])
        cargo = c["cargo_camera"]
        self.assertTrue(cargo["code_at_y537_fits_tote_rear_wall"])
        self.assertTrue(cargo["b_cargo_code_fits_y537"])
        self.assertFalse(cargo["fork_obstruction"])
        self.assertAlmostEqual(cargo["max_centered_code_total_height_at_y537_mm"], 74.0)
        self.assertLessEqual(cargo["b_cargo_code_total_side_mm"], 74.0)
        self.assertEqual(cargo["tote_rear_wall_y_bounds_mm"], [500.0, 700.0])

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

    def test_fork_stages_move_simultaneously_and_speed_budget(self):
        args = d.as_handoff()["motion"]["fork_stage_motion"]
        self.assertEqual(args["stage1_relative_stroke_mm"], 390.0)
        self.assertEqual(args["stage2_relative_stroke_mm"], 280.0)
        self.assertEqual(args["extend_duration_s"], 3.0)
        self.assertEqual(args["retract_duration_s"], 3.0)
        self.assertEqual(args["stage1_peak_speed_mm_s"], 195.0)
        self.assertEqual(args["stage2_relative_peak_speed_mm_s"], 140.0)
        self.assertEqual(args["fork_tip_total_peak_speed_mm_s"], 335.0)
        self.assertAlmostEqual(args["fork_total_average_speed_mm_s"], 223.333, delta=0.001)
        self.assertTrue(args["type"].startswith("两级同时"))

    def test_motion_phases_cover_duration(self):
        self.assertEqual(d.PHASES[0][1], 0.0)
        self.assertEqual(d.PHASES[-1][2], d.DURATION_S)
        for a, b in zip(d.PHASES, d.PHASES[1:]):
            self.assertAlmostEqual(a[2], b[1])
        self.assertEqual(int(round(d.DURATION_S * d.FPS)) + 1, 141)


if __name__ == "__main__":
    unittest.main()
