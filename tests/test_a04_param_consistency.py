"""A04 Rev.2 参数一致性：A / B / C / D 四处参数源逐项比对，防止单侧漂移。

参数分散在：
- A：``A_Cainiao_AGV/parameters_tote.json``（结构与机构基准）
- B：``data/b_sensor_spec.json`` 的 ``a04.actuator``（执行器限幅/限位）
- C：``modules/controller_a04.py`` 的 ``A04Structure``（控制门控与时长）
- D：``modules/d_a04_docking.py`` 的 ``A04_SPEC``（对接格枚举与到位几何）
本测试只读比对，不修改任何参数源。
"""
import json
import unittest
from pathlib import Path

from modules.controller_a04 import (
    A04_SPEC as C, lift_to_fork_clear_mm, lift_to_release_mm, lift_to_scan_mm,
)
from modules.d_a04_docking import A04_SPEC as D

ROOT = Path(__file__).resolve().parents[1]


class A04ParamConsistencyTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.a = json.loads(
            (ROOT / "A_Cainiao_AGV" / "parameters_tote.json").read_text(encoding="utf-8-sig"))
        cls.b = json.loads(
            (ROOT / "data" / "b_sensor_spec.json").read_text(encoding="utf-8-sig"))["a04"]

    def test_a_structure_matches_c(self):
        a, s = self.a, C
        # 货叉两级行程与叉齿断面
        self.assertEqual(a["fork"]["total_stroke_mm"], s.fork_stroke_mm)
        self.assertEqual(a["fork"]["stages_mm"], [s.fork_stage1_mm, s.fork_stage2_mm])
        self.assertEqual(a["fork"]["tine_width_mm"], s.fork_tooth_width_mm)
        self.assertEqual(a["fork"]["tine_z_mm"], [
            s.fork_tooth_z_mm - s.fork_tooth_width_mm / 2.0,
            s.fork_tooth_z_mm + s.fork_tooth_width_mm / 2.0,
        ])
        # 层板、叉槽与对接面
        shelf = a["shelf"]
        self.assertEqual(shelf["front_face_x_mm"], s.docking_face_distance_mm)
        self.assertEqual(shelf["depth_mm"], s.shelf_depth_mm)
        self.assertEqual(shelf["slot_length_mm"], s.slot_length_mm)
        self.assertEqual(shelf["slot_width_mm"], s.slot_width_mm)
        self.assertEqual(sorted(shelf["slot_center_z_mm"]),
                         [-s.slot_center_z_mm, s.slot_center_z_mm])
        self.assertEqual(shelf["layer_heights_mm"], [
            s.layer_height_mm * i for i in range(1, len(s.layers) + 1)])
        self.assertEqual(a["shelf_interface_checks"]["tote_support_width_mm"],
                         s.shelf_support_mm)
        # 进深换算：叉尖 890 = 前立面 500 + 叉齿进架 390；料箱后壁 602 = 500 + 102
        self.assertEqual(s.docking_face_distance_mm + s.fork_penetration_mm, 890.0)
        self.assertEqual(s.docking_face_distance_mm + s.tote_penetration_mm, 602.0)
        # 举升行程与逐层目标
        self.assertEqual([a["lift"]["min_mm"], a["lift"]["max_mm"]],
                         [s.lift_min_mm, s.lift_max_mm])
        for layer in s.layers:
            self.assertEqual(a["lift"]["raise_targets_mm"][layer], lift_to_scan_mm(layer))
            self.assertEqual(a["lift"]["lower_targets_mm"][layer], lift_to_release_mm(layer))
            self.assertEqual(a["lift"]["clear_targets_mm"][layer], lift_to_fork_clear_mm(layer))
        # 叉唇竖向几何：叉唇顶 502 − 叉齿顶 490 = 唇高 12；让位再降 唇高 + 余量 = 14
        self.assertEqual(a["fork"]["tine_y_mm"], [s.tote_bottom_initial_mm - s.fork_tine_thickness_mm,
                                                   s.tote_bottom_initial_mm])
        self.assertEqual(a["fork"]["lip_y_mm"], [s.tote_bottom_initial_mm, 502.0])
        self.assertEqual(a["fork"]["lip_y_mm"][1] - a["fork"]["tine_y_mm"][1], s.fork_lip_height_mm)
        self.assertEqual(a["lift"]["fork_clear_drop_mm"],
                         s.fork_lip_height_mm + s.fork_lip_clear_margin_mm)
        self.assertEqual(a["shelf_interface_checks"]["lip_top_above_shelf_at_release_mm"], 12.0)
        self.assertEqual(a["shelf_interface_checks"]["lip_top_above_shelf_at_clear_mm"], -2.0)
        # 面距容差、收拢包络、膨胀半径
        self.assertEqual(a["docking_tolerance_mm"], s.docking_distance_tol_mm)
        self.assertEqual(a["maps_and_radius"]["envelope_with_ground_camera_mm"],
                         [s.stowed_length_mm, s.stowed_width_mm, s.mast_height_mm])
        self.assertEqual(a["maps_and_radius"]["radius_cells"], s.inflation_radius_cells)
        self.assertEqual(a["maps_and_radius"]["resolution_m"], s.resolution_m)

    def test_b_actuator_matches_c(self):
        b, s = self.b["actuator"], C
        self.assertEqual(b["fork"]["travel_mm"], [0.0, s.fork_stroke_mm])
        self.assertEqual(b["fork"]["max_speed_mps"], s.fork_speed_mps)
        self.assertEqual(b["fork"]["max_accel_mps2"], s.fork_accel_mps2)
        self.assertEqual(b["fork"]["limit_switch_extended_mm"], s.fork_stroke_mm)
        self.assertEqual(b["lift"]["travel_mm"], [s.lift_min_mm, s.lift_max_mm])
        self.assertEqual(b["lift"]["max_speed_mps"], s.lift_speed_mps)
        self.assertEqual(b["lift"]["max_accel_mps2"], s.lift_accel_mps2)

    def test_d_docking_matches_c(self):
        d, s = D, C
        self.assertEqual(d["fork_max_mm"], s.fork_stroke_mm)
        self.assertEqual(d["fork_stage1_mm"], s.fork_stage1_mm)
        self.assertEqual(d["fork_stage2_mm"], s.fork_stage2_mm)
        self.assertEqual(d["slot_length_min_mm"], s.slot_length_mm)
        self.assertEqual(d["shelf_depth_m"], s.shelf_depth_mm / 1000.0)
        self.assertEqual(d["dock_face_m"], s.docking_face_distance_mm / 1000.0)
        self.assertEqual(d["dock_face_tol_m"], s.docking_distance_tol_mm / 1000.0)
        self.assertEqual(d["heading_tol_deg"], s.docking_heading_tol_deg)
        self.assertEqual(d["lift_min_mm"], s.lift_min_mm)
        self.assertEqual(d["lift_max_mm"], s.lift_max_mm)
        self.assertEqual(d["drop_clearance_mm"], s.drop_clearance_mm)
        self.assertEqual(d["tine_width_mm"], s.fork_tooth_width_mm)
        self.assertEqual(d["slot_width_mm"], s.slot_width_mm)
        self.assertEqual(d["fork_lip_height_mm"], s.fork_lip_height_mm)
        self.assertEqual(d["fork_lip_clear_margin_mm"], s.fork_lip_clear_margin_mm)


if __name__ == "__main__":
    unittest.main()
