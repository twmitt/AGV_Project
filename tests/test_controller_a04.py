"""AGV-A04 分层放箱/取箱交接控制模块单元测试（C 负责，清单 §0.3/§0.4/C1–C5）。"""
import math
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

from modules.contracts import Pose, Velocity
from modules.controller_a03 import (
    a03_avoidance_config, check_deploy_safety, limit_acceleration,
    mecanum_forward, mecanum_inverse,
)
from modules.controller_a04 import (
    A04_PHASES, A04_RETRIEVE_PHASES, A04_SPEC, A04TaskController, A04Lidar,
    A04StowState, a04_motion_guard, a04_params, check_a04_stow,
    fork_duration_s, handoff_geometry_audit, inflation_audit, layer_height_mm,
    lift_duration_s, lift_to_fork_clear_mm, lift_to_release_mm, lift_to_scan_mm,
)
from modules.contracts import cell_to_pose
from modules.d_a03_planning import GOAL, START, load_world_map
from modules.map_model import map_inflate
from modules.state_machine import State, next_state


class A04GeometryTests(unittest.TestCase):
    def test_stowed_footprint_covered_by_r2(self):
        grid, _ = load_world_map()
        audit = inflation_audit(grid, A04_SPEC, START, GOAL)
        # Rev.2：672×418（后侧Accent −320 至车前地面下视相机 +352），半对角线395.70<400，R=2不变
        self.assertEqual(A04_SPEC.stowed_length_mm, 672.0)
        self.assertEqual(A04_SPEC.extended_length_mm, 1010.0)
        self.assertAlmostEqual(audit["half_diagonal_mm"], 395.70, places=2)
        self.assertLessEqual(audit["half_diagonal_mm"], A04_SPEC.design_radius_m * 1000)
        self.assertTrue(audit["geometry_covered"])
        self.assertTrue(audit["reachable"])
        # 主线终点 B1 前对接位（世界 (14,23)）：R=2 下 A* 27 步
        self.assertEqual(audit["astar_steps"], 27)

    def test_layer_lift_and_handoff_range(self):
        """清单 §0.3 + 叉唇让位：lift_scan=H+20−490，lift_release=lift_scan−20，lift_clear=lift_release−14。"""
        self.assertEqual(layer_height_mm("L1"), 300.0)
        self.assertEqual(layer_height_mm("L6"), 1800.0)
        self.assertEqual(lift_to_scan_mm("L1"), -170.0)
        self.assertEqual(lift_to_scan_mm("L6"), 1330.0)
        self.assertEqual(lift_to_release_mm("L1"), -190.0)
        self.assertEqual(lift_to_release_mm("L6"), 1310.0)
        # 叉唇让位位：落箱位再降 叉唇高 12 + 余量 2 = 14 mm（叉唇顶落到层板顶下 2 mm）
        self.assertEqual(lift_to_fork_clear_mm("L1"), -204.0)
        self.assertEqual(lift_to_fork_clear_mm("L6"), 1296.0)
        # 下限放宽到 −210，覆盖 L1 落箱 −190 与让位 −204（余量 6 mm）
        self.assertEqual(A04_SPEC.lift_min_mm, -210.0)
        self.assertLessEqual(lift_to_fork_clear_mm("L1"), A04_SPEC.lift_min_mm + 10.0)
        geom0 = handoff_geometry_audit(A04_SPEC)
        self.assertEqual(geom0["lip_top_above_shelf_at_release_mm"], 12.0)
        self.assertEqual(geom0["lip_top_above_shelf_at_clear_mm"], -2.0)
        self.assertEqual(geom0["fork_clear_drop_mm"], 14.0)
        self.assertTrue(geom0["lip_clear_ok"])
        # 举升与 B 执行器同一梯形口径：v=0.3305 m/s、a=0.50 m/s² -> 1330 mm = 4.685 s（执行器离散实测 4.75 s）
        self.assertAlmostEqual(lift_duration_s(1330.0), 1.330 / 0.3305 + 0.3305 / 0.50, places=3)
        self.assertAlmostEqual(lift_duration_s(100.0), 2.0 * (0.1 / 0.50) ** 0.5, places=3)
        self.assertEqual(A04_SPEC.lift_accel_mps2, 0.50)
        # Rev.2：梯形曲线 670 mm / 0.335 m/s / 0.335 m/s² = 3.0 s（Motion 4.0–7.0 s）
        self.assertAlmostEqual(A04_SPEC.fork_speed_mps, 0.335, places=6)
        self.assertAlmostEqual(fork_duration_s(), 3.0, places=3)
        self.assertAlmostEqual(fork_duration_s(670.0), 3.0, places=3)
        self.assertAlmostEqual(fork_duration_s(100.0), 2.0 * (0.1 / 0.335) ** 0.5, places=3)
        with self.assertRaises(ValueError):
            lift_to_scan_mm("L9")

    def test_handoff_slot_geometry(self):
        geom = handoff_geometry_audit()
        self.assertEqual(geom["fork_stroke_mm"], 670.0)
        self.assertEqual(geom["stage1_mm"], 390.0)
        self.assertEqual(geom["stage2_mm"], 280.0)
        self.assertEqual(geom["stage1_mm"] + geom["stage2_mm"], geom["fork_stroke_mm"])
        self.assertEqual(geom["single_side_margin_mm"], 3.0)
        self.assertTrue(geom["slot_clear"] and geom["tote_inside_shelf"])
        self.assertEqual(geom["shelf_support_mm"], 126.0)
        self.assertEqual(geom["shelf_support_calc_mm"], 126.0)
        self.assertTrue(geom["support_ok"])
        self.assertEqual(geom["drop_clearance_mm"], 20.0)
        # Rev.2：层深/槽长 500 贯通；叉齿进架 890−500=390、料箱进架 602−500=102
        self.assertEqual(geom["shelf_depth_mm"], 500.0)
        self.assertEqual(geom["slot_length_mm"], 500.0)
        self.assertEqual(geom["slot_length_needed_mm"], 500.0)
        self.assertEqual(geom["fork_penetration_mm"], 390.0)
        self.assertEqual(geom["tote_penetration_mm"], 102.0)
        self.assertEqual(geom["fork_tip_x_mm"], 890.0)
        self.assertEqual(geom["tote_rear_x_mm"], 602.0)
        self.assertTrue(geom["slot_through"])
        self.assertEqual(A04_SPEC.docking_distance_tol_mm, 80.0)
        self.assertEqual(A04_SPEC.docking_heading_tol_deg, 3.0)

    def test_camera_roles_a04(self):
        from modules.controller_a04 import camera_roles
        from modules.sensor_model import a04_camera_roles
        roles = camera_roles()
        # 三相机口径：三个有效读码相机 + top_camera 预留
        self.assertEqual(roles["robot"], "AGV-A04")
        self.assertEqual(roles["reading_camera_count"], 3)
        self.assertEqual(set(roles["reading_cameras"]),
                         {"lower_layer_camera", "inward_cargo_camera",
                          "front_down_camera"})
        self.assertEqual(roles["reserved_cameras"], ["top_camera"])
        self.assertEqual(roles["roles"]["lower_layer_camera"], ["shelf"])
        self.assertEqual(roles["roles"]["inward_cargo_camera"], ["cargo"])
        self.assertEqual(roles["roles"]["front_down_camera"], ["landmark"])
        self.assertEqual(roles["roles"]["top_camera"], [])
        # 与 sensor_model 单一事实源同口径
        self.assertEqual(roles["roles"], a04_camera_roles())
        self.assertTrue(roles["lidar_not_camera"])


class A04ChassisAndGatesTests(unittest.TestCase):
    def test_mecanum_roundtrip_and_accel_limit(self):
        w = mecanum_inverse(0.30, 0.10, 0.40)
        vx, vy, omega = mecanum_forward(w)
        self.assertAlmostEqual(vx, 0.30, places=9)
        self.assertAlmostEqual(vy, 0.10, places=9)
        self.assertAlmostEqual(omega, 0.40, places=9)
        self.assertAlmostEqual(limit_acceleration(0.0, 1.0, A04_SPEC.dt_s), 0.015)

    def test_stow_gate_branches(self):
        self.assertTrue(check_a04_stow(A04StowState())[0])
        self.assertIn("货叉", check_a04_stow(A04StowState(fork_extended_mm=50))[1])
        self.assertIn("托台", check_a04_stow(A04StowState(lift_mm=100))[1])
        self.assertIn("线速度", check_a04_stow(A04StowState(speed_mps=0.8))[1])
        self.assertIn("LiDAR", check_a04_stow(A04StowState(lidar_clear=False))[1])

    def test_lidar_sector_19_rays(self):
        grid, _ = load_world_map()
        lidar = A04Lidar()
        frame = lidar.scan(grid, cell_to_pose(START, A04_SPEC.resolution_m),
                           inflated=map_inflate(grid, 2))
        self.assertEqual(frame["ray_count"], 19)
        self.assertEqual(frame["fov_deg"], 180.0)
        ok, _, _ = lidar.clearance_gate(frame)
        self.assertIsInstance(ok, bool)

    def test_motion_guard(self):
        _, ok, _ = a04_motion_guard(0.0, 2.0, 0.05, lift_mm=1330.0, fork_mm=670.0)
        self.assertTrue(ok)
        _, ok2, reason = a04_motion_guard(0.0, 2.0, 0.05, lift_mm=2000.0)
        self.assertFalse(ok2)
        self.assertIn("越界", reason)
        _, ok3, reason3 = a04_motion_guard(0.0, 2.0, 0.05, fork_mm=680.0)
        self.assertFalse(ok3)
        self.assertIn("货叉行程越界", reason3)

    def test_deploy_safety_compatibility(self):
        pose = Pose(7.5, 1.1, 0.0)
        self.assertTrue(check_deploy_safety(pose, Velocity(0.0, 0.0), [])[0])
        self.assertFalse(check_deploy_safety(pose, Velocity(0.1, 0.0), [])[0])
        self.assertIsInstance(a03_avoidance_config(), object)


class A04TaskControllerTests(unittest.TestCase):
    def _controller(self, lateral_error_mm=0.0, **kwargs):
        grid, _ = load_world_map()
        kwargs.setdefault("layer", "L6")
        kwargs.setdefault("expected_qr", "AGV-BIN-001")
        ctrl = A04TaskController(lateral_error_mm=lateral_error_mm, **kwargs)
        ctrl.lidar_feedback(grid, cell_to_pose(START, A04_SPEC.resolution_m),
                            inflated=map_inflate(grid, 2))
        return ctrl

    def test_deposit_seven_phase_handoff(self):
        """清单 §0.4 放箱闭环：降 20 落箱、空叉收叉、料箱留在层板。"""
        ctrl = self._controller(lateral_error_mm=42.0)
        ev = {}
        for phase in A04_PHASES:
            ok, _, detail = ctrl.step(phase)
            ev[phase] = detail
            self.assertTrue(ok, f"{phase} 门控拒绝")
        audit = ctrl.audit()
        self.assertTrue(audit["all_gates_pass"])
        self.assertEqual(audit["target_lift_scan_mm"], 1330.0)
        self.assertEqual(audit["target_lift_release_mm"], 1310.0)
        self.assertEqual(audit["target_lift_clear_mm"], 1296.0)
        self.assertEqual(audit["fork_stroke_mm"], 670.0)
        self.assertEqual(audit["stage1_mm"], 390.0)
        self.assertEqual(audit["stage2_mm"], 280.0)
        self.assertEqual(audit["lateral_residual_mm"], 0.0)
        self.assertTrue(audit["handoff"]["tote_on_shelf"])
        self.assertFalse(audit["handoff"]["tote_on_fork"])
        self.assertEqual(audit["handoff"]["drop_clearance_mm"], 20.0)
        self.assertTrue(audit["geometry"]["radius_covers_body"])
        # 放箱同样先停在扫码位，IDENIFY 记录位置校验
        self.assertEqual(ev["RAISE"]["target_lift_mm"], 1330.0)
        self.assertEqual(ev["RAISE"]["lift_kind"], "scan")
        self.assertTrue(ev["IDENTIFY"]["position_checked"])
        self.assertTrue(ev["IDENTIFY"]["scan_position_checked"])
        self.assertEqual(ev["IDENTIFY"]["current_lift_mm"], 1330.0)
        self.assertEqual(ev["FORK"]["fork_lift_mm"], 1330.0)
        self.assertEqual(ev["FORK"]["approach_lower_mm"], 0.0)
        self.assertEqual(ev["FORK"]["fork_lift_kind"], "scan")
        # 两级货叉 390+280=670，FORK/RETRACT timeline detail 均记录 stage1/stage2
        self.assertEqual(ev["FORK"]["stroke_mm"], 670.0)
        self.assertEqual(ev["FORK"]["stage1_mm"], 390.0)
        self.assertEqual(ev["FORK"]["stage2_mm"], 280.0)
        self.assertEqual(ev["FORK"]["duration_s"], 3.0)
        self.assertEqual(ev["RETRACT"]["stroke_mm"], 670.0)
        self.assertEqual(ev["RETRACT"]["stage1_mm"], 390.0)
        self.assertEqual(ev["RETRACT"]["stage2_mm"], 280.0)
        self.assertEqual(ev["RETRACT"]["duration_s"], 3.0)
        # 叉唇让位：LOWER 落箱位叉唇顶 H+12；RETRACT 先降 14 mm 到 H−504，叉唇顶 H−2 再收叉
        self.assertEqual(ev["LOWER"]["lip_top_above_shelf_mm"], 12.0)
        self.assertEqual(ev["RETRACT"]["lift_before_retract_mm"], 1310.0)
        self.assertEqual(ev["RETRACT"]["retract_lift_mm"], 1296.0)
        self.assertEqual(ev["RETRACT"]["lip_top_above_shelf_mm"], -2.0)

    def test_retrieve_seven_phase_reverse(self):
        """取箱逆过程：扫码位 H−470 校验 → 降 34 mm 到叉唇让位位 H−504 伸叉 → 升 34 mm（14 让位 + 20 托起）→ 载箱收叉 → 复位。"""
        ctrl = self._controller(mode="retrieve", lateral_error_mm=20.0)
        ev = {}
        for phase in A04_RETRIEVE_PHASES:
            ok, _, detail = ctrl.step(phase)
            ev[phase] = detail
            self.assertTrue(ok, f"{phase} 取箱门控拒绝")
        audit = ctrl.audit()
        self.assertTrue(audit["all_gates_pass"])
        self.assertTrue(audit["handoff"]["tote_on_fork"])
        self.assertFalse(audit["handoff"]["tote_on_shelf"])
        # 取箱 RAISE 停扫码位 H−470（不是落箱位 H−490），位置校验可做
        self.assertEqual(ev["RAISE"]["target_lift_mm"], 1330.0)
        self.assertEqual(ev["RAISE"]["lift_kind"], "scan")
        self.assertEqual(ev["IDENTIFY"]["current_lift_mm"], 1330.0)
        self.assertTrue(ev["IDENTIFY"]["position_checked"])
        self.assertTrue(ev["IDENTIFY"]["scan_position_checked"])
        self.assertTrue(audit["position_checked"])
        self.assertTrue(audit["scan_position_checked"])
        # 伸叉前先降 34 mm 到叉唇让位位 H−504（叉唇顶 H−2），PICKUP 再升 34 mm 回 H−470 托起
        self.assertEqual(ev["FORK"]["lift_before_fork_mm"], 1330.0)
        self.assertEqual(ev["FORK"]["fork_lift_mm"], 1296.0)
        self.assertEqual(ev["FORK"]["approach_lower_mm"], 34.0)
        self.assertEqual(ev["FORK"]["fork_lift_kind"], "slot_clear_insert")
        self.assertEqual(ev["FORK"]["lip_top_above_shelf_mm"], -2.0)
        self.assertEqual(ev["PICKUP"]["lift_before_mm"], 1296.0)
        self.assertEqual(ev["PICKUP"]["lift_mm"], 1330.0)
        self.assertEqual(ev["PICKUP"]["actual_rise_mm"], 34.0)
        self.assertEqual(ev["PICKUP"]["tote_pickup_lift_mm"], 20.0)
        self.assertEqual(ev["FORK"]["stroke_mm"], 670.0)
        self.assertEqual(ev["FORK"]["stage1_mm"], 390.0)
        self.assertEqual(ev["FORK"]["stage2_mm"], 280.0)
        self.assertEqual(ev["RETRACT"]["stage1_mm"], 390.0)
        self.assertEqual(ev["RETRACT"]["stage2_mm"], 280.0)

    def test_identify_requires_scan_position(self):
        """未到扫码位 H−470 时 IDENTIFY 不能做位置校验，报 E_SCAN_POS。"""
        ctrl = self._controller(lateral_error_mm=0.0)
        ok, reason, detail = ctrl.step("IDENTIFY")
        self.assertFalse(ok)
        self.assertEqual(ctrl.reason_code, "E_SCAN_POS")
        self.assertFalse(detail["scan_position_checked"])
        self.assertFalse(detail["position_checked"])
        self.assertIn("扫码位", reason)

    def test_c3_docking_gate_reasons(self):
        _, _, detail = self._controller(face_distance_mm=650.0).docking_gate()
        self.assertEqual(detail["reason_code"], "E_FACE_DIST")
        _, _, detail = self._controller(heading_error_deg=8.0).docking_gate()
        self.assertEqual(detail["reason_code"], "E_HEADING")
        _, _, detail = self._controller(layer="L1").docking_gate()
        self.assertTrue(detail["ok"])

    def test_c3_docking_heading_tolerance_3deg(self):
        """航向门控与 D 侧 heading_tol_deg=3.0 对齐：±3° 放行，超出拒绝。"""
        for heading in (-3.0, 0.0, 3.0):
            self.assertTrue(self._controller(heading_error_deg=heading).docking_gate()[0], heading)
        for heading in (-3.01, 3.01):
            _, _, detail = self._controller(heading_error_deg=heading).docking_gate()
            self.assertFalse(detail["ok"], heading)
            self.assertEqual(detail["reason_code"], "E_HEADING")

    def test_c3_docking_face_tolerance_80mm(self):
        """面距容差与 D 侧 dock_face_tol_m=0.08 对齐：500±80 mm 放行，超出拒绝。"""
        for face in (420.0, 500.0, 580.0):
            self.assertTrue(self._controller(face_distance_mm=face).docking_gate()[0], face)
        for face in (419.9, 580.1):
            _, _, detail = self._controller(face_distance_mm=face).docking_gate()
            self.assertFalse(detail["ok"], face)
            self.assertEqual(detail["reason_code"], "E_FACE_DIST")

    def test_lateral_align_rejects_large_error(self):
        ctrl = self._controller(lateral_error_mm=120.0)
        self.assertTrue(ctrl.step("RAISE")[0])
        ok, reason, _ = ctrl.step("ALIGN")
        self.assertFalse(ok)
        self.assertIn("禁止伸叉", reason)
        self.assertIn("±100 mm", reason)
        self.assertEqual(ctrl.reason_code, "E_LATERAL")

    def test_lateral_align_iterates_err_times_0_05(self):
        """允许 ≤100 mm：err × 0.05^n 迭代到 ≤3 mm 或步数上限。"""
        from modules.controller_a04 import lateral_align_solve
        sol = lateral_align_solve(100.0)
        self.assertEqual(sol["iterations"], 2)
        self.assertEqual(sol["trace_mm"], [100.0, 5.0, 0.25])
        self.assertTrue(sol["converged"] and sol["within_max_error"])
        self.assertEqual(sol["max_iterations"], A04_SPEC.lateral_max_iterations)
        # 42 mm：一步 2.1 mm ≤3 mm
        ctrl = self._controller(lateral_error_mm=42.0)
        self.assertTrue(ctrl.step("RAISE")[0])
        ok, _, detail = ctrl.step("ALIGN")
        self.assertTrue(ok)
        self.assertEqual(detail["iterations"], 1)
        self.assertEqual(detail["initial_error_mm"], 42.0)
        self.assertEqual(detail["trace_mm"], [42.0, 2.1])
        self.assertEqual(detail["residual_error_mm"], 0.0)
        self.assertEqual(ctrl.lateral_residual_mm, 0.0)
        # 100 mm 边界允许，迭代 2 步后残差归零
        ctrl = self._controller(lateral_error_mm=-100.0)
        self.assertTrue(ctrl.step("RAISE")[0])
        ok, _, detail = ctrl.step("ALIGN")
        self.assertTrue(ok)
        self.assertEqual(detail["iterations"], 2)
        self.assertEqual(ctrl.lateral_residual_mm, 0.0)
        # 步数上限保护：带符号负偏差同样收敛
        sol = lateral_align_solve(-95.0)
        self.assertEqual(sol["residual_error_mm"], -0.2375)
        self.assertEqual(sol["iterations"], 2)

    def test_fork_rejects_when_lidar_blocked(self):
        ctrl = self._controller()
        ctrl.step("RAISE")
        ctrl.step("IDENTIFY")
        ctrl.step("ALIGN")
        ctrl.last_lidar["lidar_clear"] = False
        ok, _, _ = ctrl.step("FORK")
        self.assertFalse(ok)
        self.assertEqual(ctrl.fork_extended_mm, 0.0)
        self.assertEqual(ctrl.reason_code, "E_LIDAR")

    def test_c5_no_carrying_retract_and_stow_reset(self):
        """C5：落箱未完成时禁止收叉；复位未回 STOW 时禁止恢复行驶。"""
        ctrl = self._controller()
        for phase in A04_PHASES[:4]:  # RAISE..FORK
            self.assertTrue(ctrl.step(phase)[0])
        ok, _, _ = ctrl.step("RETRACT")
        self.assertFalse(ok)
        self.assertEqual(ctrl.reason_code, "E_HANDOFF")
        self.assertTrue(ctrl.step("LOWER")[0])
        self.assertTrue(ctrl.step("RETRACT")[0])
        ctrl.lift_mm = 500.0  # 模拟卡滞未复位
        ok, _, _ = ctrl.step("RESET")
        self.assertTrue(ok)  # RESET 强制回行驶位后核验
        self.assertEqual(ctrl.lift_mm, 0.0)
        self.assertTrue(ctrl.stow_checker(0.0, 0.0)[0])


class A04StateMachineTests(unittest.TestCase):
    def test_frozen_flow_unchanged(self):
        flow = [State.START, State.PLAN, State.DRIVE, State.IDENTIFY,
                State.DROP, State.DONE]
        events = [{}, {"path_found": True}, {"arrived": True},
                  {"qr_success": True}, {}]
        for st, ev in zip(flow, events):
            self.assertEqual(next_state(st, **ev), flow[flow.index(st) + 1])

    def test_a04_deposit_and_retrieve_flow(self):
        deposit = [State.START, State.PLAN, State.DRIVE, State.RAISE, State.IDENTIFY,
                   State.ALIGN, State.FORK, State.LOWER, State.RETRACT,
                   State.RESET, State.DONE]
        events = [{}, {"path_found": True},
                  {"arrived": True, "a04_enabled": True},
                  {"a04_step_ok": True, "a04_enabled": True},
                  {"qr_success": True, "a04_enabled": True},
                  {"a04_step_ok": True, "a04_enabled": True},
                  {"a04_step_ok": True, "a04_enabled": True},
                  {"a04_step_ok": True, "a04_enabled": True},
                  {"a04_step_ok": True, "a04_enabled": True},
                  {"a04_step_ok": True, "a04_enabled": True}]
        for st, ev in zip(deposit, events):
            self.assertEqual(next_state(st, **ev), deposit[deposit.index(st) + 1])
        self.assertEqual(next_state(State.FORK, a04_enabled=True,
                                    a04_step_ok=True, a04_mode="retrieve"),
                         State.PICKUP)
        self.assertEqual(next_state(State.PICKUP, a04_enabled=True,
                                    a04_step_ok=True), State.RETRACT)
        for st in (State.FORK, State.LOWER, State.PICKUP, State.RETRACT, State.RESET):
            self.assertEqual(next_state(st, a04_enabled=True,
                                        a04_step_ok=False), State.SAFE_STOP)
        self.assertEqual(next_state(State.IDENTIFY, a04_enabled=True,
                                    qr_success=False, retries=3), State.SAFE_STOP)


class A04MissionTests(unittest.TestCase):
    def test_end_to_end_deposit_mission(self):
        from modules.controller_a04_mission import run_a04_mission
        result, _ = run_a04_mission(draw=False)
        self.assertEqual(result["state"], "DONE")
        self.assertEqual(result["avoidance"]["stats"]["total_collisions"], 0)
        self.assertTrue(result["cargo_stow_check"]["ok"])
        self.assertTrue(result["lidar_check"]["lidar_clear"])
        exec_audit = result["a04_execution"]
        self.assertTrue(exec_audit["all_gates_pass"])
        self.assertEqual(len(exec_audit["timeline"]), 7)
        self.assertTrue(exec_audit["handoff"]["tote_on_shelf"])
        self.assertFalse(exec_audit["handoff"]["tote_on_fork"])
        self.assertGreater(result["avoidance"]["stats"]["replan_count"], 0)
        # Rev.2 几何随端到端证据落盘
        self.assertEqual(exec_audit["fork_stroke_mm"], 670.0)
        geom = exec_audit["handoff"]["geometry"]
        self.assertEqual(geom["shelf_depth_mm"], 500.0)
        self.assertEqual(geom["slot_length_mm"], 500.0)
        self.assertEqual(geom["fork_penetration_mm"], 390.0)
        self.assertEqual(geom["tote_penetration_mm"], 102.0)
        self.assertEqual(geom["fork_tip_x_mm"], 890.0)

    def test_end_to_end_retrieve_mission(self):
        from modules.controller_a04_mission import run_a04_mission
        result, _ = run_a04_mission(draw=False, mode="retrieve")
        self.assertEqual(result["state"], "DONE")
        exec_audit = result["a04_execution"]
        self.assertTrue(exec_audit["all_gates_pass"])
        self.assertTrue(exec_audit["handoff"]["tote_on_fork"])
        self.assertFalse(exec_audit["handoff"]["tote_on_shelf"])
        self.assertEqual(len(exec_audit["timeline"]), 7)
        self.assertTrue(exec_audit["position_checked"])
        self.assertTrue(exec_audit["scan_position_checked"])
        ev = {t["phase"]: t["detail"] for t in exec_audit["timeline"]}
        self.assertEqual(ev["RAISE"]["target_lift_mm"], 1330.0)
        self.assertEqual(ev["IDENTIFY"]["current_lift_mm"], 1330.0)
        self.assertEqual(ev["FORK"]["fork_lift_mm"], 1296.0)
        self.assertEqual(ev["FORK"]["approach_lower_mm"], 34.0)
        self.assertEqual(ev["FORK"]["stage1_mm"], 390.0)
        self.assertEqual(ev["FORK"]["stage2_mm"], 280.0)
        self.assertEqual(ev["PICKUP"]["lift_mm"], 1330.0)
        self.assertEqual(ev["PICKUP"]["actual_rise_mm"], 34.0)

    def test_wrong_qr_triggers_safe_stop(self):
        from modules.simulation import run_mission
        grid, _ = load_world_map()
        params = a04_params(A04_SPEC)
        ctrl = A04TaskController(layer="L6", expected_qr="AGV-BIN-001")
        result = run_mission(grid, START, GOAL,
                             str(ROOT / "data" / "qr_base.png"),
                             params, goal_theta_rad=0.0,
                             expected_payload="AGV-BIN-999",
                             a04_enabled=True, a04_controller=ctrl)
        self.assertEqual(result["state"], "SAFE_STOP")

    def test_c3_face_distance_failure_safe_stop(self):
        from modules.controller_a04_mission import run_a04_mission
        result, _ = run_a04_mission(draw=False, face_distance_mm=650.0)
        self.assertEqual(result["state"], "SAFE_STOP")
        self.assertEqual(result["a04_check"]["reason_code"], "E_FACE_DIST")

    def test_mission_optional_docking_auditor(self):
        """独立入口默认名义门控；传入 D 侧 auditor 后按实际到位几何审计并写入证据。"""
        from modules.controller_a04_mission import run_a04_mission

        default_result, _ = run_a04_mission(draw=False, out_dir=_temp_out_dir(self))
        self.assertIn("nominal", default_result["a04_mission"]["docking_source"])
        self.assertEqual(default_result["a04_execution"]["docking"]["docking_source"], "nominal")

        calls = []

        def ok_auditor(pose):
            calls.append(pose)
            return {"ok": True, "reason": "actual_docking_ok", "reason_code": None,
                    "face_distance_mm": 500.0, "heading_error_deg": 0.0,
                    "lateral_error_mm": 0.0}

        result, _ = run_a04_mission(draw=False, out_dir=_temp_out_dir(self),
                                    docking_auditor=ok_auditor)
        self.assertEqual(result["state"], "DONE")
        self.assertTrue(calls, "注入的 auditor 未被调用")
        self.assertIn("actual_pose", result["a04_mission"]["docking_source"])
        self.assertEqual(result["a04_execution"]["docking"]["docking_source"], "actual_pose")

        def reject_auditor(pose):
            return {"ok": False, "reason": "dock_face_distance_out_of_range",
                    "reason_code": "E_FACE_DIST", "face_distance_mm": 610.0,
                    "heading_error_deg": 0.0, "lateral_error_mm": 0.0}

        rejected, _ = run_a04_mission(draw=False, out_dir=_temp_out_dir(self),
                                      docking_auditor=reject_auditor)
        self.assertEqual(rejected["state"], "SAFE_STOP")
        self.assertEqual(rejected["a04_check"]["reason_code"], "E_FACE_DIST")

    def test_dashboard_uses_a04_goal_heading(self):
        """综合仪表盘应按 A04 对接航向（−π/2）判航向误差，而非默认 0°。"""
        from modules.controller_a04_mission import run_a04_mission
        from modules.controller_visualization import _a04_defaults, render_dashboard

        result, _ = run_a04_mission(draw=False, out_dir=_temp_out_dir(self))
        grid, inflated, params, start, goal = _a04_defaults()
        dash = render_dashboard(result, Path(_temp_out_dir(self)) / "dashboard.png",
                                grid, inflated, params, start, goal)
        self.assertLessEqual(dash["heading_error_deg"], 5.0)
        self.assertLessEqual(dash["position_error_m"], 0.10)
        self.assertEqual(dash["collisions"], 0)
        self.assertTrue(dash["pass"])


if __name__ == "__main__":
    unittest.main()
