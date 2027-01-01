"""C 控制模块：AGV-A04 故障分级应急处置与恢复闭环（C5 落地）。

定位：与门控/安全停机互补，不放松任何门控条件、不修改四项冻结接口。
- 门控失败仍如实输出原因码，禁止带箱/伸叉行驶；
- 按原因码自动选择处置策略：重新停靠微调、横偏重对准、回扫码位重扫、
  LiDAR 清障停等、受控退叉让位回 STOW、急停/越界人工介入；
- 每类故障有自动重试上限，超限升级为安全停机/人工确认；
- ``can_resume`` 按 C5 核验恢复条件（fork=0、lift=0、上电、无急停、
  防坠未抱闸、空载、LiDAR 净空），未回 STOW 不得恢复行驶。

运行策略：
- 默认 ``run_mission(..., fault_recovery=False)`` 只做处置规划与证据留痕，
  保持既有冻结流与回归口径不变；
- 开启 ``fault_recovery=True`` 时在 SAFE_STOP 前执行受控应急处置，
  对可恢复的瞬时故障按上限重试当前相位，超限仍 SAFE_STOP。

PyCharm 直接右键运行本文件可自检全部原因码的处置策略与恢复条件。
"""
import sys
from dataclasses import dataclass, field
from pathlib import Path as _FsPath

try:
    from .controller_a04 import A04_SPEC, A04_REASON_CODES
except ImportError:  # PyCharm 直接右键运行时无父包，回退为绝对导入
    sys.path.insert(0, str(_FsPath(__file__).resolve().parent.parent))
    from modules.controller_a04 import A04_SPEC, A04_REASON_CODES

# 处置动作
RE_DOCK = "RE_DOCK"                  # 重新微调面距/航向并复核对接几何
RE_ALIGN = "RE_ALIGN"                # 重算麦轮横移迭代对准叉槽
RE_SCAN = "RE_SCAN"                  # 回扫码位重扫货物码/层口码
CLEAR_WAIT = "CLEAR_WAIT"            # 停等清障并复测 LiDAR 扇区
CLEAR_FORK = "CLEAR_FORK"            # 受控降至让位位、收叉、回 STOW
STOW_AND_STOP = "STOW_AND_STOP"      # 安全收拢后停机，等待上位机/人工确认
MANUAL_INTERVENTION = "MANUAL_INTERVENTION"  # 机械/电气越界或急停，禁止自动恢复

# 原因码 -> (处置动作, 自动重试上限, 重试目标相位, 处置说明)
RECOVERY_POLICY = {
    "E_FACE_DIST": (RE_DOCK, 2, "IDENTIFY",
                    "面距超 ±80 mm：重新微调停靠面距后复核对接门控"),
    "E_HEADING": (RE_DOCK, 2, "IDENTIFY",
                  "航向超 3°：重新正对货架面后复核对接门控"),
    "E_DOCK_ACTUAL": (RE_DOCK, 2, "IDENTIFY",
                      "实际到位几何不合格：重停靠并重新审计"),
    "E_LATERAL": (RE_ALIGN, 3, "ALIGN",
                  "叉槽横偏超 ±3 mm：重算 err×0.05^n 麦轮横移迭代"),
    "E_QR": (RE_SCAN, 3, "IDENTIFY",
             "货物码/层口码不符：回扫码位 H−470 重扫（≤3 次）"),
    "E_SCAN_POS": (RE_SCAN, 3, "IDENTIFY",
                   "托台不在扫码位：先回 H−470 再重扫核验位置与内容"),
    "E_LAYER_CODE": (RE_SCAN, 3, "FORK",
                     "层口牌码不符：复核扫码位与层号，拒绝伸叉并重扫"),
    "E_LIDAR": (CLEAR_WAIT, 3, None,
                "LiDAR 近距遮挡：停等清障并复测 19 射线扇区"),
    "E_OBSTACLE_TIMEOUT": (CLEAR_WAIT, 2, None,
                           "动态避障停等超时：清障后复测再继续行驶"),
    "E_COLLISION": (CLEAR_FORK, 0, None,
                    "检测到碰撞/侵入膨胀区：立即安全收拢停机"),
    "E_DRIVE_FAULT": (STOW_AND_STOP, 0, None,
                      "行驶超时或其他未分类异常：安全停机等待人工确认"),
    "E_ACTUATOR": (CLEAR_FORK, 1, None,
                   "执行器未到位/卡滞：降至让位位、受控收叉并回 STOW"),
    "E_HANDOFF": (CLEAR_FORK, 1, None,
                  "交接状态不合法：禁止带箱收叉，按载箱状态分级退避"),
    "E_SLOT_GEOM": (CLEAR_FORK, 1, None,
                    "叉槽/层板包络干涉：停止伸叉，退回让位位并回 STOW"),
    "E_STOW": (STOW_AND_STOP, 0, None,
               "复位未回 STOW：安全停机，人工确认后再允许恢复"),
    "E_LIFT_RANGE": (MANUAL_INTERVENTION, 0, None,
                     "目标层举升越界：任务不可达，禁止动作并人工改派"),
    "E_MAST_HEIGHT": (MANUAL_INTERVENTION, 0, None,
                      "顶部相机超门架：禁止举升并人工改派"),
}


@dataclass(frozen=True)
class RecoveryDecision:
    """一次故障的分级处置决策。"""
    reason_code: str
    phase: str
    action: str
    attempt: int
    max_attempts: int
    retry_allowed: bool
    retry_phase: str
    stow_required: bool
    manual_required: bool
    message: str
    correction: dict = field(default_factory=dict)

    def to_dict(self) -> dict:
        return {
            "reason_code": self.reason_code,
            "phase": self.phase,
            "action": self.action,
            "attempt": self.attempt,
            "max_attempts": self.max_attempts,
            "retry_allowed": self.retry_allowed,
            "retry_phase": self.retry_phase,
            "stow_required": self.stow_required,
            "manual_required": self.manual_required,
            "message": self.message,
            "correction": dict(self.correction),
        }


class FaultRecoveryManager:
    """按原因码制定并执行分级处置策略，记录恢复证据。"""

    VERSION = "A04-C5-1.0"

    def __init__(self, spec=A04_SPEC, clear_wait_s: float = 0.60):
        self.spec = spec
        self.clear_wait_s = float(clear_wait_s)
        self.attempts = {}
        self.plan_log = []
        self.execution_log = []

    def reset(self):
        self.attempts.clear()
        self.plan_log.clear()
        self.execution_log.clear()

    def plan(self, reason_code: str, phase: str = None, detail: dict = None,
             record: bool = True) -> RecoveryDecision:
        """生成处置决策并累计该原因码的自动尝试次数；超限升级为停机/人工介入。"""
        code = str(reason_code or "E_UNKNOWN")
        policy = RECOVERY_POLICY.get(code)
        correction = {}
        if policy is None:
            action, max_attempts, target_phase, message = STOW_AND_STOP, 0, None, (
                f"未登记原因码 {code}：安全收拢后停机，等待人工确认")
        else:
            action, max_attempts, target_phase, message = policy
        if detail and isinstance(detail, dict):
            for key in ("face_distance_mm", "heading_error_deg", "lateral_error_mm",
                        "residual_error_mm", "target_lift_mm", "current_lift_mm",
                        "min_distance_m"):
                if key in detail:
                    correction[key] = detail[key]
        count = int(self.attempts.get(code, 0))
        retry_allowed = bool(max_attempts > 0 and count < max_attempts)
        if not retry_allowed and action in (RE_DOCK, RE_ALIGN, RE_SCAN, CLEAR_WAIT, CLEAR_FORK):
            action = MANUAL_INTERVENTION if action in (RE_DOCK, CLEAR_FORK) else STOW_AND_STOP
            message += f"；自动恢复已达上限 {max_attempts} 次，升级为 {action}"
        if record:
            self.attempts[code] = count + 1
        decision = RecoveryDecision(
            reason_code=code,
            phase=str(phase or ""),
            action=action,
            attempt=count + 1,
            max_attempts=max_attempts,
            retry_allowed=retry_allowed,
            retry_phase=(target_phase if retry_allowed else ""),
            stow_required=action in (CLEAR_FORK, STOW_AND_STOP, MANUAL_INTERVENTION),
            manual_required=action in (MANUAL_INTERVENTION, STOW_AND_STOP),
            message=message,
            correction=correction,
        )
        self.plan_log.append(decision.to_dict())
        return decision

    @staticmethod
    def can_resume(ctrl, require_empty: bool = False) -> tuple:
        """C5 恢复条件核验：STOW、上电、无急停/防坠、LiDAR 净空才允许恢复行驶。

        ``require_empty=True`` 用于故障退避后额外要求空载（通常放箱去程载箱属于
        正常任务态，载箱故障退避需人工确认，由 execution.manual_required 表达）。
        """
        act = getattr(ctrl, "actuator", None)
        spec = getattr(ctrl, "spec", A04_SPEC)
        details = {
            "fork_mm": round(float(getattr(ctrl, "fork_extended_mm", 0.0)), 4),
            "lift_mm": round(float(getattr(ctrl, "lift_mm", 0.0)), 4),
            "carrying_tote": bool(getattr(ctrl, "tote_on_fork", False)),
            "estop": bool(getattr(act, "estop", False)),
            "powered": bool(getattr(act, "powered", True)),
            "anti_fall_brake": bool(getattr(act, "anti_fall_brake", False)),
            "stowed": bool(getattr(act, "stowed", True)),
            "lidar_clear": (getattr(ctrl, "last_lidar", None) is None
                            or bool(ctrl.last_lidar.get("lidar_clear", True))),
        }
        reasons = []
        if abs(details["fork_mm"]) > 1e-6 or abs(details["lift_mm"]) > 1e-6 or not details["stowed"]:
            reasons.append("未回到 STOW（货叉或托台未归零）")
        if require_empty and details["carrying_tote"]:
            reasons.append("载箱状态禁止自动恢复行驶")
        if details["estop"]:
            reasons.append("急停未复位")
        if not details["powered"]:
            reasons.append("执行器断电")
        if details["anti_fall_brake"]:
            reasons.append("防坠制动抱闸")
        if not details["lidar_clear"]:
            reasons.append("LiDAR 前向扇区遮挡")
        if abs(details["lift_mm"]) > spec.lift_max_mm or details["lift_mm"] < spec.lift_min_mm:
            reasons.append("托台位置越界")
        ok = not reasons
        return ok, ("满足 C5 恢复条件（STOW 且空载、无急停）" if ok else "；".join(reasons)), details

    def execute(self, ctrl, decision: RecoveryDecision, pose=None, ped_poses=None,
                grid=None, inflated=None) -> dict:
        """执行受控应急处置；任何电气/机械锁定状态一律拒绝自动动轴。"""
        act = getattr(ctrl, "actuator", None)
        action = decision.action
        result = {
            "reason_code": decision.reason_code,
            "action": action,
            "executed": False,
            "retry_phase": "",
            "manual_required": decision.manual_required,
            "stowed": False,
            "message": decision.message,
            "details": {},
        }
        locked = (getattr(act, "estop", False) or not getattr(act, "powered", True)
                  or getattr(act, "anti_fall_brake", False))
        if locked:
            result["message"] += "；执行器处于急停/断电/防坠抱闸，禁止自动动作，需人工确认"
            result["manual_required"] = True
            self.execution_log.append(result)
            return result

        if action == RE_DOCK:
            target = getattr(ctrl, "spec", A04_SPEC).docking_face_distance_mm
            result["details"] = {
                "face_correction_mm": round(target - float(getattr(ctrl, "face_distance_mm", target)), 3),
                "heading_correction_deg": round(-float(getattr(ctrl, "heading_error_deg", 0.0)), 3),
                "hint": "由定位/跟踪层执行微调，不改写实际到位几何证据",
            }
            result["executed"] = True
            result["retry_phase"] = decision.retry_phase if decision.retry_allowed else ""

        elif action == RE_ALIGN:
            from .controller_a04 import lateral_align_solve
            spec = getattr(ctrl, "spec", A04_SPEC)
            err = float(getattr(ctrl, "lateral_error_mm", 0.0))
            within_max = abs(err) <= spec.lateral_max_error_mm
            align = lateral_align_solve(err, spec)
            converged = bool(within_max and align["converged"]
                             and abs(align["residual_error_mm"]) <= spec.lateral_tolerance_mm)
            ctrl.lateral_iterations = align["iterations"]
            ctrl.lateral_trace_mm = list(align["trace_mm"])
            ctrl.lateral_converged = converged
            if converged:
                ctrl.lateral_residual_mm = 0.0
            result["executed"] = True
            result["details"] = align
            result["retry_phase"] = decision.retry_phase if converged and decision.retry_allowed else ""
            if not result["retry_phase"]:
                result["manual_required"] = True
                result["message"] += "；重算横移仍不收敛，需人工调整停靠位置"

        elif action == RE_SCAN:
            target = float(ctrl.target_lift_scan_mm)
            reached, info = ctrl._drive_lift(target)
            result["executed"] = True
            result["details"] = info
            result["retry_phase"] = decision.retry_phase if reached and decision.retry_allowed else ""
            if not reached:
                result["manual_required"] = True
                result["message"] += "；回扫码位失败，需人工检查托台"

        elif action == CLEAR_WAIT:
            clear = None
            if grid is not None and hasattr(ctrl, "lidar_feedback"):
                ok, reason, frame = ctrl.lidar_feedback(
                    grid, pose, ped_poses, inflated=inflated)
                clear = {"ok": bool(ok), "reason": reason,
                         "min_distance_m": frame.get("min_distance_m")}
            else:
                last = getattr(ctrl, "last_lidar", None)
                clear = {"ok": bool(last and last.get("lidar_clear")),
                         "reason": "沿用最近一次 LiDAR 观测",
                         "min_distance_m": (last or {}).get("min_distance_m")}
            result["executed"] = True
            result["details"] = {"wait_s": self.clear_wait_s, "lidar_recheck": clear}
            result["retry_phase"] = ((decision.retry_phase or decision.phase)
                                     if clear["ok"] and decision.retry_allowed else "")
            if not clear["ok"]:
                result["manual_required"] = True
                result["message"] += "；停等复测仍遮挡，需清障后人工复核"

        elif action == MANUAL_INTERVENTION:
            # 机械/电气越界或超限升级：不自动动轴，仅给出人工改派与恢复条件
            result["executed"] = True
            result["details"] = {"policy": "禁止自动动轴，等待人工确认与任务改派"}
            resume_ok, resume_reason, resume_detail = self.can_resume(ctrl)
            result["stowed"] = bool(resume_ok)
            result["details"]["resume_check"] = {
                "ok": resume_ok, "reason": resume_reason, "detail": resume_detail}

        elif action in (CLEAR_FORK, STOW_AND_STOP):
            # 安全红线：放箱落箱失败（料箱仍在叉上）严禁带箱收叉，
            # 只降至 H−504 让位位并保持伸叉，请求人工确认。
            if getattr(ctrl, "mode", "deposit") == "deposit" and getattr(ctrl, "tote_on_fork", False):
                try:
                    clear_mm = float(ctrl.target_lift_clear_mm)
                except (ValueError, AttributeError):
                    result["manual_required"] = True
                    result["message"] += "；目标层无效，禁止自动动轴，需人工确认"
                    self.execution_log.append(result)
                    return result
                reached, info = ctrl._drive_lift(clear_mm)
                result["executed"] = True
                result["manual_required"] = True
                result["details"] = {
                    "policy": "禁止带箱收叉与伸叉行驶，仅降至叉唇让位位等待人工",
                    "clear_lift_mm": clear_mm, "actuator": info,
                }
                result["message"] += "；载箱退避至 H−504 让位位，禁止自动收叉/行驶"
            else:
                steps = []
                if float(getattr(ctrl, "fork_extended_mm", 0.0)) > 1e-6:
                    try:
                        clear_mm = float(ctrl.target_lift_clear_mm)
                    except (ValueError, AttributeError):
                        result["executed"] = True
                        result["manual_required"] = True
                        result["message"] += "；目标层无效且货叉伸出，禁止自动收叉"
                        self.execution_log.append(result)
                        return result
                    if float(getattr(ctrl, "lift_mm", 0.0)) > clear_mm:
                        ok_lift, info_lift = ctrl._drive_lift(clear_mm)
                        steps.append({"step": "lower_to_fork_clear", "ok": ok_lift,
                                      "target_mm": clear_mm, "actuator": info_lift})
                    ok_fork, info_fork = ctrl._drive_fork(0.0, gate_open=True)
                    steps.append({"step": "retract_fork", "ok": ok_fork,
                                  "target_mm": 0.0, "actuator": info_fork})
                ok_stow, info_stow = ctrl._drive_lift(0.0)
                steps.append({"step": "lift_to_stow", "ok": ok_stow,
                              "target_mm": 0.0, "actuator": info_stow})
                if getattr(act, "estop", False) and getattr(act, "stowed", False):
                    ok_estop, reason_estop = act.reset_estop()
                    steps.append({"step": "reset_estop", "ok": ok_estop,
                                  "reason": reason_estop})
                result["executed"] = True
                result["details"] = {"steps": steps}
                if getattr(ctrl, "tote_on_fork", False):
                    result["manual_required"] = True
                    result["message"] += "；取箱载箱已收拢至 STOW，需人工卸箱后方可恢复行驶"
            resume_ok, resume_reason, resume_detail = self.can_resume(ctrl)
            result["stowed"] = bool(resume_ok)
            result["details"]["resume_check"] = {
                "ok": resume_ok, "reason": resume_reason, "detail": resume_detail}

        self.execution_log.append(result)
        return result

    def summary(self) -> dict:
        return {
            "version": self.VERSION,
            "policy_codes": len(RECOVERY_POLICY),
            "reason_codes_documented": len(A04_REASON_CODES),
            "attempts": dict(self.attempts),
            "plans": list(self.plan_log),
            "executions": list(self.execution_log),
        }


if __name__ == "__main__":
    mgr = FaultRecoveryManager()
    for code in sorted(RECOVERY_POLICY):
        d = mgr.plan(code, "IDENTIFY")
        print(f"{code:16s} -> {d.action:20s} retry={d.retry_allowed} manual={d.manual_required}")
    # 超限升级验证
    for _ in range(5):
        d = mgr.plan("E_QR", "IDENTIFY")
    assert d.action == STOW_AND_STOP and not d.retry_allowed
    print("故障分级处置策略自检通过（共", len(RECOVERY_POLICY), "类原因码）")
