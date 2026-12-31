"""B 负责执行器速度限制，以及 AGV-A04 升降/伸缩执行器的行程限幅、限位与安全状态输出。

- 轮式底盘接口 ``limit_velocity`` / ``velocity_to_wheels`` / ``wheels_to_velocity``
  保持 D2/D4 冻结口径不变；
- AGV-A04 执行器按《A04 货架分层存取_分工改动清单》B5 落地：
  ``Lift_Y`` 双向行程 −210..+1340 mm、``Fork_X`` 0..670 mm（两级 390+280 同步伸缩，
  A Rev.2）的速度/加速度限幅、上下限位与伸缩限位、防坠制动与急停状态输出；
  参数统一读取 ``data/b_sensor_spec.json:a04.actuator``。

单位约定：位置 mm，速度 m/s，加速度 m/s²，控制周期 s。
"""
import copy
import json
import math
from functools import lru_cache
from pathlib import Path

from .contracts import Velocity

_SPEC_PATH = Path(__file__).resolve().parent.parent / "data" / "b_sensor_spec.json"

# 文件缺失时的内置基准（与 data/b_sensor_spec.json:a04.actuator 一致）
_FALLBACK_A04_ACTUATOR = {
    "lift": {
        "doc_travel_mm": [-210.0, 1340.0],
        "travel_mm": [-210.0, 1340.0],
        "max_speed_mps": 0.3305,
        "max_accel_mps2": 0.5,
        "limit_switch_lower_mm": -210.0,
        "limit_switch_upper_mm": 1340.0,
        "switch_tolerance_mm": 2.0,
    },
    "fork": {
        "doc_travel_mm": [0.0, 670.0],
        "travel_mm": [0.0, 670.0],
        "max_speed_mps": 0.335,
        "max_accel_mps2": 0.335,
        "limit_switch_retracted_mm": 0.0,
        "limit_switch_extended_mm": 670.0,
        "switch_tolerance_mm": 2.0,
        "stages_mm": [390.0, 280.0],
    },
    "anti_fall_brake": {"engaged_by_default": True, "engaged_when": ["estop", "power_off"]},
    "estop": {"recover_requires": "stowed"},
}


def limit_velocity(command: Velocity, max_v: float, max_omega: float) -> Velocity:
    if max_v <= 0 or max_omega <= 0:
        raise ValueError("速度上限必须为正")
    return Velocity(max(-max_v, min(max_v, command.v_mps)),
                    max(-max_omega, min(max_omega, command.omega_radps)))


def velocity_to_wheels(command: Velocity, wheel_base_m: float) -> tuple[float, float]:
    """B 的差速关系，返回左、右轮线速度，单位 m/s。"""
    if wheel_base_m <= 0:
        raise ValueError("轮距必须为正")
    half_turn = command.omega_radps * wheel_base_m / 2
    return command.v_mps - half_turn, command.v_mps + half_turn


def wheels_to_velocity(left_mps: float, right_mps: float, wheel_base_m: float) -> Velocity:
    if wheel_base_m <= 0:
        raise ValueError("轮距必须为正")
    return Velocity((right_mps + left_mps) / 2, (right_mps - left_mps) / wheel_base_m)


# ---------------------------------------------------------------------------
# AGV-A04 升降/伸缩执行器（B5）
# ---------------------------------------------------------------------------
def load_a04_actuator_spec(spec_file=None) -> dict:
    """读取 ``data/b_sensor_spec.json:a04.actuator``；文件或字段缺失时回退内置基准。"""
    path = Path(spec_file) if spec_file else _SPEC_PATH
    try:
        data = json.loads(path.read_text(encoding="utf-8-sig"))
        return copy.deepcopy(data["a04"]["actuator"])
    except (OSError, KeyError, ValueError, TypeError):
        return copy.deepcopy(_FALLBACK_A04_ACTUATOR)


@lru_cache(maxsize=1)
def a04_actuator_spec() -> dict:
    """缓存版 B5 执行器参数（避免每步重复读盘）。"""
    return load_a04_actuator_spec()


def _clamp(value, low, high):
    return max(low, min(high, value))


def _move_axis(position_mm, velocity_mps, target_mm, dt_s, low_mm, high_mm,
               max_speed_mps, max_accel_mps2):
    """单轴梯形速度限幅 + 位置限幅，返回 (新位置, 新速度, 说明字典)。

    - 目标超出机械行程时先钳位到 [low, high]，并标记 ``clamped``；
    - 加速度限制 ``|Δv| <= a·dt``，接近目标时按 ``sqrt(2a|e|)`` 制动曲线减速；
    - 接近目标一个步长内直接落到目标并停止，避免过冲。
    """
    clamped_target = _clamp(float(target_mm), low_mm, high_mm)
    clamped = abs(clamped_target - float(target_mm)) > 1e-9
    err = clamped_target - position_mm
    accel = max_accel_mps2 * dt_s
    if abs(err) <= 1e-9:
        # 已到位：按加速度上限制动到零，不再产生位移
        if velocity_mps == 0.0:
            return position_mm, 0.0, {"clamped": clamped, "target_mm": clamped_target,
                                      "accel_mps2": 0.0, "limit_hit": None}
        new_speed = max(0.0, abs(velocity_mps) - accel)
        new_vel = math.copysign(new_speed, velocity_mps) if new_speed > 1e-12 else 0.0
        accel_applied = (new_vel - velocity_mps) / dt_s
        return position_mm, new_vel, {"clamped": clamped, "target_mm": clamped_target,
                                      "accel_mps2": accel_applied, "limit_hit": None}

    direction = 1.0 if err > 0 else -1.0
    # 制动曲线限制接近目标时的允许速度（位置 mm → m）；巡航时取速度上限
    speed_allow = math.sqrt(max(0.0, 2.0 * max_accel_mps2 * (abs(err) / 1000.0)))
    desired_vel = direction * min(max_speed_mps, speed_allow)
    dv = _clamp(desired_vel - velocity_mps, -accel, accel)
    new_vel = velocity_mps + dv
    step_mm = new_vel * dt_s * 1000.0
    if abs(step_mm) >= abs(err):
        # 本步可达目标：截断位移并继续按加速度上限制动到零（不产生过冲）
        new_pos = clamped_target
        dv_stop = _clamp(-velocity_mps, -accel, accel)
        new_vel = velocity_mps + dv_stop
        if abs(new_vel) < 1e-12:
            new_vel = 0.0
        accel_applied = dv_stop / dt_s
    else:
        new_pos = _clamp(position_mm + step_mm, low_mm, high_mm)
        accel_applied = dv / dt_s
    limit_hit = None
    # 只有「指令超出机械行程被钳位」才算限位触发并记故障；正常走到端点（如伸叉 670、
    # 收叉 0）由 limit_switches 如实反映开关状态，不记故障。
    if clamped and new_pos >= high_mm - 1e-9 and direction > 0:
        limit_hit = "upper"
    elif clamped and new_pos <= low_mm + 1e-9 and direction < 0:
        limit_hit = "lower"
    return new_pos, new_vel, {"clamped": clamped, "target_mm": clamped_target,
                              "accel_mps2": accel_applied, "limit_hit": limit_hit}


class A04Actuator:
    """AGV-A04 两直线执行器模型（B5 交付 C/D 的限幅与限位状态接口）。

    - ``Lift_Y``：双向行程 −210..+1340 mm（Rev.2 放宽，覆盖 L1 落箱 −190 与叉唇让位位 −204），
      速度上限 0.3305 m/s、加速度上限 0.50 m/s²；
    - ``Fork_X``：总行程 0..670 mm（A Rev.2 两级同步 390+280），速度上限 0.335 m/s、
      加速度上限 0.335 m/s²（0→670 梯形 3.0 s，对齐 Rev.2 Motion FORK 段）；
      ``stage_positions`` 按 390/670、280/670 比例给出 Stage1_X / Stage2_X；
    - 上下限位/伸缩限位（含两级 Stage1/Stage2 到位）开关状态由位置 ± 容差给出；
    - 急停（``set_estop``）或断电（``set_power(False)``）时两轴速度清零并抱闸
      （``anti_fall_brake=True``）；急停恢复要求先回到 STOW（货叉 0、托台 0）。
    """

    def __init__(self, config: dict = None, *, lift_mm: float = 0.0,
                 fork_mm: float = 0.0):
        self.config = (copy.deepcopy(config) if config is not None
                       else copy.deepcopy(a04_actuator_spec()))
        lift_cfg, fork_cfg = self.config["lift"], self.config["fork"]
        self.lift_range = (float(lift_cfg["travel_mm"][0]),
                           float(lift_cfg["travel_mm"][1]))
        self.fork_range = (float(fork_cfg["travel_mm"][0]),
                           float(fork_cfg["travel_mm"][1]))
        self.lift_mm = _clamp(float(lift_mm), *self.lift_range)
        self.fork_mm = _clamp(float(fork_mm), *self.fork_range)
        self.lift_speed_mps = 0.0
        self.fork_speed_mps = 0.0
        self.powered = True
        self.estop = False
        self.fork_gate_open = True
        self.faults = []

    # ---- 状态量 ---------------------------------------------------------
    @property
    def anti_fall_brake(self) -> bool:
        """防坠制动：急停或断电时失电抱闸；正常上电释放。"""
        return bool(self.estop or not self.powered)

    @property
    def stowed(self) -> bool:
        """STOW 收拢位：货叉 0 mm、托台行驶位 0 mm（按开关容差判定）。"""
        tol = max(float(self.config["lift"].get("switch_tolerance_mm", 2.0)),
                  float(self.config["fork"].get("switch_tolerance_mm", 2.0)))
        return abs(self.fork_mm) <= 1e-9 + tol and abs(self.lift_mm) <= 1e-9 + tol

    def limit_switches(self) -> dict:
        lift_cfg, fork_cfg = self.config["lift"], self.config["fork"]
        lt = float(lift_cfg.get("switch_tolerance_mm", 2.0))
        ft = float(fork_cfg.get("switch_tolerance_mm", 2.0))
        return {
            "lift_lower": self.lift_mm <= float(lift_cfg["limit_switch_lower_mm"]) + lt,
            "lift_upper": self.lift_mm >= float(lift_cfg["limit_switch_upper_mm"]) - lt,
            "fork_retracted": self.fork_mm <= float(fork_cfg["limit_switch_retracted_mm"]) + ft,
            "fork_extended": self.fork_mm >= float(fork_cfg["limit_switch_extended_mm"]) - ft,
        }

    def fork_stage_positions(self) -> dict:
        """两级叉同步位置：Stage1_X（一级相对托台 0..390）、Stage2_X_relative（二级
        相对一级 0..280）、Stage2_X_absolute（二级绝对位移 = Fork_X 0..670，A Rev.2 口径）。"""
        stages = [float(v) for v in self.config["fork"].get("stages_mm", [])]
        if len(stages) != 2:
            return {}
        span = self.fork_range[1] - self.fork_range[0]
        frac = (self.fork_mm - self.fork_range[0]) / span if span > 0 else 0.0
        frac = _clamp(frac, 0.0, 1.0)
        return {
            "Stage1_X": round(stages[0] * frac, 4),
            "Stage2_X_relative": round(stages[1] * frac, 4),
            "Stage2_X_absolute": round(self.fork_mm, 4),
        }

    def fork_stage_limit_switches(self) -> dict:
        stages = [float(v) for v in self.config["fork"].get("stages_mm", [])]
        if len(stages) != 2:
            return {}
        tol = float(self.config["fork"].get("switch_tolerance_mm", 2.0))
        pos = self.fork_stage_positions()
        return {
            "stage1_extended": bool(pos["Stage1_X"] >= stages[0] - tol),
            "stage2_extended": bool(pos["Stage2_X_relative"] >= stages[1] - tol),
        }

    def status(self) -> dict:
        """给 C/D 的完整状态快照（含限位开关、防坠、急停、可行驶/可伸叉标志）。"""
        switches = self.limit_switches()
        in_travel = (self.lift_range[0] - 1e-9 <= self.lift_mm <= self.lift_range[1] + 1e-9
                     and self.fork_range[0] - 1e-9 <= self.fork_mm <= self.fork_range[1] + 1e-9)
        return {
            "axis_positions_mm": {"Lift_Y": round(self.lift_mm, 4),
                                  "Fork_X": round(self.fork_mm, 4)},
            "lift_mm": round(self.lift_mm, 4),
            "fork_mm": round(self.fork_mm, 4),
            "lift_speed_mps": round(self.lift_speed_mps, 5),
            "fork_speed_mps": round(self.fork_speed_mps, 5),
            "lift_travel_mm": list(self.lift_range),
            "fork_travel_mm": list(self.fork_range),
            "fork_stroke_mm": round(self.fork_range[1] - self.fork_range[0], 4),
            "limit_switches": switches,
            "fork_stage_positions_mm": self.fork_stage_positions(),
            "fork_stage_limit_switches": self.fork_stage_limit_switches(),
            "in_travel": bool(in_travel),
            "estop": self.estop,
            "powered": self.powered,
            "anti_fall_brake": self.anti_fall_brake,
            "stowed": bool(self.stowed),
            "allow_drive": bool(self.stowed and not self.estop and self.powered),
            "allow_fork_extend": bool(not self.estop and self.powered
                                      and self.fork_gate_open),
            "faults": list(self.faults),
        }

    # ---- 安全控制 -------------------------------------------------------
    def _note_fault(self, code: str):
        if code not in self.faults:
            self.faults.append(code)

    def _guard(self):
        if self.estop:
            return "estop_active"
        if not self.powered:
            return "power_off"
        if self.anti_fall_brake:
            return "anti_fall_brake_engaged"
        return None

    def set_estop(self, active: bool = True) -> dict:
        """急停：两轴速度清零并抱闸；恢复须调用 ``reset_estop`` 且回 STOW。"""
        self.estop = bool(active)
        if self.estop:
            self.lift_speed_mps = 0.0
            self.fork_speed_mps = 0.0
        return self.status()

    def set_power(self, on: bool) -> dict:
        """电源通断：断电时两轴速度清零、防坠制动抱闸。"""
        self.powered = bool(on)
        if not self.powered:
            self.lift_speed_mps = 0.0
            self.fork_speed_mps = 0.0
        return self.status()

    def reset_estop(self) -> tuple:
        """急停复位：仅上电且已回 STOW（货叉 0、托台 0）才允许恢复，返回 (ok, reason)。"""
        if not self.powered:
            return False, "power_off"
        if not self.stowed:
            return False, "not_stowed"
        self.estop = False
        self.lift_speed_mps = 0.0
        self.fork_speed_mps = 0.0
        self.faults.clear()
        return True, "ok"

    # ---- 指令 -----------------------------------------------------------
    def _reject(self, axis: str, target_mm: float, reason: str) -> dict:
        self.last_command = {"axis": axis, "target_mm": float(target_mm),
                             "applied": False, "rejected_reason": reason}
        return {
            "axis": axis, "applied": False, "rejected_reason": reason,
            "target_mm": round(float(target_mm), 4),
            "lift_mm": round(self.lift_mm, 4), "fork_mm": round(self.fork_mm, 4),
            "velocity_mps": 0.0, "accel_mps2": 0.0, "clamped": False,
            "limit_hit": None, "estop": self.estop,
            "anti_fall_brake": self.anti_fall_brake,
            "limit_switches": self.limit_switches(),
            "fork_stage_positions_mm": self.fork_stage_positions(),
            "fork_stage_limit_switches": self.fork_stage_limit_switches(),
        }

    def command_lift(self, target_mm: float, dt_s: float) -> dict:
        """按速度/加速度/行程限幅移动托台到 ``target_mm``。"""
        if dt_s <= 0:
            raise ValueError("dt_s 必须为正")
        reason = self._guard()
        if reason:
            return self._reject("Lift_Y", target_mm, reason)
        cfg = self.config["lift"]
        low, high = self.lift_range
        new_pos, new_vel, info = _move_axis(
            self.lift_mm, self.lift_speed_mps, float(target_mm), float(dt_s),
            low, high, float(cfg["max_speed_mps"]), float(cfg["max_accel_mps2"]))
        if info["clamped"]:
            self._note_fault("limit_lift_upper" if float(target_mm) > high
                             else "limit_lift_lower")
        if info["limit_hit"] == "upper":
            self._note_fault("limit_lift_upper")
        elif info["limit_hit"] == "lower":
            self._note_fault("limit_lift_lower")
        self.lift_mm, self.lift_speed_mps = new_pos, new_vel
        self.last_command = {"axis": "Lift_Y", "target_mm": info["target_mm"],
                             "applied": True, "rejected_reason": None}
        return {
            "axis": "Lift_Y", "applied": True, "rejected_reason": None,
            "target_mm": round(info["target_mm"], 4),
            "lift_mm": round(new_pos, 4), "fork_mm": round(self.fork_mm, 4),
            "velocity_mps": round(new_vel, 5),
            "accel_mps2": round(info["accel_mps2"], 4),
            "clamped": bool(info["clamped"]), "limit_hit": info["limit_hit"],
            "estop": self.estop, "anti_fall_brake": self.anti_fall_brake,
            "limit_switches": self.limit_switches(),
            "fork_stage_positions_mm": self.fork_stage_positions(),
            "fork_stage_limit_switches": self.fork_stage_limit_switches(),
        }

    def command_fork(self, target_mm: float, dt_s: float,
                     gate_open: bool = None) -> dict:
        """按限幅移动货叉到 ``target_mm``；``gate_open=False`` 时禁止前伸（允许收回）。

        ``gate_open`` 来自 B4 伸叉前内容校验的 ``allow_fork``（或 C 的门控）；
        不传时沿用上次设置的 ``self.fork_gate_open``（默认 True，仅执行器单测用）。
        """
        if dt_s <= 0:
            raise ValueError("dt_s 必须为正")
        if gate_open is not None:
            self.fork_gate_open = bool(gate_open)
        clamped_target = _clamp(float(target_mm), *self.fork_range)
        extending = clamped_target > self.fork_mm + 1e-9
        if extending and not self.fork_gate_open:
            return self._reject("Fork_X", target_mm, "fork_gate_closed")
        reason = self._guard()
        if reason:
            return self._reject("Fork_X", target_mm, reason)
        cfg = self.config["fork"]
        low, high = self.fork_range
        new_pos, new_vel, info = _move_axis(
            self.fork_mm, self.fork_speed_mps, float(target_mm), float(dt_s),
            low, high, float(cfg["max_speed_mps"]), float(cfg["max_accel_mps2"]))
        if info["clamped"]:
            self._note_fault("limit_fork_extended" if float(target_mm) > high
                             else "limit_fork_retracted")
        if info["limit_hit"] == "upper":
            self._note_fault("limit_fork_extended")
        elif info["limit_hit"] == "lower":
            self._note_fault("limit_fork_retracted")
        self.fork_mm, self.fork_speed_mps = new_pos, new_vel
        self.last_command = {"axis": "Fork_X", "target_mm": info["target_mm"],
                             "applied": True, "rejected_reason": None}
        return {
            "axis": "Fork_X", "applied": True, "rejected_reason": None,
            "target_mm": round(info["target_mm"], 4),
            "lift_mm": round(self.lift_mm, 4), "fork_mm": round(new_pos, 4),
            "velocity_mps": round(new_vel, 5),
            "accel_mps2": round(info["accel_mps2"], 4),
            "clamped": bool(info["clamped"]), "limit_hit": info["limit_hit"],
            "estop": self.estop, "anti_fall_brake": self.anti_fall_brake,
            "limit_switches": self.limit_switches(),
            "fork_stage_positions_mm": self.fork_stage_positions(),
            "fork_stage_limit_switches": self.fork_stage_limit_switches(),
        }
