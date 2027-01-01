"""C 负责状态机，D 协助验证识别失败分支。"""
from enum import Enum


class State(str, Enum):
    START = "START"
    PLAN = "PLAN"
    DRIVE = "DRIVE"
    IDENTIFY = "IDENTIFY"
    ARM_DEPLOY = "ARM_DEPLOY"   # AGV-A03 展开作业安全门控（默认关闭，保持 D4 冻结流）
    RAISE = "RAISE"             # AGV-A04 托台升至目标层扫码/入槽位（默认关闭）
    ALIGN = "ALIGN"             # AGV-A04 麦轮横移精对准叉槽（默认关闭）
    FORK = "FORK"               # AGV-A04 货叉前伸 670 mm（两级 390+280，默认关闭）
    LOWER = "LOWER"             # AGV-A04 放箱：降 20 mm 落箱脱叉（默认关闭）
    PICKUP = "PICKUP"           # AGV-A04 取箱：升 20 mm 托起料箱（默认关闭）
    RETRACT = "RETRACT"         # AGV-A04 空叉/载箱收回至 0 mm（默认关闭）
    RESET = "RESET"             # AGV-A04 复位回 STOW 行驶位（默认关闭）
    DROP = "DROP"
    DONE = "DONE"
    SAFE_STOP = "SAFE_STOP"


def next_state(state: State, *, path_found: bool = False,
               arrived: bool = False, qr_success: bool = False,
               retries: int = 0, max_retries: int = 3,
               timeout: bool = False,
               arm_enabled: bool = False, deploy_safe: bool = False,
               cargo_stow_ready: bool = True,
               a04_enabled: bool = False, a04_step_ok: bool = False,
               a04_mode: str = "deposit") -> State:
    """纯状态转换。重试次数为已失败次数，超时进入安全停车。

    a04_enabled=False 且 arm_enabled=False 时完全保持 D4 冻结的六状态成功流；
    a04_enabled=True（AGV-A04，清单 §0.4）：
      放箱 DRIVE->RAISE->IDENTIFY->ALIGN->FORK->LOWER->RETRACT->RESET->DONE；
      取箱 DRIVE->RAISE->IDENTIFY->ALIGN->FORK->PICKUP->RETRACT->RESET->DONE；
      任一相位门控失败立即 SAFE_STOP；
    arm_enabled=True（AGV-A03）时，识别成功后须先经 ARM_DEPLOY 安全门控。
    """
    if state in (State.DONE, State.SAFE_STOP):
        return state
    if timeout:
        return State.SAFE_STOP
    if state == State.START:
        return State.PLAN
    if state == State.PLAN:
        return State.DRIVE if path_found else State.SAFE_STOP
    if state == State.DRIVE:
        if arrived:
            return State.RAISE if a04_enabled else State.IDENTIFY
        return State.DRIVE
    if state == State.RAISE:
        return State.IDENTIFY if a04_step_ok else State.SAFE_STOP
    if state == State.IDENTIFY:
        if qr_success:
            if a04_enabled:
                return State.ALIGN
            return State.ARM_DEPLOY if arm_enabled else State.DROP
        return State.SAFE_STOP if retries >= max_retries else State.IDENTIFY
    if state == State.ARM_DEPLOY:
        return State.DROP if deploy_safe else State.SAFE_STOP
    if state == State.ALIGN:
        return State.FORK if a04_step_ok else State.SAFE_STOP
    if state == State.FORK:
        if not a04_step_ok:
            return State.SAFE_STOP
        return State.PICKUP if a04_mode == "retrieve" else State.LOWER
    if state == State.LOWER:
        return State.RETRACT if a04_step_ok else State.SAFE_STOP
    if state == State.PICKUP:
        return State.RETRACT if a04_step_ok else State.SAFE_STOP
    if state == State.RETRACT:
        return State.RESET if a04_step_ok else State.SAFE_STOP
    if state == State.RESET:
        return State.DONE if a04_step_ok else State.SAFE_STOP
    if state == State.DROP:
        return State.DONE if cargo_stow_ready else State.SAFE_STOP
    raise ValueError("未知状态")


if __name__ == "__main__":
    """PyCharm 直接运行：自检冻结的状态流转与 SAFE_STOP 异常分支。"""
    flow = [State.START, State.PLAN, State.DRIVE, State.IDENTIFY, State.DROP, State.DONE]
    events = [
        {},
        {"path_found": True},
        {"arrived": True},
        {"qr_success": True},
        {},
    ]
    for state, ev in zip(flow, events):
        nxt = next_state(state, **ev)
        print(f"{state.value} -> {nxt.value}")
        assert nxt == flow[flow.index(state) + 1]
    for state, ev, label in (
        (State.PLAN, {"path_found": False}, "规划失败"),
        (State.DRIVE, {"timeout": True}, "碰撞或超时"),
        (State.IDENTIFY, {"retries": 3, "max_retries": 3}, "识别失败达上限"),
    ):
        assert next_state(state, **ev) == State.SAFE_STOP
        print(f"{label}：{state.value} -> SAFE_STOP")
    print("状态机自检通过：成功流 5 步、异常分支 3 项均符合 D4 冻结口径")

    # AGV-A03 展开作业安全门控自检（可选分支，不影响冻结流）
    a03_flow = [State.START, State.PLAN, State.DRIVE, State.IDENTIFY,
                State.ARM_DEPLOY, State.DROP, State.DONE]
    a03_events = [
        {},
        {"path_found": True},
        {"arrived": True},
        {"qr_success": True, "arm_enabled": True},
        {"deploy_safe": True, "arm_enabled": True},
        {},
    ]
    for state, ev in zip(a03_flow, a03_events):
        nxt = next_state(state, **ev)
        assert nxt == a03_flow[a03_flow.index(state) + 1]
        print(f"A03 {state.value} -> {nxt.value}")
    assert next_state(State.ARM_DEPLOY, arm_enabled=True, deploy_safe=False) == State.SAFE_STOP
    print("AGV-A03 展开门控自检通过：安全放行 DROP、不安全 SAFE_STOP")

    # AGV-A04 放箱交接流自检（清单 §0.4；默认 a04_enabled=False，不影响 D4 冻结流）
    a04_flow = [State.START, State.PLAN, State.DRIVE, State.RAISE, State.IDENTIFY,
                State.ALIGN, State.FORK, State.LOWER, State.RETRACT, State.RESET,
                State.DONE]
    a04_events = [
        {},
        {"path_found": True},
        {"arrived": True, "a04_enabled": True},
        {"a04_step_ok": True, "a04_enabled": True},
        {"qr_success": True, "a04_enabled": True},
        {"a04_step_ok": True, "a04_enabled": True},
        {"a04_step_ok": True, "a04_enabled": True},
        {"a04_step_ok": True, "a04_enabled": True},
        {"a04_step_ok": True, "a04_enabled": True},
        {"a04_step_ok": True, "a04_enabled": True},
    ]
    for state, ev in zip(a04_flow, a04_events):
        nxt = next_state(state, **ev)
        assert nxt == a04_flow[a04_flow.index(state) + 1], (state, nxt)
    assert next_state(State.FORK, a04_enabled=True, a04_step_ok=False) == State.SAFE_STOP
    assert next_state(State.LOWER, a04_enabled=True, a04_step_ok=False) == State.SAFE_STOP
    assert next_state(State.RETRACT, a04_enabled=True, a04_step_ok=False) == State.SAFE_STOP
    print("AGV-A04 放箱交接流自检通过：RAISE→IDENTIFY→ALIGN→FORK→LOWER→RETRACT→RESET→DONE")

    # AGV-A04 取箱逆过程自检
    assert next_state(State.FORK, a04_enabled=True, a04_step_ok=True,
                      a04_mode="retrieve") == State.PICKUP
    assert next_state(State.PICKUP, a04_enabled=True, a04_step_ok=True) == State.RETRACT
    assert next_state(State.PICKUP, a04_enabled=True, a04_step_ok=False) == State.SAFE_STOP
    print("AGV-A04 取箱逆过程自检通过：FORK→PICKUP→RETRACT→RESET→DONE")

    # 收拢行驶姿态门控自检（默认开启，不改变既有成功流）
    assert next_state(State.DROP, cargo_stow_ready=True) == State.DONE
    assert next_state(State.DROP, cargo_stow_ready=False) == State.SAFE_STOP
    print("收拢行驶姿态门控自检通过：姿态就绪放行 DONE、未就绪 SAFE_STOP")
