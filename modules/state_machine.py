"""C 负责状态机，D 协助验证识别失败分支。"""
from enum import Enum


class State(str, Enum):
    START = "START"
    PLAN = "PLAN"
    DRIVE = "DRIVE"
    IDENTIFY = "IDENTIFY"
    DROP = "DROP"
    DONE = "DONE"
    SAFE_STOP = "SAFE_STOP"


def next_state(state: State, *, path_found: bool = False,
               arrived: bool = False, qr_success: bool = False,
               retries: int = 0, max_retries: int = 3,
               timeout: bool = False) -> State:
    """纯状态转换。重试次数为已失败次数，超时进入安全停车。"""
    if state in (State.DONE, State.SAFE_STOP):
        return state
    if timeout:
        return State.SAFE_STOP
    if state == State.START:
        return State.PLAN
    if state == State.PLAN:
        return State.DRIVE if path_found else State.SAFE_STOP
    if state == State.DRIVE:
        return State.IDENTIFY if arrived else State.DRIVE
    if state == State.IDENTIFY:
        if qr_success:
            return State.DROP
        return State.SAFE_STOP if retries >= max_retries else State.IDENTIFY
    if state == State.DROP:
        return State.DONE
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
