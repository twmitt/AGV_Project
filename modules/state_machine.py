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
