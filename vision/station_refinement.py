"""每次对位请求独立选择圆心算法；线程局部状态避免五帧并行互相串模式。"""
from contextlib import contextmanager
from threading import local

_state = local()


def current_refinement():
    return getattr(_state, "mode", "edge")


def validate_refinement(mode):
    if mode not in ("edge", "polar"):
        raise ValueError("STATION REFINEMENT MODE")
    return mode


@contextmanager
def refinement_scope(mode):
    previous = current_refinement()
    _state.mode = validate_refinement(mode)
    try:
        yield
    finally:
        _state.mode = previous
