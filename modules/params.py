"""全组参数加载入口：当前主线唯一参数源 ``parameters.json``。

- ``parameters.json``：50×40 格、0.20 m/格、R=2 格=0.40 m、轴距 0.37 m、
  轮距 0.35 m、服务速度上限 0.50 m/s（AGV-A04 沿用同一底盘与地图口径）。
"""
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
ACTIVE_PARAMS_FILE = ROOT / "parameters.json"


def load_params(path=ACTIVE_PARAMS_FILE):
    """读取指定参数文件（默认当前主线）。"""
    return json.loads(Path(path).read_text(encoding="utf-8-sig"))


def active_params():
    """当前主线参数。"""
    return load_params(ACTIVE_PARAMS_FILE)
