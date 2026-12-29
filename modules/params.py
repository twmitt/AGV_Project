"""全组参数加载入口：当前 A03 主线与历史 D4 驿站口径分离。

- ``parameters.json``：当前主线唯一参数源（AGV-A03，50×40 格、0.20 m/格、
  R=2 格=0.40 m、轴距 0.37 m、轮距 0.35 m、服务速度上限 0.50 m/s）。
- ``config/station_params.json``：历史 D4 菜鸟驿站 20×20 场景冻结参数，
  仅供 ``station_map.py`` 及其配套回归测试使用，不作为新场景参数源。

虚拟激光参数在两份配置中保持一致，沿用成员 B 的 D2 方案。
"""
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
ACTIVE_PARAMS_FILE = ROOT / "parameters.json"
STATION_PARAMS_FILE = ROOT / "config" / "station_params.json"


def load_params(path=ACTIVE_PARAMS_FILE):
    """读取指定参数文件（默认当前 A03 主线）。"""
    return json.loads(Path(path).read_text(encoding="utf-8-sig"))


def active_params():
    """当前主线 A03 参数。"""
    return load_params(ACTIVE_PARAMS_FILE)


def station_params():
    """历史 D4 菜鸟驿站冻结参数。"""
    return load_params(STATION_PARAMS_FILE)
