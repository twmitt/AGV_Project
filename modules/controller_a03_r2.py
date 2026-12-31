"""历史兼容 shim：仅保留 B 侧既有相机路由数据集验证所需的 camera_roles 口径。

换装 AGV-A04 后，A03-R2 的关节臂、81 帧取放、层位角、载货姿态与地标伺服代码
已全部删除；当前整车控制以 modules/controller_a04.py 为准
（A04 相机分工见 modules/controller_a04.camera_roles()）。

本文件唯一用途：让 B 侧既有的 data/qr_dataset_three 三类码路由验证脚本
（tools/validate_b_camera_route.py、tests/test_b_camera_route.py）在切换车型后
仍可复现历史数据集结论，不代表 A04 实车相机配置。
"""
import sys
from pathlib import Path as _FsPath

try:
    from .controller_a04 import A04_SPEC, inflation_audit
except ImportError:  # PyCharm 直接右键运行时无父包，回退为绝对导入
    sys.path.insert(0, str(_FsPath(__file__).resolve().parent.parent))
    from modules.controller_a04 import A04_SPEC, inflation_audit

# 兼容别名：A04 收拢包络 R=2（不再有 A03-R2 的 R=5 半径冲突）
A03R2_SPEC = A04_SPEC


def camera_roles():
    """B 侧历史三类码路由数据集的相机分工口径（非 A04 实车配置）。"""
    return [
        {"name": "WristCameraHead", "codes": ["AGV-BIN-*", "RACK-*"]},
        {"name": "DownCamera", "codes": ["LMK-*"]},
    ]


if __name__ == "__main__":
    print("历史兼容 shim：A03-R2 控制代码已删除，当前车型为 AGV-A04。")
    print("B 侧历史相机路由口径：", camera_roles())
    print("A04 相机分工：请运行 python -m modules.controller_a04")
