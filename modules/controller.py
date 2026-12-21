"""C 负责路径跟踪控制。"""
from .contracts import Pose, Path, TrackResult
from .kinematics import integrate_pose


def track_step(pose: Pose, path: Path, waypoint_index: int,
               resolution_m: float, dt_s: float, max_v: float,
               max_omega: float, goal_theta_rad: float = 0.0) -> TrackResult:
    """计算本周期速度及路点索引，终点同时满足位置与航向容差。"""
    raise NotImplementedError("请 C 实现跟踪控制")
