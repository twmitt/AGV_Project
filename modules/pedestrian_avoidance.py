"""C 控制模块：移动行人障碍物模型与动态避障（安全停等 + 局部重规划）。

只依赖项目已有模块，不修改 A/B/D 的任何文件，也不改变 D4 冻结接口：
- 行人按格坐标路点往返/循环巡逻，位置按弧长积分，速度确定可复现；
- 行人遇静止 AGV 主动礼让停步，AGV 遇行人主动停等，双向保证零碰撞；
- 连续停等超过阈值或前方受阻时，把行人当前与短时预测占用格加入动态障碍层，
  调用冻结的 astar_plan 做局部重规划；无可行绕行则继续安全停等，超时进 SAFE_STOP。

PyCharm 中右键直接运行本文件可自检行人模型与动态避障基础行为。
"""
import math
import sys
from dataclasses import dataclass, field
from pathlib import Path as _FsPath

try:
    from .contracts import Pose, Velocity, cell_to_pose
    from .astar import astar_plan
except ImportError:  # PyCharm 直接右键运行时无父包，回退为绝对导入
    sys.path.insert(0, str(_FsPath(__file__).resolve().parent.parent))
    from modules.contracts import Pose, Velocity, cell_to_pose
    from modules.astar import astar_plan


@dataclass(frozen=True)
class Pedestrian:
    """单个移动行人：在格坐标路点之间按固定速度巡逻。"""
    pid: str
    waypoints: tuple          # ((x, y), ...) 至少 2 个格点
    speed_mps: float = 0.10   # 行人步行速度 (m/s)
    radius_m: float = 0.12    # 行人身体半径 (m)
    phase_s: float = 0.0      # 相位，正值表示提前出发
    mode: str = "pingpong"    # "pingpong" 往返 / "loop" 循环
    yield_enabled: bool = True  # 是否主动礼让；False 用于模拟突发不礼让行人
    yield_brake_only: bool = False  # True=仅在安全距离前停步、不主动退让，迫使 AGV 停等/重规划

    def __post_init__(self):
        if len(self.waypoints) < 2:
            raise ValueError("行人至少需要 2 个巡逻路点")
        if self.speed_mps <= 0 or self.radius_m <= 0:
            raise ValueError("行人速度与半径必须为正")
        if self.mode not in ("pingpong", "loop"):
            raise ValueError("行人模式仅支持 pingpong 或 loop")


@dataclass(frozen=True)
class AvoidanceConfig:
    """动态避障参数（C 控制模块内部口径，不改动 parameters.json 冻结参数）。"""
    robot_radius_m: float = 0.0925   # 成员 A 实测 AGV 包络外接圆半径 92.5 mm
    safety_margin_m: float = 0.06    # 安全余量，吸收离散积分误差
    lookahead_s: float = 0.60        # 前瞻时间窗 (s)
    wait_trigger_m: float = 0.35     # 当前路点被行人占据的停等阈值 (m)
    replan_trigger_s: float = 0.15   # 连续停等超过该时长尝试局部重规划 (s)
    replan_cooldown_s: float = 0.30  # 两次重规划最小间隔 (s)
    predict_s: float = 0.50          # 动态障碍预测窗口 (s)
    max_wait_s: float = 15.0         # 单次最长停等，超时进 SAFE_STOP (s)
    ped_yield_margin_m: float = 0.01 # 行人仅在接近物理接触时礼让，主要由 AGV 停等/重规划避让


@dataclass
class AvoidanceDecision:
    """每拍动态避障输出。"""
    velocity: Velocity
    action: str = "DRIVE"            # DRIVE / WAIT / REPLAN / SAFE_STOP
    reason: str = ""
    min_ped_distance_m: float = float("inf")
    wait_s: float = 0.0
    replanned_path: tuple = ()


class PedestrianFleet:
    """多行人确定性仿真器：按弧长积分移动，遇静止 AGV 时礼让停步。"""

    def __init__(self, pedestrians, resolution_m, dt_s, config=None):
        self.pedestrians = list(pedestrians)
        self.res = float(resolution_m)
        self.dt = float(dt_s)
        self.cfg = config or AvoidanceConfig()
        self.segments = [self._segments(ped) for ped in self.pedestrians]
        self.arcs = [ped.phase_s * ped.speed_mps for ped in self.pedestrians]
        self.poses = [self._pose_at_arc(i, a)
                      for i, a in enumerate(self.arcs)]

    def _segments(self, ped):
        """返回路点折线的线段列表与总长（米坐标）。"""
        pts = [cell_to_pose(cell, self.res) for cell in ped.waypoints]
        segs = []
        total = 0.0
        for a, b in zip(pts, pts[1:]):
            length = math.hypot(b.x_m - a.x_m, b.y_m - a.y_m)
            segs.append((a, b, length))
            total += length
        return {"segs": segs, "total": total, "cycle": 2 * total if ped.mode == "pingpong" else total}

    def _pose_at_arc(self, i, arc):
        ped = self.pedestrians[i]
        info = self.segments[i]
        total, cycle = info["total"], info["cycle"]
        if total <= 0:
            return cell_to_pose(ped.waypoints[0], self.res)
        s = arc % cycle
        reversed_dir = False
        if ped.mode == "pingpong" and s > total:
            s = cycle - s
            reversed_dir = True
        acc = 0.0
        for a, b, length in info["segs"]:
            if acc + length >= s or length <= 0:
                ratio = 0.0 if length <= 0 else (s - acc) / length
                x = a.x_m + (b.x_m - a.x_m) * ratio
                y = a.y_m + (b.y_m - a.y_m) * ratio
                theta = math.atan2(b.y_m - a.y_m, b.x_m - a.x_m)
                if reversed_dir:
                    theta += math.pi
                return Pose(x, y, (theta + math.pi) % (2 * math.pi) - math.pi)
            acc += length
        a, b, _ = info["segs"][-1]
        return Pose(b.x_m, b.y_m, math.atan2(b.y_m - a.y_m, b.x_m - a.x_m))

    def _yield_distance(self, ped, agv_pose):
        return (self.cfg.robot_radius_m + ped.radius_m
                + self.cfg.safety_margin_m + self.cfg.ped_yield_margin_m)

    @staticmethod
    def distance(a, b):
        return math.hypot(a.x_m - b.x_m, a.y_m - b.y_m)

    def step(self, agv_pose=None):
        """推进一拍行人位置；进入礼让区时沿巡逻线主动远离 AGV，让出通道。"""
        for i, ped in enumerate(self.pedestrians):
            step_len = ped.speed_mps * self.dt
            forward = self.arcs[i] + step_len
            cand_pose = self._pose_at_arc(i, forward)
            if agv_pose is None or not ped.yield_enabled:
                self.arcs[i], self.poses[i] = forward, cand_pose
                continue
            need = self._yield_distance(ped, agv_pose)
            if ped.yield_brake_only:
                # 只停步不退让：在接近物理接触时才刹车，把提前停等/绕行决策交给 AGV
                brake = self.cfg.robot_radius_m + ped.radius_m + 0.005
                if self.distance(cand_pose, agv_pose) < brake:
                    self.poses[i] = self._pose_at_arc(i, self.arcs[i])
                    continue
            cur_dist = self.distance(self.poses[i], agv_pose)
            # 滞回：退出礼让区需要更远距离，避免行人在边界来回震荡
            resume = need + 0.15
            if cur_dist >= resume and self.distance(cand_pose, agv_pose) >= need:
                self.arcs[i], self.poses[i] = forward, cand_pose
                continue
            # 进入礼让区：慢速沿远离 AGV 的方向退让，给 AGV 的预测停等/重规划留出响应
            yield_step = step_len * 0.3
            backward = self.arcs[i] - yield_step
            back_pose = self._pose_at_arc(i, backward)
            yield_fwd = self._pose_at_arc(i, self.arcs[i] + yield_step)
            d_fwd = self.distance(yield_fwd, agv_pose)
            d_back = self.distance(back_pose, agv_pose)
            if cur_dist >= need:
                # 尚未进入礼让区但下一步会进入，优先保持当前距离
                if d_back > cur_dist and d_back >= d_fwd:
                    self.arcs[i], self.poses[i] = backward, back_pose
                elif d_fwd >= cur_dist:
                    self.arcs[i], self.poses[i] = self.arcs[i] + yield_step, yield_fwd
            elif d_back >= d_fwd:
                self.arcs[i], self.poses[i] = backward, back_pose
            else:
                self.arcs[i], self.poses[i] = self.arcs[i] + yield_step, yield_fwd
        return list(self.poses)

    def predicted_poses(self, horizon_s):
        """预测未来 horizon_s 内各行人的位置序列（按当前弧长匀速外推）。"""
        out = [[] for _ in self.pedestrians]
        steps = max(1, int(round(horizon_s / self.dt)))
        for k in range(1, steps + 1):
            for i, ped in enumerate(self.pedestrians):
                out[i].append(self._pose_at_arc(i, self.arcs[i] + ped.speed_mps * k * self.dt))
        return out

    def min_distance(self, agv_pose):
        if not self.poses:
            return float("inf")
        return min(self.distance(agv_pose, p) for p in self.poses)

    def collision_distance(self, ped, agv_pose):
        """物理接触阈值：AGV 包络半径 + 行人半径。"""
        return self.cfg.robot_radius_m + ped.radius_m

    def dynamic_obstacle_grid(self, inflated, horizon_s=None):
        """把行人当前与短时预测位置写入动态障碍层（返回新网格，不改静态膨胀图）。"""
        horizon = self.cfg.predict_s if horizon_s is None else horizon_s
        grid = [row[:] for row in inflated]
        h, w = len(grid), len(grid[0])
        samples = [self.poses] + self.predicted_poses(horizon)
        for ped, track in zip(self.pedestrians, samples):
            # 动态障碍只标行人当前与短时预测占用，避免把整条通道封死
            reach = min(2, max(1, int(math.ceil(
                (self.cfg.robot_radius_m + ped.radius_m + self.cfg.safety_margin_m) / self.res)) - 1))
            for p in track:
                cx, cy = int(p.x_m // self.res), int(p.y_m // self.res)
                for dy in range(-reach, reach + 1):
                    for dx in range(-reach, reach + 1):
                        x, y = cx + dx, cy + dy
                        if 0 <= x < w and 0 <= y < h and grid[y][x] == 0:
                            if math.hypot((x + 0.5) * self.res - p.x_m,
                                          (y + 0.5) * self.res - p.y_m) <= reach * self.res:
                                grid[y][x] = 1
        return grid

    def tracks(self):
        """返回当前为止各行人已走过的轨迹（供可视化）。"""
        return [self._pose_at_arc(i, a) for i, a in enumerate(self.arcs)]


class DynamicAvoidance:
    """AGV 侧动态避障决策：安全停等优先，受阻时局部重规划。"""

    def __init__(self, fleet, inflated, goal, cfg=None):
        self.fleet = fleet
        self.inflated = inflated
        self.goal = goal
        self.cfg = fleet.cfg if cfg is None else cfg
        self.wait_s = 0.0
        self.last_replan_t = -1e9
        self.replan_count = 0
        self.events = []
        self.replanned_paths = []
        self.replan_history = []

    def _safe_distance(self, ped):
        return (self.cfg.robot_radius_m + ped.radius_m
                + self.cfg.safety_margin_m)

    def _is_blocked(self, pose, cmd, elapsed, path, index):
        """前瞻判断：行人当前或短时预测是否进入安全距离。"""
        res = self.fleet.res
        dt = self.fleet.dt
        preds = self.fleet.predicted_poses(self.cfg.lookahead_s)
        # 未来若干拍 AGV 的预测位置（沿当前指令匀速外推）
        agv_steps = max(1, int(round(self.cfg.lookahead_s / dt)))
        for k in range(agv_steps + 1):
            t = k * dt
            ax = pose.x_m + cmd.v_mps * math.cos(pose.theta_rad) * t
            ay = pose.y_m + cmd.v_mps * math.sin(pose.theta_rad) * t
            at = (pose.theta_rad + cmd.omega_radps * t + math.pi) % (2 * math.pi) - math.pi
            agv = Pose(ax, ay, at)
            for ped, p_list in zip(self.fleet.pedestrians, preds):
                samples = [self.fleet.poses[self.fleet.pedestrians.index(ped)]] + p_list
                p = samples[min(k, len(samples) - 1)]
                if math.hypot(ax - p.x_m, ay - p.y_m) < self._safe_distance(ped):
                    return True, "前方行人进入安全距离"
        # 不用静态路点占用判据：室内通道仅 0.1 m 宽，邻近通道行人会造成误判；
        # 以上方「未来轨迹最小距离 < 安全距离」作为停等/重规划的唯一触发条件。
        return False, ""

    def _try_replan(self, pose, elapsed, current_path):
        """在动态障碍层上从当前格到终点重规划；成功且路径变化才切换。"""
        if elapsed - self.last_replan_t < self.cfg.replan_cooldown_s:
            return None
        res = self.fleet.res
        dyn = self.fleet.dynamic_obstacle_grid(self.inflated)
        sx, sy = int(pose.x_m // res), int(pose.y_m // res)
        h, w = len(dyn), len(dyn[0])
        if not (0 <= sx < w and 0 <= sy < h):
            return None
        if dyn[sy][sx] != 0:
            return None
        # 目标格若被行人占用，允许停在终点等待而非重规划失败
        gx, gy = self.goal
        if dyn[gy][gx] != 0:
            dyn[gy][gx] = 0
        new_path = astar_plan(dyn, (sx, sy), self.goal)
        if not new_path:
            return None
        self.last_replan_t = elapsed
        self.replan_count += 1
        self.replanned_paths.append({"time_s": elapsed, "from_cell": (sx, sy), "path": new_path})
        return new_path

    def decide(self, pose, cmd, elapsed, path, index):
        """每拍返回避障决策（Velocity 已含停等/重规划结果）。"""
        min_dist = self.fleet.min_distance(pose)
        blocked, reason = self._is_blocked(pose, cmd, elapsed, path, index)
        # 硬安全兜底：下一拍预测位置若进入任何行人安全距离，立即停等
        dt = self.fleet.dt
        next_pose = Pose(pose.x_m + cmd.v_mps * math.cos(pose.theta_rad) * dt,
                         pose.y_m + cmd.v_mps * math.sin(pose.theta_rad) * dt,
                         (pose.theta_rad + cmd.omega_radps * dt + math.pi) % (2 * math.pi) - math.pi)
        for ped, p in zip(self.fleet.pedestrians, self.fleet.poses):
            if self.fleet.distance(next_pose, p) < self._safe_distance(ped):
                blocked, reason = True, "下一拍将进入行人安全距离"
                break

        if blocked:
            self.wait_s += dt
            safe_stop = self.wait_s >= self.cfg.max_wait_s
            velocity = Velocity(0.0, 0.0)
            new_path = None
            if not safe_stop and self.wait_s >= self.cfg.replan_trigger_s:
                new_path = self._try_replan(pose, elapsed, path)
            # 局部重规划成功则当拍立即沿新路径绕行，避免与行人长期僵持
            if new_path:
                self.wait_s = 0.0
                self.events.append({"time_s": elapsed, "action": "REPLAN",
                                    "reason": "行人占道，局部重规划绕行",
                                    "steps": len(new_path)})
                return AvoidanceDecision(cmd, "REPLAN", reason, min_dist, 0.0,
                                         tuple(new_path)), False
            action = "SAFE_STOP" if safe_stop else "WAIT"
            if not self.events or self.events[-1]["action"] != action:
                self.events.append({"time_s": elapsed, "action": action,
                                    "reason": reason, "wait_s": round(self.wait_s, 2)})
            return AvoidanceDecision(velocity, action, reason, min_dist,
                                     self.wait_s), safe_stop

        if self.wait_s > 0:
            self.events.append({"time_s": elapsed, "action": "RESUME",
                                "reason": "行人离开安全区，恢复行驶",
                                "wait_s": round(self.wait_s, 2)})
        self.wait_s = 0.0
        return AvoidanceDecision(cmd, "DRIVE", "", min_dist, 0.0), False


def default_pedestrians():
    """室内菜鸟驿站默认移动行人场景：两名横穿主通道的行人，定时相遇触发停等与重规划。"""
    return [
        Pedestrian("P1", ((3, 11), (17, 11)), speed_mps=0.12, radius_m=0.12,
                   phase_s=-8.0, mode="pingpong", yield_brake_only=True),
        Pedestrian("P2", ((10, 8), (17, 8)), speed_mps=0.10, radius_m=0.12,
                   phase_s=0.0, mode="pingpong"),
    ]


def conflict_pedestrians():
    """强冲突场景别名：与默认场景相同，用于显式表达测试意图。"""
    return default_pedestrians()


if __name__ == "__main__":
    """PyCharm 直接运行：验证行人巡逻、礼让与动态障碍栅格。"""
    from modules import station_map
    from modules.contracts import cell_to_pose

    res, dt = 0.10, 0.05
    fleet = PedestrianFleet(default_pedestrians(), res, dt)
    inflated = station_map.inflate_map()
    agv = cell_to_pose((10, 17), res)
    for step in range(40):
        poses = fleet.step(agv)
    print("行人数量:", len(fleet.pedestrians))
    for ped, p in zip(fleet.pedestrians, poses):
        print(f"  {ped.pid}: ({p.x_m:.3f}, {p.y_m:.3f}) m, 速度 {ped.speed_mps} m/s")
    dyn = fleet.dynamic_obstacle_grid(inflated)
    added = sum(1 for y in range(len(inflated)) for x in range(len(inflated[0]))
                if inflated[y][x] == 0 and dyn[y][x] == 1)
    print(f"动态障碍新增禁行格: {added}, 静态禁行格: {sum(sum(r) for r in inflated)}")
    assert added > 0, "行人未产生动态障碍层"
    print("移动行人模型自检通过")
