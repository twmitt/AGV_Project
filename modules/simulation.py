"""单次任务编排。A/C 完成各自接口后即可调用。"""
from .contracts import cell_to_pose, Velocity
from .map_model import map_inflate
from .astar import astar_plan
from .controller import track_step, integrate_pose
from .sensor_model import limit_velocity
from .actuator import velocity_to_wheels
from .state_machine import State, next_state
from .vision import decode_qr


def run_mission(grid, start, goal, image, params, goal_theta_rad=0.0):
    """返回状态日志和轨迹。时间为仿真秒数，异常由调用者记录。"""
    res = params["resolution_m"]
    dt = params["dt_s"]
    if res <= 0 or dt <= 0:
        raise ValueError("分辨率与时间步长必须为正")
    pose = cell_to_pose(start, res)
    state = State.START
    path = []
    index = retries = 0
    elapsed = 0.0
    logs, track = [], []
    while state not in (State.DONE, State.SAFE_STOP):
        events = {}
        if state == State.PLAN:
            inflated = map_inflate(grid, params["inflation_radius_cells"])
            path = astar_plan(inflated, start, goal)
            events["path_found"] = bool(path)
        elif state == State.DRIVE:
            result = track_step(pose, path, index, res, dt,
                                params["max_linear_speed_mps"],
                                params["max_angular_speed_radps"], goal_theta_rad)
            index = result.waypoint_index
            events["arrived"] = result.arrived
            cmd = limit_velocity(result.velocity, params["max_linear_speed_mps"],
                                 params["max_angular_speed_radps"])
            if result.arrived:
                cmd = Velocity()
            left, right = velocity_to_wheels(cmd, params["wheel_base_m"])
            pose = integrate_pose(pose, cmd.v_mps, cmd.omega_radps, dt)
            x, y = int(pose.x_m // res), int(pose.y_m // res)
            collision = (x < 0 or y < 0 or y >= len(inflated)
                         or x >= len(inflated[0]) or inflated[y][x] != 0)
            events["timeout"] = collision or elapsed >= 180
            track.append({"time_s": elapsed, "x_m": pose.x_m, "y_m": pose.y_m,
                          "theta_rad": pose.theta_rad, "v_mps": cmd.v_mps,
                          "omega_radps": cmd.omega_radps, "left_mps": left,
                          "right_mps": right, "collision": collision})
            elapsed += dt
        elif state == State.IDENTIFY:
            qr = decode_qr(image)
            if not qr["success"]:
                retries += 1
            events.update(qr_success=qr["success"], retries=retries,
                          max_retries=params["qr_max_retries"])
        nxt = next_state(state, **events)
        logs.append({"time_s": elapsed, "state": state.value, "next": nxt.value})
        state = nxt
    return {"state": state.value, "logs": logs, "track": track, "path": path}
