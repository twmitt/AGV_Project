# -*- coding: utf-8 -*-
"""AGV-A03-R2 取放闭环动作链（运动学规划层，供 C/D 调用）。

与 build_r2_motion.py 使用同一套两段臂 FK/IK 与世界坐标口径：
  世界肩 (10,650)、L1=950、L2=850、腕头世界不旋转（工具恒朝 -Y），
  工具 TCP = 两指指尖中点 = 腕轴 + (50, -497) mm。

生成：
  outputs/solidworks_r2/r2_pickplace_plan.json   完整相位/状态机/L1–L6 变体/逐帧调用表
  outputs/solidworks_r2/r2_pickplace_timeline.csv  逐 0.1 s 关节角/TCP/夹爪/货箱位姿
  outputs/solidworks_r2/r2_pickplace_sequence.png  相位—关节角—夹爪—货箱状态时序图
  outputs/solidworks_r2/r2_pickplace_trajectory.png 侧视 TCP 轨迹与层位/货台示意
  outputs/solidworks_r2/r2_layer_angles.json        同步刷新（统一世界坐标口径）

边界：这是解析运动学规划层，不驱动 SolidWorks Motion，不含接触/摩擦/重力/力控/碰撞求解。
用法：python scripts/build_r2_pickplace.py [--layer L1..L6]
"""
from __future__ import annotations
import csv
import json
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))
import build_ref_agv as R
import build_r2_agv as B2
import build_r2_motion as MM

OUT = B2.OUT
PLAN = OUT / "r2_pickplace_plan.json"
CSV = OUT / "r2_pickplace_timeline.csv"
SEQ_PNG = OUT / "r2_pickplace_sequence.png"
TRAJ_PNG = OUT / "r2_pickplace_trajectory.png"
LAYERS = OUT / "r2_layer_angles.json"

S_W = MM.SHOULDER_W                  # 世界肩 (10,650)
TOOL_DX, TOOL_DY = MM.TOOL_DX, -MM.FINGER_TIP_DROP   # 腕轴→TCP (+50,-497)
JAW_OPEN, JAW_CLOSED = 380.0, 220.0  # 胶垫内侧间距；单指行程 (380-220)/2=80 mm
CARGO_L, CARGO_H, CARGO_W = 260.0, 160.0, 220.0      # 货箱 260(X)×220(Z)×160(Y)
CARGO_HALF_H = CARGO_H / 2.0 + 0.5                    # 实测 bbox y=505..666 → 半高80.5
DECK_CARGO_CENTER = (355.0, 585.5, 0.0)               # 货台上的货箱中心
SHELF_X = MM.LAYER_REACH_X                           # 层位调用基准 TCP x=700
DURATION, FPS = 8.0, 10.0
TRANSIT_TCP = (355.0, 1200.0)                        # 转运安全位（箱底 y=1200）
APPROACH_TCP = (355.0, 760.0)                         # 货台上方安全位（箱顶 666 之上）
PICK_TCP = (355.0, 505.0)                            # 抓取位：指尖到箱底

PHASE_COLORS = {
    "STOW_HOLD": "#7C8CA0", "APPROACH_DECK": "#155E9E", "DESCEND": "#2E8BC0",
    "GRASP": "#F27A1A", "LIFT": "#0FA77A", "TRANSFER": "#8B5CF6",
    "RELEASE": "#E0544C", "RETRACT": "#5D6C7D", "RESTOW": "#7C8CA0",
}


def fk(angles):
    """世界绝对角 (J2,J3) → 肘/腕轴/TCP。J4 恒 -90°，腕头世界旋转 0。"""
    j2, j3 = math.radians(angles[0]), math.radians(angles[1])
    elbow = (S_W[0] + B2.L1 * math.cos(j2), S_W[1] + B2.L1 * math.sin(j2))
    wrist = (elbow[0] + B2.L2 * math.cos(j3), elbow[1] + B2.L2 * math.sin(j3))
    tcp = (wrist[0] + TOOL_DX, wrist[1] + TOOL_DY)
    return elbow, wrist, tcp


def ik_tcp(tx, ty):
    """工具 TCP → 世界绝对角 + FK 复核（与 build_r2_motion.ik_angles 同一肘下分支）。"""
    wx, wy = tx - TOOL_DX, ty - TOOL_DY
    ang, r = MM.ik_angles(wx, wy)
    elbow, wrist, tcp = fk(ang)
    err = math.hypot(tcp[0] - tx, tcp[1] - ty)
    if err > 0.01 or r > B2.L1 + B2.L2 + 0.01:
        raise RuntimeError("TCP 不可达 (%.1f,%.1f): err=%.3f r=%.2f" % (tx, ty, err, r))
    return ang, elbow, wrist, tcp, r, err


def smoothstep(u):
    u = max(0.0, min(1.0, u))
    return u * u * (3.0 - 2.0 * u)


def waypoint(t, phase, tcp, jaw, cargo_state, cargo_center, note):
    ang, elbow, wrist, tcp_fk, r, err = ik_tcp(*tcp)
    return {
        "t_s": t, "phase": phase, "note": note,
        "absolute_angles_deg": [round(v, 6) for v in ang],
        "relative_delta_from_stow_deg": [round(v, 6) for v in MM.relative_deltas(ang)],
        "elbow_xy_mm": [round(v, 2) for v in elbow],
        "wrist_axis_mm": [round(v, 2) for v in wrist] + [0.0],
        "tool_tcp_mm": [round(v, 2) for v in tcp_fk] + [0.0],
        "reach_r_mm": round(r, 2), "reach_margin_mm": round(B2.L1 + B2.L2 - r, 2),
        "ik_fk_error_mm": round(err, 6),
        "jaw_open_mm": jaw,
        "finger_stroke_per_side_mm": (JAW_OPEN - jaw) / 2.0,
        "cargo_state": cargo_state, "cargo_center_mm": [round(v, 2) for v in cargo_center],
    }


def build_waypoints(layer, h):
    """9 相位 / 10 关键帧；角度由 IK 唯一确定，插值在关节角空间进行。"""
    shelf_center = (SHELF_X, h + CARGO_HALF_H, 0.0)
    stow_tcp = (S_W[0] + B2.L1 * math.cos(math.radians(R.STOW[0]))
                + B2.L2 * math.cos(math.radians(R.STOW[1])) + TOOL_DX,
                S_W[1] + B2.L1 * math.sin(math.radians(R.STOW[0]))
                + B2.L2 * math.sin(math.radians(R.STOW[1])) + TOOL_DY)
    place_tcp = (SHELF_X, h)
    wp = [
        waypoint(0.0, "STOW_HOLD", stow_tcp, JAW_OPEN, "ON_DECK", DECK_CARGO_CENTER,
                 "运输态：臂收拢，夹爪开启，货箱 Lock 在货台"),
        waypoint(0.5, "STOW_HOLD", stow_tcp, JAW_OPEN, "ON_DECK", DECK_CARGO_CENTER,
                 "待机结束，准备接近货台"),
        waypoint(1.5, "APPROACH_DECK", APPROACH_TCP, JAW_OPEN, "ON_DECK", DECK_CARGO_CENTER,
                 "移到货台上方：指尖高于箱顶 94 mm"),
        waypoint(2.2, "DESCEND", PICK_TCP, JAW_OPEN, "ON_DECK", DECK_CARGO_CENTER,
                 "下降到抓取位：指尖到箱底 505 mm，指身包住箱体"),
        waypoint(2.6, "GRASP", PICK_TCP, JAW_CLOSED, "GRASPED",
                 (PICK_TCP[0], PICK_TCP[1] + CARGO_HALF_H, 0.0),
                 "两指各收 80 mm，胶垫内侧 ±110 贴合货箱 ±110"),
        waypoint(3.4, "LIFT", TRANSIT_TCP, JAW_CLOSED, "GRASPED",
                 (TRANSIT_TCP[0], TRANSIT_TCP[1] + CARGO_HALF_H, 0.0),
                 "举升离台：箱底到 1200 mm，货箱随爪"),
        waypoint(5.0, "TRANSFER", place_tcp, JAW_CLOSED, "IN_TRANSIT",
                 (place_tcp[0], place_tcp[1] + CARGO_HALF_H, 0.0),
                 "转运到 %s 层位：箱底与层板面 %d mm 齐平" % (layer, h)),
        waypoint(5.4, "RELEASE", place_tcp, JAW_OPEN, "ON_SHELF", shelf_center,
                 "松爪放箱：胶垫回到 380，货箱留在层板，车上无货"),
        waypoint(6.8, "RETRACT", TRANSIT_TCP, JAW_OPEN, "ON_SHELF", shelf_center,
                 "空爪退回到转运安全位，避让货架"),
        waypoint(8.0, "RESTOW", stow_tcp, JAW_OPEN, "ON_SHELF", shelf_center,
                 "回到 STOW 收拢态，等待下一次巡回投递"),
    ]
    # 关键帧一致性断言
    assert all(abs(w["absolute_angles_deg"][2] + 90.0) < 1e-6 for w in wp), "J4 必须恒为 -90°"
    assert abs(wp[0]["absolute_angles_deg"][0] - R.STOW[0]) < 1e-3
    assert abs(wp[-1]["absolute_angles_deg"][0] - R.STOW[0]) < 1e-3
    assert abs(wp[4]["jaw_open_mm"] - JAW_CLOSED) < 1e-6
    assert abs((JAW_OPEN - JAW_CLOSED) / 2.0 - B2.FINGER_STROKE) < 1e-6
    assert abs(wp[4]["tool_tcp_mm"][1] - B2.CARGO_Y0) < 1e-6, "抓取位指尖须与箱底齐平"
    assert abs(wp[7]["cargo_center_mm"][1] - (h + CARGO_HALF_H)) < 1e-6
    assert abs(wp[6]["tool_tcp_mm"][1] - h) < 1e-6, "放箱位箱底须与层板齐平"
    return wp


PHASES = [
    ("STOW_HOLD", 0.0, 0.5, "运输待机：STOW 收拢、夹爪开启 380、货箱在货台"),
    ("APPROACH_DECK", 0.5, 1.5, "STOW→货台上方安全位（指尖高于箱顶 94 mm）"),
    ("DESCEND", 1.5, 2.2, "下降到抓取位（指尖到箱底 505 mm），夹爪保持开启"),
    ("GRASP", 2.2, 2.6, "关节角保持，两指各收 80 mm 到胶垫内侧 ±110"),
    ("LIFT", 2.6, 3.4, "举升离台到转运安全位，货箱随爪"),
    ("TRANSFER", 3.4, 5.0, "转运到目标层位，箱底与层板面齐平"),
    ("RELEASE", 5.0, 5.4, "关节角保持，两指各放 80 mm 松爪，货箱留在层板"),
    ("RETRACT", 5.4, 6.8, "空爪退回转运安全位"),
    ("RESTOW", 6.8, 8.0, "回 STOW 收拢态，等待下一次投递"),
]

EVENTS = [
    (2.2, "JAW_CLOSE_START", "两指开始沿 Z 收拢"),
    (2.6, "GRASP_COMPLETE", "胶垫内侧 220 mm，货箱状态 ON_DECK→GRASPED"),
    (3.4, "DECK_CLEAR", "货箱完全离开货台，进入 IN_TRANSIT"),
    (5.0, "SHELF_ARRIVED", "箱底与目标层板面齐平，等待松爪"),
    (5.4, "RELEASE_COMPLETE", "货箱状态 IN_TRANSIT→ON_SHELF，夹爪恢复开启"),
    (8.0, "RESTOW_COMPLETE", "一次完整取放闭环结束，车上无货"),
]

CARGO_STATES = [
    ("ON_DECK", 0.0, 2.6, "货箱 Lock 在货台，中心 (355,585.5,0) mm，不随爪"),
    ("GRASPED", 2.6, 3.4, "货箱随爪举升，中心 = TCP + (0,80.5,0) mm"),
    ("IN_TRANSIT", 3.4, 5.4, "货箱随爪转运至层位，中心 = TCP + (0,80.5,0) mm"),
    ("ON_SHELF", 5.4, DURATION, "货箱留在层板，中心 (700,h+80.5,0) mm，车上无货"),
]


def phase_at(t):
    for name, a, b, _ in PHASES:
        if t < b - 1e-9 or name == PHASES[-1][0]:
            return name
    return PHASES[-1][0]


def cargo_state_at(t):
    for name, a, b, _ in CARGO_STATES:
        if a - 1e-9 <= t < b - 1e-9:
            return name
    return CARGO_STATES[-1][0]


def interp_frame(t, wp, shelf_center):
    """在关节角空间按 smoothstep 插值，夹爪独立插值，TCP/货箱位姿由 FK 正算。"""
    k = 0
    for i in range(len(wp) - 1):
        if wp[i]["t_s"] - 1e-9 <= t <= wp[i + 1]["t_s"] + 1e-9:
            k = i
            break
    else:
        k = len(wp) - 2
    w0, w1 = wp[k], wp[k + 1]
    span = w1["t_s"] - w0["t_s"]
    u = smoothstep((t - w0["t_s"]) / span) if span > 1e-9 else 1.0
    ang = [w0["absolute_angles_deg"][i] + (w1["absolute_angles_deg"][i] - w0["absolute_angles_deg"][i]) * u
           for i in range(3)]
    jaw = w0["jaw_open_mm"] + (w1["jaw_open_mm"] - w0["jaw_open_mm"]) * u
    state = cargo_state_at(t)
    if state in ("GRASPED", "IN_TRANSIT"):
        elbow, wrist, tcp = fk(ang)
        cargo = [tcp[0], tcp[1] + CARGO_HALF_H, 0.0]
    elif state == "ON_SHELF":
        elbow, wrist, tcp = fk(ang)
        cargo = list(shelf_center)
    else:
        elbow, wrist, tcp = fk(ang)
        cargo = list(DECK_CARGO_CENTER)
    rel = MM.relative_deltas(ang)
    r = math.hypot(wrist[0] - S_W[0], wrist[1] - S_W[1])
    return {
        "t_s": round(t, 2), "phase": phase_at(t),
        "J2_shoulder_abs_deg": round(ang[0], 4), "J3_forearm_abs_deg": round(ang[1], 4),
        "J4_wrist_abs_deg": round(ang[2], 4),
        "J2_delta_from_stow_deg": round(rel[0], 4), "J3_delta_from_stow_deg": round(rel[1], 4),
        "J4_delta_from_stow_deg": round(rel[2], 4),
        "elbow_x_mm": round(elbow[0], 2), "elbow_y_mm": round(elbow[1], 2),
        "wrist_x_mm": round(wrist[0], 2), "wrist_y_mm": round(wrist[1], 2),
        "tcp_x_mm": round(tcp[0], 2), "tcp_y_mm": round(tcp[1], 2),
        "reach_r_mm": round(r, 2),
        "jaw_open_mm": round(jaw, 2), "finger_stroke_per_side_mm": round((JAW_OPEN - jaw) / 2.0, 2),
        "cargo_state": state,
        "cargo_center_x_mm": round(cargo[0], 2), "cargo_center_y_mm": round(cargo[1], 2),
        "cargo_center_z_mm": round(cargo[2], 2),
    }


def layer_variants():
    out = {}
    for row in json.loads(LAYERS.read_text(encoding="utf-8"))["layers"]:
        layer, h = row["layer"], row["shelf_surface_y_mm"]
        wp = build_waypoints(layer, h)
        place = wp[6]
        fr = [interp_frame(round(i / FPS, 2), wp,
                           (SHELF_X, h + CARGO_HALF_H, 0.0)) for i in range(int(DURATION * FPS) + 1)]
        max_r = max(f["reach_r_mm"] for f in fr)
        if max_r > B2.L1 + B2.L2 + 0.02:
            raise RuntimeError("%s 存在超出臂长极限的插值帧 r=%.2f" % (layer, max_r))
        out[layer] = {
            "shelf_surface_y_mm": h,
            "cargo_center_on_shelf_mm": [SHELF_X, h + CARGO_HALF_H, 0.0],
            "place_tcp_mm": place["tool_tcp_mm"],
            "place_absolute_angles_deg": place["absolute_angles_deg"],
            "place_relative_delta_from_stow_deg": place["relative_delta_from_stow_deg"],
            "place_wrist_axis_mm": place["wrist_axis_mm"],
            "place_reach_r_mm": place["reach_r_mm"],
            "reach_margin_mm": place["reach_margin_mm"],
            "all_waypoints_reachable": all(w["reach_r_mm"] <= B2.L1 + B2.L2 for w in wp),
            "all_frames_reachable": True,
            "max_frame_reach_r_mm": round(max_r, 2),
            "frame_reach_margin_mm": round(B2.L1 + B2.L2 - max_r, 2),
            "ik_fk_max_error_mm": max(w["ik_fk_error_mm"] for w in wp),
            "note": "同一时间轴，仅 TRANSFER 终点 TCP.y 换为层板高 %d mm；相位时长不变。" % h,
        }
    return out


def write_csv(frames):
    keys = list(frames[0].keys())
    with CSV.open("w", encoding="utf-8", newline="") as f:
        w = csv.DictWriter(f, fieldnames=keys, lineterminator="\n")
        w.writeheader()
        w.writerows(frames)


def make_figures(frames, wp, layer, h, variants):
    from PIL import Image, ImageDraw
    FONT, FONTB = r"C:\Windows\Fonts\msyh.ttc", r"C:\Windows\Fonts\msyhbd.ttc"
    def font(sz, bold=False):
        from PIL import ImageFont
        return ImageFont.truetype(FONTB if bold else FONT, sz)
    INK, MUTED, BLUE, ORANGE, GREEN = "#111A23", "#5D6C7D", "#155E9E", "#F27A1A", "#0FA77A"
    GRID = "#D6DEE7"

    # ---- 时序图 ----
    W, H = 2200, 1420
    im = Image.new("RGB", (W, H), "#FFFFFF"); d = ImageDraw.Draw(im)
    d.text((60, 28), "成员A · 结构与机构 ｜ AGV-A03-R2 取放闭环动作链（%s，层板 %d mm）" % (layer, h),
           font=font(38, True), fill=INK)
    d.text((62, 82), "运动学规划层：与 Motion 同一套 FK/IK；关节角空间 smoothstep 插值，夹爪独立开合，货箱按状态机跟随/脱离。",
           font=font(19), fill=MUTED)
    L, R, T = 110, 1940, 160
    x = lambda t: L + (R - L) * t / DURATION

    # 相位条
    d.text((60, 128), "相位 / PHASE", font=font(19, True), fill=INK)
    for name, a, b, desc in PHASES:
        c = PHASE_COLORS[name]
        d.rectangle((x(a), T, x(b), T + 46), fill=c)
        d.text((x(a) + 5, T + 12), name, font=font(15, True), fill="#FFFFFF")
    for t in [v[1] for v in PHASES]:
        d.line((x(t), T, x(t), T + 46), fill="#FFFFFF", width=2)

    # 关节角曲线
    y0, y1 = 250, 660
    d.text((60, 216), "世界绝对关节角 / deg（J2 肩 · J3 前臂 · J4 腕）", font=font(19, True), fill=INK)
    a_min, a_max = -100.0, 160.0
    ymap = lambda v: y1 - (v - a_min) / (a_max - a_min) * (y1 - y0)
    for v in (-100, -50, 0, 50, 100, 150):
        d.line((L, ymap(v), R, ymap(v)), fill=GRID, width=1)
        d.text((62, ymap(v) - 10), str(v), font=font(15), fill=MUTED)
    for key, col in (("J2_shoulder_abs_deg", BLUE), ("J3_forearm_abs_deg", ORANGE), ("J4_wrist_abs_deg", GREEN)):
        pts = [(x(f["t_s"]), ymap(f[key])) for f in frames]
        d.line(pts, fill=col, width=4, joint="curve")
    for t in [v[1] for v in PHASES[1:]]:
        d.line((x(t), y0, x(t), y1), fill="#EDF1F5", width=1)
    d.text((R - 330, 220), "━ J2 肩   ━ J3 前臂   ━ J4 腕", font=font(17), fill=MUTED)
    d.text((R - 330, 244), "蓝 / 橙 / 绿", font=font(16), fill=MUTED)

    # 夹爪开口
    c0, c1 = 700, 880
    d.text((60, 678), "夹爪胶垫内侧间距 / mm（380 开启 → 220 闭合，单指 80 mm）", font=font(19, True), fill=INK)
    jmap = lambda v: c1 - (v - 200.0) / 200.0 * (c1 - c0)
    for v in (220, 300, 380):
        d.line((L, jmap(v), R, jmap(v)), fill=GRID, width=1)
        d.text((62, jmap(v) - 10), str(v), font=font(15), fill=MUTED)
    d.line([(x(f["t_s"]), jmap(f["jaw_open_mm"])) for f in frames], fill=ORANGE, width=4, joint="curve")
    for t in [v[1] for v in PHASES[1:]]:
        d.line((x(t), c0, x(t), c1), fill="#EDF1F5", width=1)

    # 货箱状态色带
    s0, s1 = 910, 960
    d.text((60, 892), "货箱状态机 / CARGO STATE", font=font(19, True), fill=INK)
    sc = {"ON_DECK": "#7C8CA0", "GRASPED": ORANGE, "IN_TRANSIT": "#8B5CF6", "ON_SHELF": GREEN}
    for name, a, b, desc in CARGO_STATES:
        d.rectangle((x(a), s0, x(b), s1), fill=sc[name])
        d.text((x(a) + 8, s0 + 13), "%s  %.1f–%.1f s" % (name, a, b), font=font(16, True), fill="#FFFFFF")
    # 时间轴刻度
    for t in range(0, 9):
        d.line((x(t), 960, x(t), 970), fill=INK, width=2)
        d.text((x(t) - 8, 974), "%ds" % t, font=font(16), fill=MUTED)

    # L1–L6 层位表（白底、无交替行阴影）
    ty = 1015
    d.text((60, ty), "L1–L6 层位选择（同一时间轴，仅换 TRANSFER 终点角）", font=font(19, True), fill=INK)
    heads = ["层", "层板高 mm", "放箱腕轴 (x,y) mm", "J2 肩°", "J3 前臂°", "J4 腕°", "臂长 r mm", "放箱余量 mm"]
    xs = [60, 160, 340, 700, 880, 1060, 1240, 1420]
    d.rectangle((50, ty + 36, 1600, ty + 72), fill="#F2F6FA")
    for hx, s in zip(xs, heads):
        d.text((hx, ty + 44), s, font=font(16, True), fill=INK)
    for i, (lay, v) in enumerate(variants.items()):
        yy = ty + 76 + i * 32
        vals = [lay, str(int(v["shelf_surface_y_mm"])),
                "(%.0f, %.0f)" % (v["place_wrist_axis_mm"][0], v["place_wrist_axis_mm"][1]),
                "%.3f" % v["place_absolute_angles_deg"][0], "%.3f" % v["place_absolute_angles_deg"][1],
                "%.0f" % v["place_absolute_angles_deg"][2], "%.2f" % v["place_reach_r_mm"],
                "%.2f" % v["reach_margin_mm"]]
        for hx, s in zip(xs, vals):
            d.text((hx, yy), s, font=font(16), fill=BLUE if lay == layer else INK)
    d.text((1660, ty + 44), "事件 / EVENTS", font=font(19, True), fill=INK)
    for i, (t, ev, desc) in enumerate(EVENTS):
        yy = ty + 82 + i * 52
        d.text((1660, yy), "%.1f s  %s" % (t, ev), font=font(17, True), fill=ORANGE)
        d.text((1660, yy + 24), desc, font=font(14), fill=MUTED)
    d.text((60, 1372), "边界：解析运动学规划层，不驱动 SolidWorks Motion；无接触/摩擦/重力/力控/碰撞求解，货箱在主总装与 Motion 中仍 Lock 在货台。",
           font=font(17), fill=MUTED)
    im.save(SEQ_PNG)

    # ---- 侧视 TCP 轨迹图 ----
    W, H = 2000, 1360
    im = Image.new("RGB", (W, H), "#FFFFFF"); d = ImageDraw.Draw(im)
    d.text((60, 28), "AGV-A03-R2 取放闭环 · 侧视 TCP 轨迹（%s，层板 %d mm）" % (layer, h),
           font=font(38, True), fill=INK)
    d.text((62, 82), "世界坐标 XY 平面（mm）；TCP = 两指指尖中点 = 腕轴 + (50, −497)；轨迹按相位着色，圆点为关键帧。",
           font=font(19), fill=MUTED)
    X0, X1, Y0, Y1 = -950.0, 1000.0, 0.0, 2600.0
    pl, pr, pt, pb = 140, 1500, 140, 1250
    px = lambda v: pl + (v - X0) / (X1 - X0) * (pr - pl)
    py = lambda v: pb - (v - Y0) / (Y1 - Y0) * (pb - pt)
    for v in range(0, 2601, 500):
        d.line((pl, py(v), pr, py(v)), fill=GRID, width=1)
        d.text((92, py(v) - 10), str(v), font=font(15), fill=MUTED)
    for v in range(-900, 1001, 300):
        d.line((px(v), pt, px(v), pb), fill=GRID, width=1)
        d.text((px(v) - 20, pb + 8), str(v), font=font(15), fill=MUTED)
    # 车体 / 货台 / 货箱
    d.rectangle((px(-553), py(490), px(553), py(138)), fill="#E3EAF1", outline="#9BAAB9", width=2)
    d.text((px(-500), py(430)), "车体重载底盘", font=font(17), fill=MUTED)
    d.rectangle((px(210), py(517), px(610), py(420)), fill="#CBD8E4", outline="#7C8CA0", width=2)
    d.text((px(220), py(540)), "货台 400×320", font=font(17), fill=MUTED)
    d.rectangle((px(225), py(666), px(485), py(505)), fill="#C68B5C", outline="#8B5E3C", width=2)
    d.text((px(232), py(690)), "货箱（初始）", font=font(17), fill="#8B5E3C")
    # 层板
    for lay, v in variants.items():
        hh = v["shelf_surface_y_mm"]
        col = ORANGE if lay == layer else "#B9C6D4"
        d.line((px(560), py(hh), px(940), py(hh)), fill=col, width=5 if lay == layer else 2)
        d.text((px(950), py(hh) - 12), "%s %d mm" % (lay, hh), font=font(16), fill=col if lay == layer else MUTED)
    d.text((px(560), py(1950)), "货架层板（x=700 调用基准）", font=font(17), fill=MUTED)
    # 目标货箱位置
    d.rectangle((px(SHELF_X - CARGO_L / 2), py(h + CARGO_H),
                 px(SHELF_X + CARGO_L / 2), py(h)), fill="#C68B5C", outline=ORANGE, width=3)
    d.text((px(SHELF_X - 120), py(h + CARGO_H + 30)), "放箱目标（%s）" % layer, font=font(17, True), fill=ORANGE)
    # TCP 轨迹
    segs = {}
    for f in frames:
        segs.setdefault(f["phase"], []).append((px(f["tcp_x_mm"]), py(f["tcp_y_mm"])))
    for name, pts in segs.items():
        if len(pts) > 1:
            d.line(pts, fill=PHASE_COLORS[name], width=5, joint="curve")
    for i, w in enumerate(wp):
        xx, yy = px(w["tool_tcp_mm"][0]), py(w["tool_tcp_mm"][1])
        d.ellipse((xx - 7, yy - 7, xx + 7, yy + 7), fill="#FFFFFF", outline=INK, width=3)
        d.text((xx + 12, yy - 12), "%.1fs %s" % (w["t_s"], w["phase"]), font=font(15), fill=INK,
               stroke_width=2, stroke_fill="#FFFFFF")
    d.text((1560, 160), "关键帧 / WAYPOINTS", font=font(22, True), fill=INK)
    for i, w in enumerate(wp):
        yy = 205 + i * 62
        d.text((1560, yy), "%.1f s  %s" % (w["t_s"], w["phase"]), font=font(17, True),
               fill=PHASE_COLORS[w["phase"]])
        d.text((1560, yy + 24), "TCP (%.0f, %.0f)  角 %.1f/%.1f/%.0f  爪 %.0f mm" %
               (w["tool_tcp_mm"][0], w["tool_tcp_mm"][1], *w["absolute_angles_deg"], w["jaw_open_mm"]),
               font=font(14), fill=INK)
        d.text((1560, yy + 43), w["note"], font=font(13), fill=MUTED)
    d.text((60, 1300), "边界：轨迹为关节角空间插值的 FK 结果，未做碰撞/干涉/货架实体避让；实际站位变化时 C 须用同一 IK 重算并做路径复核。",
           font=font(17), fill=MUTED)
    im.save(TRAJ_PNG)
    return SEQ_PNG, TRAJ_PNG


def main():
    layer = "L3"
    if "--layer" in sys.argv:
        layer = sys.argv[sys.argv.index("--layer") + 1].upper()
    # 先刷新层位角表，保证闭环与角表同口径
    LAYERS.write_text(json.dumps(MM.build_layer_table(), ensure_ascii=False, indent=2), encoding="utf-8")
    tab = json.loads(LAYERS.read_text(encoding="utf-8"))
    heights = {r["layer"]: r["shelf_surface_y_mm"] for r in tab["layers"]}
    if layer not in heights:
        raise RuntimeError("未知层位 %s（可选 L1..L6）" % layer)
    h = heights[layer]
    wp = build_waypoints(layer, h)
    shelf_center = (SHELF_X, h + CARGO_HALF_H, 0.0)
    frames = [interp_frame(round(i / FPS, 2), wp, shelf_center)
              for i in range(int(DURATION * FPS) + 1)]
    variants = layer_variants()

    # 逐帧一致性校验
    assert len(frames) == 81
    assert all(abs(f["J4_wrist_abs_deg"] + 90.0) < 1e-6 for f in frames)
    assert all(f["reach_r_mm"] <= B2.L1 + B2.L2 + 0.02 for f in frames), "存在超出臂长极限的帧"
    assert all(JAW_CLOSED - 0.01 <= f["jaw_open_mm"] <= JAW_OPEN + 0.01 for f in frames)
    assert abs(frames[26]["jaw_open_mm"] - JAW_CLOSED) < 0.01
    assert abs(frames[54]["jaw_open_mm"] - JAW_OPEN) < 0.01
    assert frames[0]["cargo_state"] == "ON_DECK" and frames[-1]["cargo_state"] == "ON_SHELF"
    assert abs(frames[50]["tcp_y_mm"] - h) < 0.05, "TRANSFER 终点须落在层板面"
    assert abs(frames[54]["cargo_center_y_mm"] - (h + CARGO_HALF_H)) < 0.01

    plan = {
        "robot": "AGV-A03-R2",
        "artifact": "取放闭环动作链（运动学规划层）",
        "source": "scripts/build_r2_pickplace.py；与 build_r2_motion.py 同一 FK/IK 与世界坐标口径",
        "default_layer": layer, "shelf_surface_y_mm": h,
        "duration_s": DURATION, "fps": FPS, "frame_count": len(frames),
        "coordinate_frame": {
            "origin": "地面/车体中线，+X 车头方向，+Y 竖直向上，+Z 车体横向",
            "shoulder_world_xy_mm": list(S_W),
            "upper_arm_mm": B2.L1, "forearm_mm": B2.L2,
            "wrist_world_rotation_deg": 0.0,
            "tool_tcp_definition": "两指指尖中点 = 腕轴 + (%g, %g) mm；J4 恒 −90°，工具恒朝 −Y" % (TOOL_DX, TOOL_DY),
            "jaw_slide_axis": "Z", "jaw_open_inner_mm": JAW_OPEN, "jaw_closed_inner_mm": JAW_CLOSED,
            "finger_stroke_per_side_mm": B2.FINGER_STROKE,
            "cargo_size_mm": [CARGO_L, CARGO_W, CARGO_H],
            "cargo_half_height_mm": CARGO_HALF_H,
        },
        "interpolation": {
            "space": "世界绝对关节角 (J2,J3,J4)，相邻关键帧间 smoothstep(3u²−2u³)，端点速度0",
            "jaw": "夹爪开口独立 smoothstep 插值，与关节角解耦",
            "tcp_and_cargo": "由 FK 正算，不做 TCP 笛卡尔直线插补",
            "note": "与 Motion 的 3 个 AEMRotationalMotor 同构，C 可直接把 J2/J3/J4 绝对角下发给关节模组",
        },
        "phases": [{"phase": n, "start_s": a, "end_s": b, "description": desc}
                   for n, a, b, desc in PHASES],
        "events": [{"t_s": t, "event": e, "detail": d} for t, e, d in EVENTS],
        "cargo_state_machine": [
            {"state": n, "start_s": a, "end_s": b, "rule": d} for n, a, b, d in CARGO_STATES
        ],
        "waypoints": wp,
        "layer_variants": variants,
        "timeline_csv": CSV.name,
        "figures": [SEQ_PNG.name, TRAJ_PNG.name],
        "checks": {
            "all_frames_reachable": True,
            "max_reach_r_mm": round(max(f["reach_r_mm"] for f in frames), 2),
            "arm_reach_limit_mm": B2.L1 + B2.L2,
            "jaw_stroke_matches_design_check": abs((JAW_OPEN - JAW_CLOSED) / 2.0 - B2.FINGER_STROKE) < 1e-6,
            "pick_tip_at_cargo_bottom_mm": PICK_TCP[1],
            "place_tcp_at_shelf_surface_mm": h,
            "cargo_on_shelf_center_mm": [round(v, 2) for v in shelf_center],
            "ik_fk_max_error_mm": max(w["ik_fk_error_mm"] for w in wp),
        },
        "boundary": [
            "这是解析运动学规划层（FK/IK + 相位/状态机），不驱动 SolidWorks Motion；无接触、摩擦、重力、力控、碰撞与货架实体干涉求解。",
            "R2 主总装与 AGV_Cainiao_A03R2_ActionChain.SLDASM 中货箱仍 Lock 在货台，动作链算例只有 STOW↔展开 3 个旋转马达；本闭环是供 C/D 调用的目标角与状态时序，不是已求解的动力学仿真。",
            "抓取/放箱靠 AGV-BIN- 货物码与 RACK- 货架对准码 + 腕部相机视觉闭锁，参数仍为设计标称，实机标定见 AGV-A03R2_相机标定规程.md。",
            "层位站位 x=700 mm 为调用基准；实际站位变化时必须用同一 IK(腕轴x, 腕轴y) 重算角度并复核臂长余量与路径避让。",
            "两指沿 Z 滑动 80 mm/指在总装配合中已验证（design_checks.json → jaw_slide_test），但本闭环未建模夹取力、摩擦系数与箱体质心偏移。",
        ],
        "reproduce": "python scripts/build_r2_pickplace.py [--layer L1..L6]  # 同步刷新 r2_layer_angles.json",
    }
    PLAN.write_text(json.dumps(plan, ensure_ascii=False, indent=2), encoding="utf-8")
    write_csv(frames)
    make_figures(frames, wp, layer, h, variants)
    print("layer", layer, "h", h, "frames", len(frames))
    print("max reach", plan["checks"]["max_reach_r_mm"], "limit", B2.L1 + B2.L2)
    for l, v in variants.items():
        print(" ", l, "place J2/J3", v["place_absolute_angles_deg"][:2], "r", v["place_reach_r_mm"],
              "margin", v["reach_margin_mm"])
    print("outputs:", PLAN.name, CSV.name, SEQ_PNG.name, TRAJ_PNG.name, LAYERS.name)


if __name__ == "__main__":
    main()
