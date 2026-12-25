"""使用 A 的菜鸟驿站室内地表配色，叠加 D 的蓝色规划路线。"""
from pathlib import Path

import cv2
import numpy as np


def save_station_path_image(path, output, *, show_inflation=True):
    """室内驿站地图按 A 的图像坐标显示，路径点仍为 (x, y) 栅格坐标。"""
    from . import station_map
    from tools.build_station_map import Canvas, draw, PAD, CELL, COLORS

    cfg = station_map.load_config()
    surface = station_map.build_surface(cfg)
    inflated = station_map.inflate_map() if show_inflation else None
    n = len(surface)
    canvas = Canvas(PAD * 2 + CELL * n, PAD * 2 + CELL * n)
    draw(canvas, surface, cfg, infl_grid=inflated)
    rgb = np.frombuffer(canvas.buf, dtype=np.uint8).reshape(canvas.h, canvas.w, 3).copy()

    def center(point):
        x, y = point
        return (PAD + x * CELL + CELL // 2, PAD + y * CELL + CELL // 2)

    if any(not (0 <= x < n and 0 <= y < n) for x, y in path):
        raise ValueError("路径点超出室内驿站地图")
    if len(path) > 1:
        points = np.asarray([center(p) for p in path], dtype=np.int32)
        cv2.polylines(rgb, [points], False, (30, 105, 210), 4, cv2.LINE_AA)
    for point, color in ((cfg["start"], COLORS["start"]), (cfg["goal"], COLORS["goal"])):
        cv2.circle(rgb, center(point), 7, color, -1, cv2.LINE_AA)
        cv2.circle(rgb, center(point), 7, (255, 255, 255), 1, cv2.LINE_AA)

    bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
    bgr = cv2.copyMakeBorder(bgr, 54, 76, 0, 0, cv2.BORDER_CONSTANT, value=(245, 245, 245))
    font = cv2.FONT_HERSHEY_SIMPLEX
    cv2.putText(bgr, "Cainiao Station (Indoor) | A* route", (PAD, 32), font, 0.72, (55, 55, 55), 2, cv2.LINE_AA)
    legend = [("Floor", "floor"), ("Shelf/Desk", "building"), ("Packing", "sport"),
              ("Inflated", "inflate"), ("A* route", "route"), ("Start", "start"), ("Goal", "goal")]
    x = PAD
    for i, (label, key) in enumerate(legend):
        row, col = divmod(i, 4)
        lx, ly = x + col * 145, bgr.shape[0] - 48 + row * 25
        color = (30, 105, 210) if key == "route" else COLORS[key]
        cv2.rectangle(bgr, (lx, ly - 10), (lx + 12, ly + 2), tuple(reversed(color)), -1)
        cv2.putText(bgr, label, (lx + 18, ly + 2), font, 0.42, (55, 55, 55), 1, cv2.LINE_AA)
    target = Path(output)
    target.parent.mkdir(parents=True, exist_ok=True)
    ok, encoded = cv2.imencode(".png", bgr)
    if not ok:
        raise RuntimeError("PNG 编码失败")
    encoded.tofile(str(target))
