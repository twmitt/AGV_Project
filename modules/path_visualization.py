"""将栅格规划结果绘制为 PNG，供报告和答辩使用。"""
from pathlib import Path

import cv2
import numpy as np


def save_path_image(grid, path, start, goal, output, *, inflated=None, resolution_m=0.1, y_down=False):
    if not grid or not grid[0] or any(len(row) != len(grid[0]) for row in grid):
        raise ValueError("地图必须为非空矩形")
    height, width = len(grid), len(grid[0])
    if inflated is not None and (len(inflated) != height or
                                  any(len(row) != width for row in inflated)):
        raise ValueError("膨胀地图尺寸必须与原地图一致")
    if resolution_m <= 0:
        raise ValueError("分辨率必须为正")
    cell, left, top = 32, 64, 80
    canvas = np.full((top + height * cell + 100, max(700, left + width * cell + 35), 3),
                     248, dtype=np.uint8)

    def center(p):
        x, y = p
        return (left + x * cell + cell // 2, top + (y if y_down else height - 1 - y) * cell + cell // 2)

    for y, row in enumerate(grid):
        for x, value in enumerate(row):
            px, py = left + x * cell, top + (y if y_down else height - 1 - y) * cell
            color = ((65, 72, 84) if value else
                     (152, 205, 255) if inflated is not None and inflated[y][x] else
                     (255, 255, 255))
            cv2.rectangle(canvas, (px, py), (px + cell, py + cell), color, -1)
            cv2.rectangle(canvas, (px, py), (px + cell, py + cell), (222, 225, 230), 1)
    if len(path) > 1:
        points = np.array([center(p) for p in path], dtype=np.int32)
        cv2.polylines(canvas, [points], False, (210, 105, 30), 4, cv2.LINE_AA)
    for p, color in ((start, (70, 160, 45)), (goal, (55, 65, 220))):
        if 0 <= p[0] < width and 0 <= p[1] < height:
            cv2.circle(canvas, center(p), 9, color, -1, cv2.LINE_AA)
            cv2.circle(canvas, center(p), 9, (255, 255, 255), 2, cv2.LINE_AA)
    font = cv2.FONT_HERSHEY_SIMPLEX
    cv2.putText(canvas, "A* PATH PLANNING", (left, 32), font, 0.85, (45, 55, 70), 2, cv2.LINE_AA)
    cv2.putText(canvas, f"{width}x{height} grid | {resolution_m:.2f} m/cell | "
                f"{max(0, len(path)-1) * resolution_m:.2f} m",
                (left, 58), font, 0.48, (75, 85, 100), 1, cv2.LINE_AA)
    for x in range(width):
        if x % 2 == 0 or x == width - 1:
            cv2.putText(canvas, str(x), (center((x, 0))[0] - 7, top + height * cell + 20),
                        font, 0.4, (70, 80, 95), 1, cv2.LINE_AA)
    for y in range(0, height, 2):
        cv2.putText(canvas, str(y), (left - 27, center((0, y))[1] + 5),
                    font, 0.4, (70, 80, 95), 1, cv2.LINE_AA)
    legend_y = top + height * cell + 48
    legend = [(left, (70, 160, 45), "Start"),
              (left + 110, (55, 65, 220), "Goal"),
              (left + 210, (210, 105, 30), "Path"),
              (left + 310, (65, 72, 84), "Obstacle")]
    if inflated is not None:
        legend.append((left + 440, (152, 205, 255), "Inflated"))
    for x, color, label in legend:
        cv2.circle(canvas, (x + 7, legend_y), 6, color, -1, cv2.LINE_AA)
        cv2.putText(canvas, label, (x + 18, legend_y + 5), font, 0.43,
                    (60, 70, 85), 1, cv2.LINE_AA)
    target = Path(output)
    target.parent.mkdir(parents=True, exist_ok=True)
    ok, encoded = cv2.imencode(".png", canvas)
    if not ok:
        raise RuntimeError("PNG 编码失败")
    encoded.tofile(str(target))
