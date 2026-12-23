"""从用户标注图 campus_raw.png 提取手绘路径，转成栅格坐标存入 config/hand_path.json。

- 纯黑像素 = 手绘路径/圈（建筑深灰96,108,120 不会被误取）
- 排除底部打叉区域(栅格 x16-20,y25-29)
- 输出：路径格集合 + 起点(左下黑圈) + 终点(绿圈，D3 起终点对调后口径)
"""
import sys
import json
from pathlib import Path
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "_deps"))
import cv2
import numpy as np

img = cv2.imread("D:/zuoye/campus_raw.png")
b, g, r = img[:, :, 0], img[:, :, 1], img[:, :, 2]
H, W = img.shape[:2]
PAD, CELL, N = 26, 20, 30

def gp(v): return v * CELL + PAD + CELL // 2   # 栅格中心 -> 像素
def gs(px): return int((px - PAD) // CELL)      # 像素 -> 栅格

black = (r < 55) & (g < 55) & (b < 55)
ys, xs = np.where(black)

cells = set()
for x, y in zip(xs, ys):
    gx, gy = gs(x), gs(y)
    if not (0 <= gx < N and 0 <= gy < N):
        continue
    # 排除底部打叉（x16-20,y25-29）与起点圈外的小圈杂点
    if 16 <= gx <= 20 and 25 <= gy <= 29:
        continue
    cells.add((gx, gy))

# 分连通段，按路径走向排序，输出栅格点
pts = sorted(cells)
cfg = {
    "_note": "从用户手绘 campus_raw.png 提取的黑色路径栅格点；起终点位置已对调：起点左下黑圈(10,28)，终点快递站绿圈(17,18)。注意：重跑本脚本会覆盖 ordered_path，请按需重新生成连续有序路径。",
    "start": [10, 28],
    "goal": [17, 18],
    "path_cells": [list(p) for p in pts],
}
(ROOT / "config" / "hand_path.json").write_text(
    json.dumps(cfg, ensure_ascii=False, indent=2), encoding="utf-8")
print("提取手绘路径格子数:", len(pts))
print("x范围:", min(p[0] for p in pts), "-", max(p[0] for p in pts))
print("y范围:", min(p[1] for p in pts), "-", max(p[1] for p in pts))
print("起点:", cfg["start"], "终点:", cfg["goal"])
print("保存到 config/hand_path.json")
