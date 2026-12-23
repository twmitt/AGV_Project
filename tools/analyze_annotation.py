"""分析用户标注图中的手绘黑圈/打叉位置，换算成栅格坐标。"""
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "_deps"))
import cv2
import numpy as np

img = cv2.imread("D:/zuoye/campus_raw.png")
print("图片尺寸(WxH):", img.shape[1], img.shape[0])
H, W = img.shape[:2]

# BGR: 深灰建筑约 (120,108,96); 手绘纯黑接近 (0,0,0)
b, g, r = img[:, :, 0], img[:, :, 1], img[:, :, 2]
dark = (r < 55) & (g < 55) & (b < 55)
ys, xs = np.where(dark)
print("纯黑手绘像素数:", len(xs))
print("包围盒: x[%d..%d] y[%d..%d]" % (xs.min(), xs.max(), ys.min(), ys.max()))

# 栅格几何：PAD=26, CELL=20, size=30（来自 build_campus_map.py）
PAD, CELL, N = 26, 20, 30
def to_cell(px, py):
    return (px - PAD) / CELL, (py - PAD) / CELL

# 把黑点按连通区域聚类（简单网格聚类：按 40px 区块统计）
from collections import Counter
blocks = Counter()
for x, y in zip(xs, ys):
    blocks[(x // 40, y // 40)] += 1
print("\n黑点密集区块(区块40px, 数量>15):")
for (bx, by), cnt in sorted(blocks.items(), key=lambda kv: -kv[1])[:12]:
    if cnt > 15:
        cx, cy = bx * 40 + 20, by * 40 + 20
        gx, gy = to_cell(cx, cy)
        print("  像素中心(%d,%d) 约栅格(%.1f,%.1f) 点数=%d" % (cx, cy, gx, gy, cnt))
