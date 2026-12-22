"""精确读取用户手绘图：黑线路径、黑圈终点、绿圈起点、绿色涂鸦。"""
import sys
from pathlib import Path
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "_deps"))
import cv2
import numpy as np

img = cv2.imread("D:/zuoye/campus_raw.png")
H, W = img.shape[:2]
b, g, r = img[:, :, 0], img[:, :, 1], img[:, :, 2]
PAD, CELL = 26, 20
def gs(px): return (px - PAD) / CELL
def gp(v):  return int(round(v * CELL + PAD))

black = (r < 55) & (g < 55) & (b < 55)
green = (g > 150) & (r < 120) & (b < 120)   # 手绘荧光绿/起点块

print("=== 黑色路径：逐行 x 范围（每10px采样，只打印有黑线的行）===")
for y in range(0, H, 10):
    xs = np.where(black[y])[0]
    if len(xs) > 3:
        print("y=%3d(栅%5.1f)  x[%3d..%3d] 栅[%5.1f..%5.1f]  n=%d" %
              (y, gs(y), xs.min(), xs.max(), gs(xs.min()), gs(xs.max()), len(xs)))

print("\n=== 黑色路径：逐列 y 范围（每10px采样）===")
for x in range(0, W, 10):
    ys = np.where(black[:, x])[0]
    if len(ys) > 3:
        print("x=%3d(栅%5.1f)  y[%3d..%3d] 栅[%5.1f..%5.1f]  n=%d" %
              (x, gs(x), ys.min(), ys.max(), gs(ys.min()), gs(ys.max()), len(ys)))

ys, xs = np.where(green)
print("\n=== 手绘绿色像素包围盒 ===")
print("x[%d..%d] y[%d..%d] -> 栅格 x[%.1f..%.1f] y[%.1f..%.1f] 共%d点" %
      (xs.min(), xs.max(), ys.min(), ys.max(),
       gs(xs.min()), gs(xs.max()), gs(ys.min()), gs(ys.max()), len(xs)))
from collections import Counter
blk = Counter()
for x, y in zip(xs, ys):
    blk[(x // 40, y // 40)] += 1
print("绿色密集区块(40px):")
for (bx, by), c in sorted(blk.items(), key=lambda kv: -kv[1])[:8]:
    if c > 20:
        print("  栅格(%.1f,%.1f) n=%d" % (gs(bx*40+20), gs(by*40+20), c))
