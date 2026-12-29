"""圆形折叠车身沿线段的静态栅格碰撞检查，坐标单位为米。"""
import math


def _point_segment_distance(px, py, ax, ay, bx, by):
    dx, dy = bx - ax, by - ay
    length2 = dx * dx + dy * dy
    t = max(0.0, min(1.0, ((px-ax)*dx + (py-ay)*dy) / length2)) if length2 else 0.0
    return math.hypot(px - ax - t*dx, py - ay - t*dy)


def _segment_box_distance(ax, ay, bx, by, x0, y0, x1, y1):
    # 先检查线段与矩形是否相交。
    lo, hi = 0.0, 1.0
    for a, d, lower, upper in ((ax, bx-ax, x0, x1), (ay, by-ay, y0, y1)):
        if abs(d) < 1e-12:
            if a < lower or a > upper:
                break
        else:
            t0, t1 = sorted(((lower-a)/d, (upper-a)/d))
            lo, hi = max(lo, t0), min(hi, t1)
            if lo > hi:
                break
    else:
        return 0.0

    def point_box(x, y):
        return math.hypot(max(x0-x, 0, x-x1), max(y0-y, 0, y-y1))

    return min(point_box(ax, ay), point_box(bx, by),
               *(_point_segment_distance(x, y, ax, ay, bx, by)
                 for x in (x0, x1) for y in (y0, y1)))


def swept_circle_clear(grid, resolution, radius, a, b):
    """检查中心线段扫过的圆盘与原始障碍格、地图边界是否相交。

    grid 的行沿世界 +y 增长。a、b 为具有 x_m/y_m 的位姿或轨迹点。
    """
    if not grid or not grid[0] or resolution <= 0 or radius < 0:
        raise ValueError("地图、分辨率或半径无效")
    ax, ay, bx, by = a.x_m, a.y_m, b.x_m, b.y_m
    width, height = len(grid[0]), len(grid)
    if (min(ax, bx)-radius < 0 or min(ay, by)-radius < 0
            or max(ax, bx)+radius > width*resolution
            or max(ay, by)+radius > height*resolution):
        return False
    x0 = max(0, math.floor((min(ax, bx)-radius)/resolution))
    x1 = min(width-1, math.floor((max(ax, bx)+radius)/resolution))
    y0 = max(0, math.floor((min(ay, by)-radius)/resolution))
    y1 = min(height-1, math.floor((max(ay, by)+radius)/resolution))
    for y in range(y0, y1+1):
        for x in range(x0, x1+1):
            if grid[y][x] and _segment_box_distance(
                    ax, ay, bx, by, x*resolution, y*resolution,
                    (x+1)*resolution, (y+1)*resolution) <= radius + 1e-9:
                return False
    return True
