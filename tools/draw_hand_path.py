"""按用户手绘标注核对路径并输出校园配送地图交付图（成员A交付图）。

严格遵循 config/hand_path.json 的手绘原始格与连续有序路径，不修改地图几何；
把贴膨胀安全带的手绘格明确标为禁行，并叠加膨胀地图上的 A* 正式安全路线。
底图/build/inflate 全部来自成员A正式模块 modules.campus_map。
运行：python tools/draw_hand_path.py
"""
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from modules import campus_map as cm                       # noqa: E402
from modules.astar import astar_plan                       # noqa: E402
from tools.build_campus_map import Canvas, draw, COLORS, PAD, CELL, px  # noqa: E402

BLOCKED_MARK = (200, 48, 48)   # 手绘贴膨胀带的禁行格标记（深红小框）


def main():
    cfg = cm.load_config()
    n = cfg["size"]
    surf = cm.build_surface(cfg)
    inf = cm.inflate_map()                 # 用 parameters.json 的 R
    start, goal, ordered, cells = cm.load_hand_path()

    raw = cm.load_map()
    safe_hand = [p for p in ordered if inf[p[1]][p[0]] == 0]
    bubble_hand = [p for p in ordered if inf[p[1]][p[0]] != 0]
    astar_path = astar_plan(inf, start, goal)
    assert all(inf[y][x] == 0 for x, y in astar_path), "A* 路线不得进入膨胀带"

    W = H = PAD * 2 + CELL * n
    c = Canvas(W, H)
    # 橙色圆点 = A* 正式可行驶路线（0 贴带）
    draw(c, surf, cfg, infl_grid=inf, path=astar_path)
    # 深红小框 = 手绘原线中落在膨胀安全带内的禁行格
    for (x, y) in bubble_hand:
        x0, y0 = px(x, y)
        c.frame(x0 + 4, y0 + 4, x0 + CELL - 4, y0 + CELL - 4, BLOCKED_MARK, t=2)
    c.save(ROOT / "outputs" / "campus_hand_path.png")

    sg = cm.check_start_goal()
    hp = cm.check_hand_path()
    ct = cm.check_path_continuity()
    lines = [
        "西邮雁塔校区 · 校园末端配送地图（手绘核对与 A* 正式路线版）",
        "=" * 52,
        f"栅格规模：{n}x{n}（对应 {n * cfg['resolution_m']:.1f}m x {n * cfg['resolution_m']:.1f}m）",
        f"起点：{cfg['start_label']} {start}  膨胀后可通行={sg['start_passable']}",
        f"终点：{cfg['goal_label']} {goal}  膨胀后可通行={sg['goal_passable']}",
        f"膨胀半径 R={cm.load_parameters()['inflation_radius_cells']} 格（=0.10m）",
        f"原始障碍格：{sum(v for row in raw for v in row)}",
        f"膨胀后禁行格：{sum(v for row in inf for v in row)}",
        "",
        "【手绘路径核对结果】",
        f"手绘原始格数：{hp['original_cells']}  连续有序(原始手绘)格数：{hp['ordered_cells']}",
        f"  起点正确={ct['start_ok']}  终点正确={ct['goal_ok']}  断点数={ct['gap_count']}  全在原始格内={ct['in_original_set']}",
        f"  压到建筑：{hp['on_building']}  贴膨胀安全带：{hp['on_bubble']}  完全可通行：{hp['fully_passable']}",
        f"  未纳入的12格为手绘弓字形分叉支路，已登记在 hand_path.json 的 excluded_cells。",
        "",
        "【贴膨胀带原因与处理】",
        f"  手绘黑线沿 x=9 竖段紧贴 x=8 的居民区/建筑/操场；R=1 膨胀后 x=9 全为安全带，",
        f"  仅 x=10 为 1 格宽安全通道，且 (10,12) 与 (11,11) 只对角相邻（4邻域禁切角），",
        f"  手绘走廊在膨胀约束下无法连通，安全绕行需 42 步，等同绕行校园底部与东侧。",
        f"  因此不把手绘贴带格当作行驶路径：图中深红框标出 {len(bubble_hand)} 个禁行格，",
        f"  橙色圆点改为 A* 正式安全路线（{len(astar_path)} 点、贴带 0、压建筑 0）；",
        "  手绘 40 点原始有序数据仍完整保留在 config/hand_path.json 供核对。",
        "",
        "【尺寸依据声明】",
        "  本图为 30x30 格 x 0.10m/格 = 3.0m x 3.0m 的简化仿真场景；",
        "  不构成对校园真实距离的还原，如需按真实尺寸须另附比例尺与尺寸依据。",
        "",
        "颜色：浅绿=校园 白灰=居民区/校外 深灰=建筑 橙=操场 浅红=膨胀安全带",
        "      橙点=A*正式安全路线 深红框=手绘贴带禁行格 蓝块=南门起点 绿块=快递站终点",
    ]
    txt = "\n".join(lines)
    (ROOT / "outputs" / "campus_hand_path_report.txt").write_text(txt, encoding="utf-8")
    print(txt)


if __name__ == "__main__":
    main()
