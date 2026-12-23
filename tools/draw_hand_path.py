"""按用户手绘标注的起点/终点/路径生成最终校园配送地图（成员A交付图）。

严格遵循 config/hand_path.json（用户手绘的黑线），不自动重规划、不改建筑。
底图/build/inflate 全部来自成员A正式模块 modules.campus_map。
运行：python tools/draw_hand_path.py
"""
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from modules import campus_map as cm                       # noqa: E402
from tools.build_campus_map import Canvas, draw, COLORS, PAD, CELL  # noqa: E402


def main():
    cfg = cm.load_config()
    n = cfg["size"]
    surf = cm.build_surface(cfg)
    inf = cm.inflate_map()                 # 用 parameters.json 的 R
    start, goal, ordered, cells = cm.load_hand_path()

    W = H = PAD * 2 + CELL * n
    raw = cm.load_map()
    # 手绘路径只画落在可通行区的格；冲突格单独统计、不改路径
    passable = [p for p in ordered if raw[p[1]][p[0]] == 0]
    c = Canvas(W, H)
    draw(c, surf, cfg, infl_grid=inf, path=passable)
    c.save(ROOT / "outputs" / "campus_hand_path.png")

    sg = cm.check_start_goal()
    hp = cm.check_hand_path()
    ct = cm.check_path_continuity()
    lines = [
        "西邮雁塔校区 · 校园末端配送地图（用户手绘路径版）",
        "=" * 52,
        f"栅格规模：{n}x{n}（对应 {n * cfg['resolution_m']:.1f}m x {n * cfg['resolution_m']:.1f}m）",
        f"起点：{cfg['start_label']} {start}  膨胀后可通行={sg['start_passable']}",
        f"终点：{cfg['goal_label']} {goal}  膨胀后可通行={sg['goal_passable']}",
        f"膨胀半径 R={cm.load_parameters()['inflation_radius_cells']} 格（=0.10m）",
        f"原始障碍格：{sum(v for row in raw for v in row)}",
        f"膨胀后禁行格：{sum(v for row in inf for v in row)}",
        "",
        "【手绘路径核对结果】",
        f"手绘原始格数：{hp['original_cells']}  实际行驶(连续有序)格数：{hp['ordered_cells']}",
        f"  起点正确={ct['start_ok']}  终点正确={ct['goal_ok']}  断点数={ct['gap_count']}  全在原始格内={ct['in_original_set']}",
        f"  压到建筑：{hp['on_building']}  贴膨胀安全带：{hp['on_bubble']}  完全可通行：{hp['fully_passable']}",
        f"  未纳入的12格为手绘弓字形分叉支路，已登记在 hand_path.json 的 excluded_cells。",
        "",
        "【尺寸依据声明】",
        "  本图为 30x30 格 x 0.10m/格 = 3.0m x 3.0m 的简化仿真场景；",
        "  不构成对校园真实距离的还原，如需按真实尺寸须另附比例尺与尺寸依据。",
        "",
        "说明：行驶路径取自 config/hand_path.json 的 ordered_path（图搜索核对、逐格连续、终点收尾）；",
        "      橙色点只画可通行部分，冲突已在上方如实统计。",
        "颜色：浅绿=校园 白灰=居民区/校外 深灰=建筑 橙=操场 浅红=膨胀带",
        "      橙点=行驶路径 蓝块=快递站起点 绿块=南门终点",
    ]
    txt = "\n".join(lines)
    (ROOT / "outputs" / "campus_hand_path_report.txt").write_text(txt, encoding="utf-8")
    print(txt)


if __name__ == "__main__":
    main()
