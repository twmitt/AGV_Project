"""成员A：用 SolidWorks 2022 COM 按 agv_params.csv 生成方形 AGV 小车零件与 STEP。

这是附加材料，不改变已冻结的 A 交付口径（参数表 + Python STEP + 运动学校核）。
关键尺寸全部来自 tools/agv_params.csv（单位 mm）：
  外接圆半径上限 100 / 整车高 120 / 驱动轮径 60 / 轮距 160。
结构造型：方形底盘 + 外露左右驱动轮与轮架 + 前万向轮 + 载货上壳 + 顶部包裹箱
          + 车头防撞条 + 激光雷达，共 10 个独立实体。

运行（需本机安装并激活 SolidWorks 2022 + pywin32）：
    python tools/solidworks_build_agv.py
"""
import csv
import sys
from pathlib import Path

import win32com.client

ROOT = Path(__file__).resolve().parents[1]
PARAMS = Path(__file__).resolve().parent / "agv_params.csv"
OUT_DIR = ROOT / "outputs"
PART_FILE = OUT_DIR / "agv_solidworks.SLDPRT"
STEP_FILE = OUT_DIR / "agv_solidworks.step"
TPL = r"C:\ProgramData\SOLIDWORKS\SOLIDWORKS 2022\templates\gb_part.prtdot"

mm = 0.001                  # 参数表(m) -> SolidWorks 草图(m)；结构常数以 mm 计
SW_ENDCOND_BLIND = 0
SW_START_SKETCHPLANE = 0
SW_START_OFFSET = 3
SW_SAVEAS_CURRENT = 0
SW_SAVEAS_SILENT = 1


def call(obj, name, *args):
    """SolidWorks COM 类型库无法被 pywin32 自动缓存，显式标记方法避免被误判为属性。"""
    if hasattr(obj, "_FlagAsMethod"):
        obj._FlagAsMethod(name)
    return getattr(obj, name)(*args)


def load_params():
    vals = {}
    with open(PARAMS, encoding="utf-8-sig", newline="") as f:
        for row in csv.DictReader(line for line in f if not line.startswith("#")):
            vals[row["key"]] = float(row["value"])
    return vals


def find_planes(doc):
    """按中文特征名定位基准面：上视= XZ平面(沿Y拉伸)，前视= XY平面(沿Z拉伸)。"""
    planes = {}
    f = call(doc, "FirstFeature")
    while f is not None:
        if call(f, "GetTypeName2") == "RefPlane":
            name = call(f, "Name")
            if "上视" in name:
                planes["top"] = f
            elif "前视" in name:
                planes["front"] = f
            elif "右视" in name:
                planes["right"] = f
        f = call(f, "GetNextFeature")
    assert {"top", "front"}.issubset(planes), f"基准面定位失败: {list(planes)}"
    return planes


def _extrude(doc, plane, draw_fn, depth_m, start_offset_m=0.0, name="Body"):
    assert call(plane, "Select2", False, 0), "选中基准面失败"
    sm = call(doc, "SketchManager")
    sm.AddToDB = True                      # 关闭交互捕捉，按精确坐标建草图
    call(sm, "InsertSketch", True)
    assert draw_fn(sm) is not None, f"草图绘制失败: {name}"
    call(sm, "InsertSketch", True)
    sm.AddToDB = False

    fm = call(doc, "FeatureManager")
    t0 = SW_START_OFFSET if abs(start_offset_m) > 1e-9 else SW_START_SKETCHPLANE
    feat = call(fm, "FeatureExtrusion2",
                True, False, False,
                SW_ENDCOND_BLIND, SW_ENDCOND_BLIND,
                depth_m, 0.0,
                False, False, False, False,
                0.0, 0.0,
                False, False, False, False,
                False, True, True,
                t0, start_offset_m, False)
    assert feat is not None, f"拉伸失败: {name}"
    feat.Name = name
    print(f"  + {name:16s} depth={depth_m*1000:6.1f}mm  offset={start_offset_m*1000:7.1f}mm")
    return feat


def draw_rect(sm, x1, z1, x2, z2):
    """用四条直线画封闭矩形（传米），比 CreateCenterRectangle 更稳定。"""
    pts = [(x1, z1), (x2, z1), (x2, z2), (x1, z2)]
    for a, b in zip(pts, pts[1:] + pts[:1]):
        if call(sm, "CreateLine", a[0], a[1], 0.0, b[0], b[1], 0.0) is None:
            return None
    return True


def extrude_rect(doc, plane, cx, cz, half_x, half_z, depth_m, start_offset_m, name):
    """矩形拉伸（上视基准面，沿车身高度 Y 方向）。"""
    def draw(sm):
        return draw_rect(sm, (cx - half_x) * mm, (cz - half_z) * mm,
                         (cx + half_x) * mm, (cz + half_z) * mm)
    return _extrude(doc, plane, draw, depth_m, start_offset_m, name)


def extrude_circle(doc, plane, cx, cy, radius_m, depth_m, start_offset_m, name):
    """圆草图拉伸：在 top 平面沿 Y，在 front 平面沿 Z。"""
    def draw(sm):
        return call(sm, "CreateCircle", cx, cy, 0.0, cx + radius_m, cy, 0.0)
    return _extrude(doc, plane, draw, depth_m, start_offset_m, name)


def box_mm(doc):
    return [round(v * 1000.0, 2) for v in call(doc, "GetPartBox", True)]


def main():
    p = load_params()
    mm = 0.001
    R_GEOM = p["robot_radius"] * 1000.0          # 100 mm 外接圆半径上限
    H = p["vehicle_height"] * 1000.0             # 120 mm 整车高
    WHEEL_R = p["wheel_diameter"] * 1000.0 / 2.0 # 30 mm 驱动轮半径
    HALF_WB = p["wheelbase"] * 1000.0 / 2.0      # 80 mm 半轮距

    # 结构设计尺寸（mm）：均在 R_GEOM 与 H 约束内
    chassis_half = 70.0        # 方形底盘 140x140，四角外接圆半径 98.99 <= 100
    chassis_y0, chassis_h = 60.0, 18.0
    shell_half = 60.0          # 载货上壳 120x120
    shell_y0, shell_h = 78.0, 30.0
    port_half = 30.0           # 顶部包裹箱/投递口 60x60
    port_y0, port_h = 108.0, 12.0
    wheel_w = 15.0             # 驱动轮宽
    caster_r, caster_w = 15.0, 10.0
    bracket_y0, bracket_h = 25.0, 35.0
    lidar_r, lidar_h = 12.0, 18.0
    bumper_x0, bumper_w = 66.0, 8.0

    OUT_DIR.mkdir(exist_ok=True)
    sw = win32com.client.Dispatch("SldWorks.Application")
    sw.Visible = True
    print("SolidWorks 版本:", call(sw, "RevisionNumber"))
    try:
        call(sw, "CloseDoc", PART_FILE.name)
    except Exception:
        pass
    doc = call(sw, "NewDocument", TPL, 0, 0, 0)
    assert doc is not None, "新建零件失败，检查模板: " + TPL
    planes = find_planes(doc)

    # 1) 方形底盘（抬到轮顶之上，让轮子完整露出）
    extrude_rect(doc, planes["top"], 0, 0, chassis_half, chassis_half,
                 chassis_h * mm, chassis_y0 * mm, "Chassis")
    # 2) 左右驱动轮（轴沿 Z，轮心在 z=±HALF_WB，轮底 Y=0 接地）
    extrude_circle(doc, planes["front"], 0, WHEEL_R * mm, WHEEL_R * mm,
                   wheel_w * mm, (-HALF_WB - wheel_w / 2.0) * mm, "WheelLeft")
    extrude_circle(doc, planes["front"], 0, WHEEL_R * mm, WHEEL_R * mm,
                   wheel_w * mm, (HALF_WB - wheel_w / 2.0) * mm, "WheelRight")
    # 3) 前万向轮（x=55，Y 0~30）
    extrude_circle(doc, planes["front"], 55.0 * mm, caster_r * mm, caster_r * mm,
                   caster_w * mm, -caster_w / 2.0 * mm, "Caster")
    # 4) 左右轮架（连接底盘底面 Y=60 到轮心高度）
    # 上视基准面草图 v 轴与世界 Z 轴反向：左侧支架(世界Z<0)取正 v，右侧取负 v
    _extrude(doc, planes["top"],
             lambda sm: draw_rect(sm, -20.0 * mm, (chassis_half - 5.0) * mm,
                                  20.0 * mm, (HALF_WB - wheel_w / 2.0) * mm),
             bracket_h * mm, bracket_y0 * mm, "BracketLeft")
    _extrude(doc, planes["top"],
             lambda sm: draw_rect(sm, -20.0 * mm, (-HALF_WB + wheel_w / 2.0) * mm,
                                  20.0 * mm, (-chassis_half + 5.0) * mm),
             bracket_h * mm, bracket_y0 * mm, "BracketRight")
    # 5) 载货上壳 + 顶部包裹箱
    extrude_rect(doc, planes["top"], 0, 0, shell_half, shell_half,
                 shell_h * mm, shell_y0 * mm, "CargoShell")
    extrude_rect(doc, planes["top"], 0, 0, port_half, port_half,
                 port_h * mm, port_y0 * mm, "DeliveryBox")
    # 6) 车头激光雷达 + 前防撞条
    extrude_circle(doc, planes["top"], 65.0 * mm, 0, lidar_r * mm,
                   lidar_h * mm, shell_y0 * mm, "Lidar")
    extrude_rect(doc, planes["top"], bumper_x0 + bumper_w / 2.0, 0,
                 bumper_w / 2.0, 55.0,
                 10.0 * mm, chassis_y0 * mm, "FrontBumper")

    print("整体包围盒(mm):", box_mm(doc))

    # 尺寸与包络核验
    bodies = call(doc, "GetBodies2", 0, True)
    boxes = {}
    for b in bodies:
        box = [round(v * 1000.0, 2) for v in call(b, "GetBodyBox")]
        boxes[b.Name] = box
        print(f"  {b.Name:14s} {box}")
    assert len(boxes) == 10, f"实体数应为 10，实际 {len(boxes)}"
    assert abs(boxes["DeliveryBox"][4] - H) < 0.01, "整车高度不符"
    assert abs((boxes["WheelLeft"][4] - boxes["WheelLeft"][1]) - 2 * WHEEL_R) < 0.01, "驱动轮直径不符"
    zl = (boxes["WheelLeft"][2] + boxes["WheelLeft"][5]) / 2.0
    zr = (boxes["WheelRight"][2] + boxes["WheelRight"][5]) / 2.0
    assert abs(abs(zr - zl) - 2 * HALF_WB) < 0.01, f"轮距不符: {abs(zr - zl)}"
    # 外接圆半径：所有实体 XY(实际为 X-Z 平面)顶点到原点距离 <= R_GEOM
    max_r = 0.0
    for name, b in boxes.items():
        for x in (b[0], b[3]):
            for z in (b[2], b[5]):
                max_r = max(max_r, (x * x + z * z) ** 0.5)
    assert max_r <= R_GEOM + 0.01, f"外接圆半径超限: {max_r:.2f} > {R_GEOM}"
    print(f"核验通过：10 个实体 / 总高 {H:.0f}mm / 轮距 {2*HALF_WB:.0f}mm / "
          f"轮径 {2*WHEEL_R:.0f}mm / 包络外接圆半径 {max_r:.2f}mm <= {R_GEOM:.0f}mm")

    ok = call(doc, "SaveAs3", str(PART_FILE), SW_SAVEAS_CURRENT, SW_SAVEAS_SILENT)
    print("保存 SLDPRT:", PART_FILE, "结果=", ok)
    ok = call(doc, "SaveAs3", str(STEP_FILE), SW_SAVEAS_CURRENT, SW_SAVEAS_SILENT)
    print("导出 STEP:", STEP_FILE, "结果=", ok)


if __name__ == "__main__":
    main()
