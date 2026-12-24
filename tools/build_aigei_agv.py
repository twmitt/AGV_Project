"""成员A：把爱给网 AGV 外观 STL 按 agv_params.csv 缩放到合规尺寸，

并与参数化驱动轮/万向轮/轮架/雷达/防撞条组合，输出：
  outputs/agv_aigei_combo.stl   （二进制 STL，外观与展示用）
  outputs/agv_aigei_combo.step  （STEP AP214 三角面片实体，供 SolidWorks 打开）
  outputs/agv_aigei_views.png   （彩色三视角渲染图）

来源：D:/zuoye/AGV小车4_爱给网_aigei_com.zip 内
      uploads_files_4848948_1. AGV Trolley Carton.stl（爱给网编号 4848948）
参数来源：tools/agv_params.csv（唯一数据源）
"""
import csv
import re
import struct
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "_deps"))
import numpy as np  # noqa: E402
from PIL import Image, ImageDraw  # noqa: E402

SRC_STL = ROOT / "outputs" / "aigei_source" / "AGV_Trolley_Carton.stl"
PARAMS = Path(__file__).resolve().parent / "agv_params.csv"
OUT_STL = ROOT / "outputs" / "agv_aigei_combo.stl"
OUT_STEP = ROOT / "outputs" / "agv_aigei_combo.step"
OUT_PNG = ROOT / "outputs" / "agv_aigei_views.png"

GRID_MM = 1.0  # 顶点聚类精度，兼顾外观与 STEP 体积


def load_params():
    vals = {}
    with open(PARAMS, encoding="utf-8-sig", newline="") as f:
        for row in csv.DictReader(line for line in f if not line.startswith("#")):
            vals[row["key"]] = float(row["value"])
    return vals


def cylinder_y(radius, y0, y1, cx, cz, segs=36):
    """轴沿 Y 的圆柱（车头激光雷达）。"""
    tris = []
    for i in range(segs):
        a0, a1 = 2 * np.pi * i / segs, 2 * np.pi * (i + 1) / segs
        p00 = (cx + radius * np.cos(a0), y0, cz + radius * np.sin(a0))
        p10 = (cx + radius * np.cos(a1), y0, cz + radius * np.sin(a1))
        p01 = (cx + radius * np.cos(a0), y1, cz + radius * np.sin(a0))
        p11 = (cx + radius * np.cos(a1), y1, cz + radius * np.sin(a1))
        c0, c1 = (cx, y0, cz), (cx, y1, cz)
        tris.extend([(p00, p10, p11), (p00, p11, p01),
                     (c0, p10, p00), (c1, p01, p11)])
    return tris


def cylinder_z(radius, z0, z1, cx, cy, segs=36):
    """轴沿 Z 的圆柱（驱动轮 / 万向轮，轮底在 y=cy-radius）。"""
    tris = []
    for i in range(segs):
        a0, a1 = 2 * np.pi * i / segs, 2 * np.pi * (i + 1) / segs
        p00 = (cx + radius * np.cos(a0), cy + radius * np.sin(a0), z0)
        p10 = (cx + radius * np.cos(a1), cy + radius * np.sin(a1), z0)
        p01 = (cx + radius * np.cos(a0), cy + radius * np.sin(a0), z1)
        p11 = (cx + radius * np.cos(a1), cy + radius * np.sin(a1), z1)
        c0, c1 = (cx, cy, z0), (cx, cy, z1)
        tris.extend([(p00, p10, p11), (p00, p11, p01),
                     (c0, p10, p00), (c1, p01, p11)])
    return tris


def box(x0, x1, y0, y1, z0, z1):
    v = [(x0, y0, z0), (x1, y0, z0), (x1, y0, z1), (x0, y0, z1),
         (x0, y1, z0), (x1, y1, z0), (x1, y1, z1), (x0, y1, z1)]
    quads = [(0, 3, 2, 1), (4, 5, 6, 7), (0, 1, 5, 4),
             (2, 3, 7, 6), (1, 2, 6, 5), (3, 0, 4, 7)]
    return [(v[a], v[b], v[c]) for a, b, c, d in quads] + \
           [(v[a], v[c], v[d]) for a, b, c, d in quads]


def build_meshes():
    p = load_params()
    R_GEOM = p["robot_radius"] * 1000.0
    H = p["vehicle_height"] * 1000.0
    WHEEL_R = p["wheel_diameter"] * 1000.0 / 2.0
    HALF_WB = p["wheelbase"] * 1000.0 / 2.0

    # 1) 爱给网车体：等比缩放到总高 120mm，STL 坐标 (x,y,z) -> (X=x,Y=z高,Z=y宽)
    s = SRC_STL.read_text(encoding="utf-8", errors="ignore")
    v = np.array(re.findall(r"vertex\s+([-+0-9.eE]+)\s+([-+0-9.eE]+)\s+([-+0-9.eE]+)", s),
                 dtype=np.float64).reshape(-1, 3, 3)
    lo, hi = v.reshape(-1, 3).min(0), v.reshape(-1, 3).max(0)
    # 长宽按总高约束等比缩放，车体高度压到上半程 60mm（Y=60~120），
    # 让 Ø60 驱动轮在下方 Y=0~60 完整外露，避免轮子嵌在车体里
    k_xy = H / (hi[2] - lo[2])
    body_h = H / 2.0
    k_z = body_h / (hi[2] - lo[2])
    cx, cy = (lo[0] + hi[0]) / 2.0, (lo[1] + hi[1]) / 2.0
    T = np.empty_like(v)
    T[:, :, 0] = -(v[:, :, 0] - cx) * k_xy  # 圆弧车头朝 +X，与防撞条/万向轮一致
    T[:, :, 1] = (v[:, :, 2] - lo[2]) * k_z + body_h
    T[:, :, 2] = (v[:, :, 1] - cy) * k_xy

    # 2) 顶点聚类降采样（去重 + 去退化面）
    key = np.round(T / GRID_MM).astype(np.int64).reshape(-1, 3)
    ukey, inv = np.unique(key, axis=0, return_inverse=True)
    verts = (ukey.astype(np.float64) * GRID_MM)
    faces = inv.reshape(-1, 3)
    faces = faces[np.any(faces[:, 1:] != faces[:, :1], axis=1)]
    a, b, c = verts[faces[:, 0]], verts[faces[:, 1]], verts[faces[:, 2]]
    area = np.linalg.norm(np.cross(b - a, c - a), axis=1) / 2.0
    faces = faces[area > 1e-6]
    print(f"爱给网车体: {len(verts)} 顶点 / {len(faces)} 面, "
          f"尺寸 {np.round(verts.max(0)-verts.min(0),2)} mm")

    # 3) 参数化机构附加件（与 agv_params.csv 对齐）
    wheel_w = 15.0
    parts = {}
    parts["WheelLeft"] = cylinder_z(WHEEL_R, -HALF_WB - wheel_w / 2,
                                    -HALF_WB + wheel_w / 2, 0, WHEEL_R)
    parts["WheelRight"] = cylinder_z(WHEEL_R, HALF_WB - wheel_w / 2,
                                     HALF_WB + wheel_w / 2, 0, WHEEL_R)
    parts["HubLeft"] = cylinder_z(15.0, -HALF_WB - wheel_w / 2 - 0.4,
                                  -HALF_WB - wheel_w / 2 + 0.4, 0, WHEEL_R, 24)
    parts["HubRight"] = cylinder_z(15.0, HALF_WB + wheel_w / 2 - 0.4,
                                   HALF_WB + wheel_w / 2 + 0.4, 0, WHEEL_R, 24)
    parts["Caster"] = cylinder_z(15.0, -5.0, 5.0, 55.0, 15.0)
    parts["BracketLeft"] = box(-20, 20, 25, 60, -HALF_WB + wheel_w / 2, -65)
    parts["BracketRight"] = box(-20, 20, 25, 60, 65, HALF_WB - wheel_w / 2)
    parts["Lidar"] = cylinder_y(12.0, 78, 96, 65.0, 0)
    parts["FrontBumper"] = box(58, 66, 60, 72, -52, 52)
    return verts, faces, parts, p


def save_binary_stl(verts, faces, parts, path):
    with open(path, "wb") as f:
        f.write(b"AGV combo: aigei 4848948 body + agv_params.csv mechanism".ljust(80, b" "))
        n = len(faces) + sum(len(t) for t in parts.values())
        f.write(struct.pack("<I", n))
        for tri in faces:
            a, b, c = verts[tri[0]], verts[tri[1]], verts[tri[2]]
            norm = np.cross(b - a, c - a).astype(np.float64)
            norm = norm / (np.linalg.norm(norm) + 1e-12)
            f.write(struct.pack("<12f", *norm, *a, *b, *c))
        for tris in parts.values():
            for tri in tris:
                a, b, c = np.array(tri[0]), np.array(tri[1]), np.array(tri[2])
                norm = np.cross(b - a, c - a).astype(np.float64)
                norm = norm / (np.linalg.norm(norm) + 1e-12)
                f.write(struct.pack("<12f", *norm, *a, *b, *c))
    print("STL:", path, round(path.stat().st_size / 1048576, 2), "MB", n, "faces")


def save_step(verts, faces, parts, path):
    """输出 STEP AP214 三角面片实体（每个三角面一个 ADVANCED_FACE + PLANE）。"""
    lines = ["ISO-10303-21;", "HEADER;",
             "FILE_DESCRIPTION(('AGV combo aigei 4848948 + agv_params.csv'),'2;1');",
             "FILE_NAME('agv_aigei_combo','2026-12-24T11:50:00',('A'),(''),'','','');",
             "FILE_SCHEMA(('AUTOMOTIVE_DESIGN { 1 0 10303 214 3 1 1 1 }'));",
             "ENDSEC;", "DATA;",
             "#1=APPLICATION_CONTEXT('automotive design');",
             "#2=PRODUCT_CONTEXT('',#1,'mechanical');",
             "#3=PRODUCT('AGV','AGV','',(#2));",
             "#4=PRODUCT_DEFINITION_FORMATION('','',#3);",
             "#5=PRODUCT_DEFINITION_CONTEXT('part definition',#1,'design');",
             "#6=PRODUCT_DEFINITION('design','',#4,#5);",
             "#7=PRODUCT_DEFINITION_SHAPE('','',#6);",
             "#8=(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.));",
             "#9=(NAMED_UNIT(*)PLANE_ANGLE_UNIT()SI_UNIT($,.RADIAN.));",
             "#10=(NAMED_UNIT(*)SOLID_ANGLE_UNIT()SI_UNIT($,.STERADIAN.));",
             "#11=UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(0.01),#8,'distance_accuracy_value','');",
             "#12=(GEOMETRIC_REPRESENTATION_CONTEXT(3)GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#11))"
             "GLOBAL_UNIT_ASSIGNED_CONTEXT((#8,#9,#10))REPRESENTATION_CONTEXT('','3D'));"]
    nid = 100
    face_refs = []

    def add_tri(a, b, c):
        nonlocal nid
        a, b, c = np.asarray(a, float), np.asarray(b, float), np.asarray(c, float)
        norm = np.cross(b - a, c - a)
        nn = np.linalg.norm(norm)
        if nn < 1e-9:
            return
        norm = norm / nn
        p_refs = []
        v_refs = []
        e_refs = []
        o_refs = []
        for pt in (a, b, c):
            nid += 1
            lines.append(f"#{nid}=CARTESIAN_POINT('',({pt[0]:.4f},{pt[1]:.4f},{pt[2]:.4f}));")
            p_refs.append(nid)
            nid += 1
            lines.append(f"#{nid}=VERTEX_POINT('',#{p_refs[-1]});")
            v_refs.append(nid)
        for j in range(3):
            nid += 1
            lines.append(f"#{nid}=DIRECTION('',({norm[0]:.5f},{norm[1]:.5f},{norm[2]:.5f}));")
            d_ref = nid
            nid += 1
            lines.append(f"#{nid}=AXIS2_PLACEMENT_3D('',#{p_refs[j]},#{d_ref},$);")
            ax_ref = nid
            nid += 1
            lines.append(f"#{nid}=LINE('',#{p_refs[j]},#{d_ref});")
            line_ref = nid
            nid += 1
            lines.append(f"#{nid}=EDGE_CURVE('',#{v_refs[j]},#{v_refs[(j+1)%3]},#{line_ref},.T.);")
            e_refs.append(nid)
        for j in range(3):
            nid += 1
            lines.append(f"#{nid}=ORIENTED_EDGE('',*,*,#{e_refs[j]},.T.);")
            o_refs.append(nid)
        nid += 1
        lines.append(f"#{nid}=EDGE_LOOP('',({','.join('#'+str(x) for x in o_refs)}));")
        loop_ref = nid
        nid += 1
        lines.append(f"#{nid}=POLY_LOOP('',#{loop_ref});")
        poly_ref = nid
        nid += 1
        lines.append(f"#{nid}=DIRECTION('',({norm[0]:.5f},{norm[1]:.5f},{norm[2]:.5f}));")
        nd_ref = nid
        nid += 1
        lines.append(f"#{nid}=AXIS2_PLACEMENT_3D('',#{p_refs[0]},#{nd_ref},$);")
        pl_ax = nid
        nid += 1
        lines.append(f"#{nid}=PLANE('',#{pl_ax});")
        plane_ref = nid
        nid += 1
        lines.append(f"#{nid}=ADVANCED_FACE('',(#{poly_ref}),#{plane_ref},.T.);")
        face_refs.append(nid)

    for tri in faces:
        add_tri(verts[tri[0]], verts[tri[1]], verts[tri[2]])
    for tris in parts.values():
        for tri in tris:
            add_tri(*tri)

    nid += 1
    lines.append(f"#{nid}=CLOSED_SHELL('',({','.join('#'+str(x) for x in face_refs)}));")
    shell_ref = nid
    nid += 1
    lines.append(f"#{nid}=MANIFOLD_SOLID_BREP('AGV_Combo',#{shell_ref});")
    brep_ref = nid
    nid += 1
    lines.append(f"#{nid}=ADVANCED_BREP_SHAPE_REPRESENTATION('',(#{brep_ref}),#12);")
    rep_ref = nid
    nid += 1
    lines.append(f"#{nid}=SHAPE_DEFINITION_REPRESENTATION(#7,#{rep_ref});")
    lines.extend(["ENDSEC;", "END-ISO-10303-21;"])
    path.write_text("\n".join(lines) + "\n", encoding="ascii")
    print("STEP:", path, round(path.stat().st_size / 1048576, 2), "MB", len(face_refs), "faces")


def render(verts, faces, parts, path):
    """彩色光照三视角渲染（等轴测/侧视/仰视）。"""
    all_tris = [(verts[tri[0]], verts[tri[1]], verts[tri[2]], "body") for tri in faces]
    colors = {"body": (0.36, 0.52, 0.70), "WheelLeft": (0.13, 0.14, 0.16),
              "WheelRight": (0.13, 0.14, 0.16), "Caster": (0.16, 0.17, 0.19),
              "BracketLeft": (0.55, 0.58, 0.62), "BracketRight": (0.55, 0.58, 0.62),
              "Lidar": (0.20, 0.23, 0.28), "FrontBumper": (0.96, 0.72, 0.10),
              "HubLeft": (0.76, 0.79, 0.83), "HubRight": (0.76, 0.79, 0.83)}
    for name, tris in parts.items():
        all_tris.extend([(t[0], t[1], t[2], name) for t in tris])
    pts = np.array([q for tri in all_tris for q in tri[:3]], dtype=np.float64)
    center = (pts.min(0) + pts.max(0)) / 2.0
    views = [("等轴测（爱给网车体 + 参数化轮组）", 35, 22),
             ("侧视（总高 120 / 轮径 60）", 0, 0),
             ("俯视（轮距 160 / 万向轮）", 0, 90)]
    W, H = 760, 620
    canvas = Image.new("RGB", (W * 3, H + 44), "white")
    draw = ImageDraw.Draw(canvas)
    try:
        from PIL import ImageFont
        font = ImageFont.truetype(r"C:\Windows\Fonts\msyh.ttc", 20)
    except Exception:
        font = ImageFont.load_default()

    for vi, (title, yaw, pitch) in enumerate(views):
        ay, ax = np.radians(yaw), np.radians(pitch)
        Ry = np.array([[np.cos(ay), 0, np.sin(ay)], [0, 1, 0], [-np.sin(ay), 0, np.cos(ay)]])
        Rx = np.array([[1, 0, 0], [0, np.cos(ax), -np.sin(ax)], [0, np.sin(ax), np.cos(ax)]])
        R = Rx @ Ry

        def proj(p):
            # 模型 Y 为高度；重排为 (X, Z, Y) 后再做等轴/侧视/俯视投影
            p = np.asarray(p, float)
            q = (np.array([p[0], p[2], p[1]]) -
                 np.array([center[0], center[2], center[1]])) @ R.T
            return q

        P = np.array([proj(q) for tri in all_tris for q in tri[:3]]).reshape(-1, 3, 3)
        scale = min((W - 120) / max(float(np.ptp(P[:, :, 0])), 1.0),
                    (H - 90) / max(float(np.ptp(P[:, :, 2])), 1.0))
        depth = P[:, :, 1].mean(1)
        order = np.argsort(depth)
        light = np.array([0.40, 0.35, 0.85])
        light /= np.linalg.norm(light)
        ox, oy = vi * W + W / 2, 44 + H / 2
        draw.text((vi * W + 18, 10), title, fill=(30, 41, 59), font=font)
        for idx in order:
            tri = all_tris[idx]
            a, b, c = np.array(tri[0]), np.array(tri[1]), np.array(tri[2])
            nm = np.cross(b - a, c - a)
            ln = np.linalg.norm(nm)
            if ln < 1e-9:
                continue
            nm = nm / ln
            shade = np.clip(0.35 + 0.65 * abs(nm @ light), 0.28, 1.0)
            rgb = colors[tri[3]]
            col = tuple(int(min(255, v * shade * 255)) for v in rgb)
            q = P[idx]
            poly = [(ox + pt[0] * scale, oy - pt[2] * scale) for pt in q]
            draw.polygon(poly, fill=col)
    canvas.save(path)
    print("三视角图:", path, canvas.size)


def verify(verts, faces, parts, p):
    allpts = np.vstack([verts] + [np.array(t) for tris in parts.values() for tri in tris for t in tri])
    lo, hi = allpts.min(0), allpts.max(0)
    max_r = np.hypot(allpts[:, 0], allpts[:, 2]).max()
    print("组合包围盒(mm):", np.round(lo, 2), np.round(hi, 2))
    print(f"核验: 高={hi[1]-lo[1]:.2f} (120) / 轮距={p['wheelbase']*1000:.0f} / "
          f"轮径={p['wheel_diameter']*1000:.0f} / 外接圆半径={max_r:.2f} <= {p['robot_radius']*1000:.0f}")
    assert abs((hi[1] - lo[1]) - p["vehicle_height"] * 1000) < 0.1
    assert max_r <= p["robot_radius"] * 1000 + 0.1


if __name__ == "__main__":
    verts, faces, parts, p = build_meshes()
    verify(verts, faces, parts, p)
    save_binary_stl(verts, faces, parts, OUT_STL)
    save_step(verts, faces, parts, OUT_STEP)
    render(verts, faces, parts, OUT_PNG)
