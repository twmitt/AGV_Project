"""导出成员A SolidWorks AGV 零件的多视角预览拼图（等轴测/侧视/仰视）。

运行：python tools/solidworks_render_views.py
输出：outputs/agv_solidworks_views.png
"""
import sys
from pathlib import Path

import win32com.client

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "_deps"))
from PIL import Image, ImageDraw, ImageFont  # noqa: E402

PART_FILE = ROOT / "outputs" / "agv_solidworks.SLDPRT"
OUT = ROOT / "outputs" / "agv_solidworks_views.png"
TMP = str(ROOT / "outputs" / "_sw_view_{}.bmp")

VIEWS = [("*Isometric", 7, "等轴测（整体）"),
         ("*Front", 1, "侧视（轮径/高度）"),
         ("*Bottom", 6, "仰视（轮距/万向轮）")]


def call(obj, name, *args):
    if hasattr(obj, "_FlagAsMethod"):
        obj._FlagAsMethod(name)
    return getattr(obj, name)(*args)


def main():
    sw = win32com.client.Dispatch("SldWorks.Application")
    sw.Visible = True
    doc = call(sw, "ActiveDoc")
    if not doc or "agv_solidworks" not in call(doc, "GetTitle"):
        doc = call(sw, "OpenDoc6", str(PART_FILE), 1, 0, "", 0, 0)
    assert doc is not None, "无法打开零件: " + str(PART_FILE)

    # 隐藏草图，避免蓝色尺寸标注进入渲染图
    f = call(doc, "FirstFeature")
    sketches = []
    while f is not None:
        if call(f, "GetTypeName2") == "ProfileFeature":
            sketches.append(f)
        f = call(f, "GetNextFeature")
    for s in sketches:
        call(doc, "ClearSelection2", True)
        call(s, "Select2", False, 0)
        call(doc, "BlankSketch")
    call(doc, "ClearSelection2", True)

    imgs = []
    for i, (vname, vid, title) in enumerate(VIEWS):
        call(doc, "ShowNamedView2", vname, vid)
        call(doc, "ViewZoomtofit2")
        p = str(TMP.format(i))
        assert call(doc, "SaveBMP", p, 800, 620), "截图失败 " + vname
        imgs.append((Image.open(p).convert("RGB"), title))
        Path(p).unlink(missing_ok=True)

    W, H = 800, 660
    canvas = Image.new("RGB", (W * 3, H), "white")
    draw = ImageDraw.Draw(canvas)
    try:
        font = ImageFont.truetype(r"C:\Windows\Fonts\msyh.ttc", 24)
    except Exception:
        font = ImageFont.load_default()
    for i, (im, title) in enumerate(imgs):
        canvas.paste(im, (i * W, 40))
        draw.text((i * W + 20, 8), title, fill=(30, 41, 59), font=font)
    canvas.save(OUT)
    print("已生成多视角预览:", OUT, canvas.size)


if __name__ == "__main__":
    main()
