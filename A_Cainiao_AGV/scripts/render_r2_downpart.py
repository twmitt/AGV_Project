# -*- coding: utf-8 -*-
"""单独渲染R2车头下视相机零件：仰视看镜头、侧视看光轴竖直向下。只读不保存。"""
from __future__ import annotations
import os, sys, time, traceback
import pythoncom
from win32com.client import VARIANT
from PIL import Image
ROOT = __file__.rsplit("scripts", 1)[0]
sys.path.insert(0, ROOT + "scripts")
import build_solidworks_model as a

OUT = os.path.join(ROOT, "outputs", "solidworks_r2")
PART = os.path.join(OUT, "parts", "DownCamera.SLDPRT")
PRE = os.path.join(OUT, "previews")
try:
    sw = a.connect(True)
    errs = VARIANT(pythoncom.VT_BYREF | pythoncom.VT_I4, 0); warns = VARIANT(pythoncom.VT_BYREF | pythoncom.VT_I4, 0)
    doc = a.call(sw, "OpenDoc6", PART, 1, 0, "", errs, warns)
    print("open", doc is not None, errs.value, warns.value, flush=True)
    for name, view, vid in (("r2_down_camera_part_bottom", "*Bottom", 6),
                            ("r2_down_camera_part_side", "*Front", 1),
                            ("r2_down_camera_part_iso", "*Isometric", 7)):
        doc.ShowNamedView2(view, vid); time.sleep(0.4); doc.ViewZoomtofit2(); time.sleep(0.5)
        bp = os.path.join(PRE, name + ".bmp")
        doc.SaveBMP(bp, 1400, 1400)
        if not os.path.exists(bp): raise RuntimeError("SaveBMP失败: " + name)
        Image.open(bp).convert("RGB").save(os.path.join(PRE, name + ".png")); os.unlink(bp)
        print("saved", name, flush=True)
    sw.CloseAllDocuments(True)
except BaseException:
    traceback.print_exc()
sys.stdout.flush(); os._exit(0)
