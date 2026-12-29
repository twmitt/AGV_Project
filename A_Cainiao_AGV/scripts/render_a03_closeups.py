# -*- coding: utf-8 -*-
"""重新打开保存后的AGV-A03总装，激活已有5 s Motion算例，取闭爪/全伸两姿态导出夹爪近景。

只读打开并SaveBMP，不保存/不修改总装或Motion特征。需要SolidWorks 2022、pywin32、Pillow。
用法：python scripts/render_a03_closeups.py
输出：outputs/solidworks/previews/agv_grasp_closeup_closed.png
      outputs/solidworks/previews/agv_grasp_closeup_extended.png
"""
from __future__ import annotations

import os
import sys
import time
import traceback

import pythoncom
from win32com.client import VARIANT
from PIL import Image

ROOT = __file__.rsplit("scripts", 1)[0]
sys.path.insert(0, ROOT + "scripts")
import build_solidworks_model as b  # noqa: E402

try:
    sw = b.connect(True)
    errs = VARIANT(pythoncom.VT_BYREF | pythoncom.VT_I4, 0)
    warns = VARIANT(pythoncom.VT_BYREF | pythoncom.VT_I4, 0)
    asm = b.call(sw, "OpenDoc6", str(b.ASM_FILE), 2, 0, "", errs, warns)
    print("open", asm is not None, errs.value, warns.value, flush=True)
    if asm is None:
        raise RuntimeError("无法打开总装")
    mgr = asm.Extension.GetMotionStudyManager
    names = list(mgr.GetMotionStudyNames)
    mgr.ActivateMotionStudy(names[0])
    time.sleep(1.0)
    study = mgr.GetMotionStudy(names[0])
    print("study", names[0], "features", len(list(study.GetMotionFeatures or [])), flush=True)
    comps = {c.Name2: c for c in asm.GetComponents(False)}
    sel_names = ["WristBoomBase-1", "TelescopeStage1-1", "TelescopeStage2-1", "GripperCarriage-1",
                 "GripperJaw_R-1", "GripperJaw_L-1", "PayloadParcel-1"]
    for t, name in ((0.82, "agv_grasp_closeup_closed"), (3.97, "agv_grasp_closeup_extended")):
        study.SetTime(float(t))
        time.sleep(0.6)
        asm.ShowNamedView2("*Isometric", 7)
        time.sleep(0.3)
        asm.ClearSelection2(True)
        for nm in sel_names:
            comps[nm].Select4(True, b.empty_callout(), False)
        asm.ViewZoomToSelection()
        time.sleep(0.5)
        asm.ClearSelection2(True)   # 必须清除，否则保存的BMP是蓝色选中高亮
        time.sleep(0.4)
        bp = b.OUT / "previews" / (name + ".bmp")
        asm.SaveBMP(str(bp), 1800, 1300)
        if not bp.exists():
            raise RuntimeError("SaveBMP失败: " + name)
        Image.open(bp).convert("RGB").save(b.OUT / "previews" / (name + ".png"))
        bp.unlink()
        print("saved", name, flush=True)
    sw.CloseAllDocuments(True)
except BaseException:
    traceback.print_exc()
sys.stdout.flush()
os._exit(0)
