# -*- coding: utf-8 -*-
"""导出A03-R重载关节臂/腕部相机头/长指抓取近景。只读打开，不保存模型。"""
from __future__ import annotations
import os, sys, time, traceback
import pythoncom
from win32com.client import VARIANT
from PIL import Image

ROOT = __file__.rsplit("scripts", 1)[0]
sys.path.insert(0, ROOT + "scripts")
import build_solidworks_model as a  # noqa: E402
from build_ref_agv import ASM_FILE, OUT  # noqa: E402

try:
    sw = a.connect(True)
    errs = VARIANT(pythoncom.VT_BYREF | pythoncom.VT_I4, 0); warns = VARIANT(pythoncom.VT_BYREF | pythoncom.VT_I4, 0)
    asm = a.call(sw, "OpenDoc6", str(ASM_FILE), 2, 0, "", errs, warns)
    print("open", asm is not None, errs.value, warns.value, flush=True)
    mgr = asm.Extension.GetMotionStudyManager; names = list(mgr.GetMotionStudyNames); mgr.ActivateMotionStudy(names[0]); time.sleep(1.0)
    st = mgr.GetMotionStudy(names[0]); comps = {c.Name2: c for c in asm.GetComponents(False)}
    print("study", names[0], "motors", len(list(st.GetMotionFeatures or [])), flush=True)
    pre = OUT / "previews"; pre.mkdir(parents=True, exist_ok=True)
    for t, name, sel in (
            (0.90, "a03r_closeup_mid", ["UpperArm-1", "Forearm-1", "WristCameraHead-1", "LongFinger_R-1", "LongFinger_L-1", "BigParcel-1"]),
            (4.0, "a03r_closeup_final", ["Forearm-1", "WristCameraHead-1", "LongFinger_R-1", "LongFinger_L-1", "BigParcel-1"])):
        st.SetTime(float(t)); time.sleep(0.6); asm.ShowNamedView2("*Isometric", 7); time.sleep(0.3); asm.ClearSelection2(True)
        for nm in sel:
            if nm in comps: comps[nm].Select4(True, a.empty_callout(), False)
        asm.ViewZoomToSelection(); time.sleep(0.5); asm.ClearSelection2(True); time.sleep(0.4)
        bp = pre / (name + ".bmp"); asm.SaveBMP(str(bp), 1800, 1400)
        if not bp.exists(): raise RuntimeError("SaveBMP失败: " + name)
        Image.open(bp).convert("RGB").save(pre / (name + ".png")); bp.unlink(); print("saved", name, flush=True)
    sw.CloseAllDocuments(True)
except BaseException:
    traceback.print_exc()
sys.stdout.flush(); os._exit(0)
