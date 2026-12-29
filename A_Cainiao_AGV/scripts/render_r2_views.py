# -*- coding: utf-8 -*-
"""导出A03-R2概念姿态总装与细节视图（只读打开，不保存模型）。"""
from __future__ import annotations
import os, sys, time, traceback
import pythoncom
from win32com.client import VARIANT
from PIL import Image

ROOT = __file__.rsplit("scripts", 1)[0]
sys.path.insert(0, ROOT + "scripts")
import build_solidworks_model as a
from build_r2_agv import ASM_FILE, OUT

try:
    sw = a.connect(True)
    errs = VARIANT(pythoncom.VT_BYREF | pythoncom.VT_I4, 0); warns = VARIANT(pythoncom.VT_BYREF | pythoncom.VT_I4, 0)
    asm = a.call(sw, "OpenDoc6", str(ASM_FILE), 2, 0, "", errs, warns)
    print("open", asm is not None, errs.value, warns.value, flush=True)
    comps = {c.Name2: c for c in asm.GetComponents(False)}
    pre = OUT / "previews"; pre.mkdir(parents=True, exist_ok=True)
    shots = [
        ("r2_overview_iso", "*Isometric", 7, None, 1800, 1400),
        ("r2_overview_front", "*Right", 4, None, 1800, 1400),
        ("r2_gripper_closeup", "*Isometric", 7, ["WristCameraHead-1", "CleanFinger_R-1", "CleanFinger_L-1"], 1800, 1400),
        ("r2_gripper_front", "*Right", 4, ["WristCameraHead-1", "CleanFinger_R-1", "CleanFinger_L-1"], 1800, 1400),
        ("r2_cargo_platform", "*Isometric", 7, ["CargoPlatform-1", "BigParcel-1", "DownCamera-1"], 1800, 1400),
        ("r2_down_camera_bottom", "*Bottom", 6, ["DownCamera-1"], 1800, 1400),
        ("r2_cargo_top", "*Top", 5, ["CargoPlatform-1", "BigParcel-1", "DownCamera-1"], 1600, 1200),
    ]
    for name, view, vid, sel, w, h in shots:
        asm.ShowNamedView2(view, vid); time.sleep(0.3); asm.ClearSelection2(True)
        if sel:
            for nm in sel:
                if nm in comps:
                    comps[nm].Select4(True, a.empty_callout(), False)
            asm.ViewZoomToSelection()
        else:
            asm.ViewZoomtofit2()
        time.sleep(0.5); asm.ClearSelection2(True); time.sleep(0.3)
        bp = pre / (name + ".bmp"); asm.SaveBMP(str(bp), w, h)
        if not bp.exists(): raise RuntimeError("SaveBMP失败: " + name)
        Image.open(bp).convert("RGB").save(pre / (name + ".png")); bp.unlink(); print("saved", name, flush=True)
    # 为露出车头前缘下方的下视相机，仅在本次渲染中隐藏货台/货箱（不保存模型）
    asm.ShowNamedView2("*Isometric", 7); time.sleep(0.3); asm.ClearSelection2(True)
    for nm in ("CargoPlatform-1", "BigParcel-1"):
        if nm in comps:
            comps[nm].SetVisibility(False, 1, "")
    for name, view, vid, w, h in (
            ("r2_down_camera_context_iso", "*Isometric", 7, 1800, 1400),
            ("r2_down_camera_context_front", "*Right", 4, 1800, 1400)):
        asm.ShowNamedView2(view, vid); time.sleep(0.3); asm.ClearSelection2(True)
        comps["DownCamera-1"].Select4(True, a.empty_callout(), False)
        asm.ViewZoomToSelection(); time.sleep(0.5); asm.ClearSelection2(True); time.sleep(0.3)
        bp = pre / (name + ".bmp"); asm.SaveBMP(str(bp), w, h)
        if not bp.exists(): raise RuntimeError("SaveBMP失败: " + name)
        Image.open(bp).convert("RGB").save(pre / (name + ".png")); bp.unlink(); print("saved", name, flush=True)
    for nm in ("CargoPlatform-1", "BigParcel-1"):
        if nm in comps:
            comps[nm].SetVisibility(True, 1, "")
    sw.CloseAllDocuments(True)
except BaseException:
    traceback.print_exc()
sys.stdout.flush(); os._exit(0)
