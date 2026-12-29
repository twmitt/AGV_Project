# -*- coding: utf-8 -*-
"""用户确认的臂后移90mm方案：只重建 CargoPlatform 和 SensorPack（PCB右后移）两个零件，更新清单。"""
from __future__ import annotations
import json, os, sys, time, traceback
from pathlib import Path
sys.path.insert(0, r"D:\zuoye\A_Cainiao_AGV\scripts")
import build_solidworks_model as a
import build_r2_agv as R2

try:
    sw = a.connect(True)
    t0 = time.time()
    a.OUT = R2.OUT; a.PARTS = R2.PARTS; a.ASM_FILE = R2.ASM_FILE
    a.PART_COLORS.update({"CargoPlatform": "#1D2A34", "SensorPack": "#222C36"})
    sw.CloseAllDocuments(True)
    infos = []
    R2.build_cargo_platform(sw, infos)
    R2.build_sensor_pack(sw, infos)
    inv_path = R2.OUT / "parts_inventory.json"; ctr_path = R2.OUT / "part_centers.json"
    old = json.loads(inv_path.read_text(encoding="utf-8"))
    centers = json.loads(ctr_path.read_text(encoding="utf-8"))
    new_by_name = {e["name"]: e for e in infos}
    merged = []
    for e in old:
        merged.append(new_by_name.get(e["name"], e))
    # 如果原来清单没有这两个条目，再补上
    present = {e["name"] for e in merged}
    for e in infos:
        if e["name"] not in present:
            merged.append(e)
    for e in infos:
        bb = e["bbox_mm_xyz"]; centers[e["name"]] = [round((bb[0]+bb[3])/2, 3), round((bb[1]+bb[4])/2, 3), round((bb[2]+bb[5])/2, 3)]
    inv_path.write_text(json.dumps(merged, ensure_ascii=False, indent=2), encoding="utf-8")
    ctr_path.write_text(json.dumps(centers, ensure_ascii=False, indent=2), encoding="utf-8")
    print("updated parts", [(e["name"], e["bbox_mm_xyz"]) for e in infos], "elapsed", round(time.time()-t0, 1), flush=True)
    sw.CloseAllDocuments(True)
except BaseException:
    traceback.print_exc(); sys.stdout.flush(); os._exit(2)
sys.stdout.flush(); os._exit(0)
