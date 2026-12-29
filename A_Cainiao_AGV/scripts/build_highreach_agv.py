# -*- coding: utf-8 -*-
"""成员A｜AGV-A03-H 高架长爪抓取式变体（基于A03，参考用户蓝图）。

输出目录：outputs/solidworks_highreach/
思路：复用A03的四轮底盘、三级升降、关节臂几何与WristBoomBase/伸缩腕/全部相机；
      把整机在总装里摆成固定高架姿态：
        - 三级升降分别预置在+300/+600/+900 mm（固定，不在本变体中做升降Motion）；
        - 关节臂按高架IK角(80.7999°,49.0284°,0°)在零件内建模，总装整体+900 mm；
        - 腕轴世界坐标(260,1910) mm，工具保持水平+X；
        - 新增长夹具：指长166 mm，开口300→180 mm（单指60 mm），夹大货箱240×180×160 mm；
        - 新增大货箱与1.83 m高位货架；货物从t=0起Lock随滑架（运动学夹持表示）。
运动学验证见 build_highreach_motion.py。此变体不修改原A03输出目录/参数。
"""
from __future__ import annotations

import json
import math
import shutil
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))
import build_solidworks_model as a  # noqa: E402

OUT = ROOT / "outputs" / "solidworks_highreach"
PARTS = OUT / "parts"
ASM_FILE = OUT / "AGV_Cainiao_HighReach.SLDASM"
mm = a.mm

# 高架姿态：在“肩轴局部y=510”的零件坐标系里建模，总装再加+900 mm。
TALL_ANGLES = (80.79989243300489, 49.02835058364762, 0.0)
SHIFT_MM = 900.0
LIFT_OFFSETS = {"LiftStage1": 300.0, "LiftStage2": 600.0, "LiftStage3": 900.0}
ARM_SHIFTED = ("ArmTurret", "UpperArm", "Forearm", "WristBoomBase", "TelescopeStage1",
               "TelescopeStage2", "LongGripperCarriage", "LongJaw_R", "LongJaw_L", "BigParcel")
OLD_TO_REPLACE = {"GripperCarriage", "GripperJaw_R", "GripperJaw_L", "PayloadParcel", "PickupStand"}


def build_long_gripper_carriage(sw, infos):
    print("Building LongGripperCarriage (wide palm + long Z rail)...", flush=True)
    d = a.new_part(sw); pl = a.find_planes(d)
    bx, by = a.arm_joint_points()["W"]
    a.box(d, pl, bx + 104, bx + 124, by - 27, by + 27, -29, 29, "BoomAdapter")
    palm = [(by + vy, vz) for vz, vy in a.rounded_rect_local(380, 144, 16)]
    a.poly_prism_x(d, pl, palm, bx + 110, bx + 134, "GripperPalm")
    # 顶部圆导轨抬高到by+96，跨过更大货箱(顶面by+80)；Z向长392 mm。
    a.cyl_z(d, pl, bx + 150, by + 96, 4.0, -196, 196, "JawGuideRail")
    for sign, tag in ((1, "R"), (-1, "L")):
        z0, z1 = sorted((sign * 168, sign * 178))
        a.box(d, pl, bx + 126, bx + 158, by + 58, by + 104, z0, z1, "RailBracket_" + tag)
        z0, z1 = sorted((sign * 196, sign * 204))
        a.cyl_z(d, pl, bx + 150, by + 96, 7.5, z0, z1, "RailEndCap_" + tag)
    return a.save_and_close(sw, d, "LongGripperCarriage", infos, body_colors={
        "BoomAdapter": "#3A4652", "GripperPalm": "#27323E", "JawGuideRail": a.SILVER,
        "RailBracket": "#34424F", "RailEndCap": a.ORANGE})


def _build_long_jaw(sw, infos, tag, sign):
    name = "LongJaw_" + tag
    print("Building %s (166 mm long jaw)..." % name, flush=True)
    d = a.new_part(sw); pl = a.find_planes(d)
    bx, by = a.arm_joint_points()["W"]
    # 张开：指体内侧面z=±155、胶垫内侧面z=±150；每指向中心走60 mm后胶垫内侧面z=±90。
    z0, z1 = sorted((sign * 155, sign * 175))
    a.box(d, pl, bx + 134, bx + 300, by - 72, by + 87, z0, z1, "JawBody")
    z0, z1 = sorted((sign * 150, sign * 155))
    a.box(d, pl, bx + 166, bx + 286, by - 62, by + 62, z0, z1, "JawPad")
    z0, z1 = sorted((sign * 155, sign * 175))
    a.cyl_z(d, pl, bx + 150, by + 96, 9.0, z0, z1, "JawSlider")
    return a.save_and_close(sw, d, name, infos, body_colors={
        "JawBody": "#1B242D", "JawPad": a.ORANGE, "JawSlider": "#43515F"})


def build_long_jaw_r(sw, infos):
    return _build_long_jaw(sw, infos, "R", 1)


def build_long_jaw_l(sw, infos):
    return _build_long_jaw(sw, infos, "L", -1)


def build_big_parcel(sw, infos):
    print("Building BigParcel (240x180x160 mm)...", flush=True)
    d = a.new_part(sw); pl = a.find_planes(d)
    bx, by = a.arm_joint_points()["W"]
    x0, x1 = bx + 134, bx + 374
    a.box(d, pl, x0, x1, by - 80, by + 80, -90, 90, "CartonBody")
    a.box(d, pl, bx + 244, bx + 270, by + 80, by + 81.0, -90, 90, "CartonTape")
    a.box(d, pl, bx + 300, bx + 344, by + 80, by + 80.8, -48, 48, "CartonLabel")
    return a.save_and_close(sw, d, "BigParcel", infos, body_colors={
        "CartonBody": "#B9895F", "CartonTape": "#E4C79F", "CartonLabel": "#F2EEE4"})


def build_high_shelf(sw, infos):
    """固定高位货架：世界坐标，台面顶y=1830 mm（高于1.8 m），托住大货箱底面(by-80+900=1830)。"""
    print("Building HighShelf (top y=1830 mm)...", flush=True)
    d = a.new_part(sw); pl = a.find_planes(d)
    top = 1830.0
    a.box(d, pl, 330, 690, top - 28, top, -125, 125, "StandTop")
    a.box(d, pl, 580, 640, 0, top - 28, -65, 65, "StandColumn")
    a.box(d, pl, 540, 680, 0, 24, -90, 90, "StandBase")
    a.box(d, pl, 660, 690, top - 28, top + 4, -125, 125, "StandTrim")
    return a.save_and_close(sw, d, "HighShelf", infos, body_colors={
        "StandTop": "#5C6A78", "StandColumn": "#2B3743", "StandBase": "#26313C", "StandTrim": a.ORANGE})


def build_parts(sw):
    OUT.mkdir(parents=True, exist_ok=True)
    PARTS.mkdir(parents=True, exist_ok=True)
    # 让A03生成器把零件写到本变体目录，并用高架姿态角建模。
    a.OUT = OUT; a.PARTS = PARTS; a.ASM_FILE = ASM_FILE
    a.STOW_ANGLES_DEG = TALL_ANGLES
    a.DEPLOY_ANGLES_DEG = TALL_ANGLES
    a.PART_COLORS.update({
        "LongGripperCarriage": "#1B242D", "LongJaw_R": "#202A34", "LongJaw_L": "#202A34",
        "BigParcel": "#B9895F", "HighShelf": "#34414D"})
    infos = a.build_parts(sw)
    kept = [e for e in infos if e["name"] not in OLD_TO_REPLACE]
    for n in OLD_TO_REPLACE:
        p = PARTS / (n + ".SLDPRT")
        if p.exists():
            p.unlink()
    # 新增长爪/大货/高位货架
    new=[]
    build_long_gripper_carriage(sw, new)
    build_long_jaw_r(sw, new); build_long_jaw_l(sw, new)
    build_big_parcel(sw, new); build_high_shelf(sw, new)
    infos = kept + new
    (OUT / "parts_inventory.json").write_text(json.dumps(infos, ensure_ascii=False, indent=2), encoding="utf-8")
    centers = {}
    for e in infos:
        bb=e["bbox_mm_xyz"]; centers[e["name"]]=[round((bb[0]+bb[3])/2.0,3),round((bb[1]+bb[4])/2.0,3),round((bb[2]+bb[5])/2.0,3)]
    (OUT / "part_centers.json").write_text(json.dumps(centers, ensure_ascii=False, indent=2), encoding="utf-8")
    return infos, centers


def build_assembly(sw, infos, centers):
    try: a.call(sw, "CloseDoc", ASM_FILE.name)
    except Exception: pass
    asm = a.call(sw, "NewDocument", a.TPL_ASM, 0, 0, 0)
    if asm is None: raise RuntimeError("新建高架总装失败")
    asm.ClearSelection2(True)
    comps = {}
    def add(name, key=None, yoff=0.0, fixed=True, keep=False):
        key = key or name
        cx, cy, cz = centers[name]
        c = a._add_component(sw, asm, PARTS / (name + ".SLDPRT"), cx * mm, (cy + yoff) * mm, cz * mm)
        if c is None: raise RuntimeError("装配添加失败: " + name)
        comps[key] = c
        if fixed: a._fix(asm, c)
        print("  +", key, "yoff", yoff, "fixed", fixed, "->", c.Name2, flush=True)
        if not keep:
            try: a.call(sw, "CloseDoc", name + ".SLDPRT")
            except Exception: pass
        return c
    # 固定底盘/传感器
    for n in ("MobilityFrame", "PowerPack", "ComputeBoard", "LiDAR", "VisionCamera", "LiftColumn", "Accent"):
        add(n, fixed=True)
    # 四轮按A03同样落位
    wbb = next(e["bbox_mm_xyz"] for e in infos if e["name"] == "MecanumWheel")
    wc = [(wbb[0]+wbb[3])/2.0, (wbb[1]+wbb[4])/2.0, (wbb[2]+wbb[5])/2.0]
    wy_axis = -wbb[1]
    for i, (x, z) in enumerate(a.WHEEL_POS_XZ, 1):
        c = a._add_component(sw, asm, PARTS / "MecanumWheel.SLDPRT", (x+wc[0]) * mm, (wy_axis+wc[1]) * mm, (z+wc[2]) * mm)
        if c is None: raise RuntimeError("轮组添加失败")
        comps["MecanumWheel_%d" % i] = c; a._fix(asm, c)
    try: a.call(sw, "CloseDoc", "MecanumWheel.SLDPRT")
    except Exception: pass
    # 升降三级固定在高位；臂与腕整体+900
    for k in ("LiftStage1", "LiftStage2", "LiftStage3"):
        add(k, yoff=LIFT_OFFSETS[k], fixed=True)
    for n in ("ArmTurret", "UpperArm", "Forearm"):
        add(n, yoff=SHIFT_MM, fixed=True)
    add("WristBoomBase", yoff=SHIFT_MM, fixed=True, keep=True)
    add("TelescopeStage1", yoff=SHIFT_MM, fixed=False, keep=True)
    add("TelescopeStage2", yoff=SHIFT_MM, fixed=False, keep=True)
    add("LongGripperCarriage", yoff=SHIFT_MM, fixed=False, keep=True)
    add("LongJaw_R", yoff=SHIFT_MM, fixed=False, keep=True)
    add("LongJaw_L", yoff=SHIFT_MM, fixed=False, keep=True)
    add("BigParcel", yoff=SHIFT_MM, fixed=False, keep=False)
    add("HighShelf", yoff=0.0, fixed=True, keep=False)

    # 多文档环境下重新激活装配体并确保后续选面所需零件文档在内存中。
    a._activate(sw, asm)
    for needed in ("WristBoomBase.SLDPRT", "TelescopeStage1.SLDPRT", "TelescopeStage2.SLDPRT",
                   "LongGripperCarriage.SLDPRT", "LongJaw_R.SLDPRT", "LongJaw_L.SLDPRT"):
        a._ensure_part_doc(sw, asm, needed)

    bx, by = a.arm_joint_points()["W"]
    mates = []
    # 伸缩两级：两块互相垂直平面重合导向，只留+X平动。
    for child, parent, py, pz in (("TelescopeStage1", "WristBoomBase", 27.0, 29.0),
                                   ("TelescopeStage2", "TelescopeStage1", 23.0, 25.0)):
        fa = a.pick_plane_face(sw, comps[parent], parent + ".SLDPRT", 1, +1, by - py)
        fb = a.pick_plane_face(sw, comps[child], child + ".SLDPRT", 1, -1, by - py)
        mates.append((child + "_Y_Guide", a.add_mate(asm, "coincident", fa, fb, child + "_Y_Guide")))
        fa = a.pick_plane_face(sw, comps[parent], parent + ".SLDPRT", 2, -1, pz)
        fb = a.pick_plane_face(sw, comps[child], child + ".SLDPRT", 2, +1, pz)
        mates.append((child + "_Z_Guide", a.add_mate(asm, "coincident", fa, fb, child + "_Z_Guide")))
    # 长爪：滑块与顶部圆导轨同心，掌梁前面平行防转，只留Z滑动。
    for jaw in ("LongJaw_R", "LongJaw_L"):
        fa = a.pick_cyl_face(sw, comps["LongGripperCarriage"], "LongGripperCarriage.SLDPRT", 0.004, 2)
        fb = a.pick_cyl_face(sw, comps[jaw], jaw + ".SLDPRT", 0.009, 2)
        mates.append((jaw + "_Rail", a.add_mate(asm, "concentric", fa, fb, jaw + "_Rail")))
        fa = a.pick_plane_face(sw, comps["LongGripperCarriage"], "LongGripperCarriage.SLDPRT", 0, +1, bx + 134.0)
        fb = a.pick_plane_face(sw, comps[jaw], jaw + ".SLDPRT", 0, -1, bx + 134.0)
        mates.append((jaw + "_AntiRotation", a.add_mate(asm, "parallel", fa, fb, jaw + "_AntiRotation")))
    # 滑架固定在Stage2前端；大货箱Lock在滑架上代表已可靠夹持。
    mates.append(("Carriage_On_Stage2_Fixed", a.add_lock_mate(asm, comps["TelescopeStage2"], comps["LongGripperCarriage"], "Carriage_On_Stage2_Fixed")))
    mates.append(("BigParcel_Held_Kinematic", a.add_lock_mate(asm, comps["LongGripperCarriage"], comps["BigParcel"], "BigParcel_Held_Kinematic")))
    print("  + mates:", [m[0] for m in mates], flush=True)
    asm.ClearSelection2(True); a._rebuild(asm)
    inventory=[]
    for key,c in comps.items():
        e={"key":key}
        try: e["component_name"]=c.Name2
        except Exception: pass
        try: e["isFixed"]=bool(c.IsFixed)
        except Exception: pass
        e["box_mm"]=a.read_comp_box(c); inventory.append(e)
    rc = a.call(asm, "SaveAs3", str(ASM_FILE), 0, 1)
    print("Assembly saved:", ASM_FILE.exists(), ASM_FILE, "rc", rc, flush=True)
    (OUT / "assembly_inventory.json").write_text(json.dumps(inventory, ensure_ascii=False, indent=2), encoding="utf-8")
    (OUT / "mate_summary.json").write_text(json.dumps([{"name": n, "type": str(m)} for n, m in mates], ensure_ascii=False, indent=2), encoding="utf-8")
    return asm, comps, inventory, mates


def main():
    t0=time.time()
    sw=a.connect(True)
    print("SolidWorks", a.call(sw,"RevisionNumber"), flush=True)
    if "--assembly-only" in sys.argv:
        infos = json.loads((OUT / "parts_inventory.json").read_text(encoding="utf-8"))
        centers = json.loads((OUT / "part_centers.json").read_text(encoding="utf-8"))
        a.OUT = OUT; a.PARTS = PARTS; a.ASM_FILE = ASM_FILE
        a.STOW_ANGLES_DEG = TALL_ANGLES; a.DEPLOY_ANGLES_DEG = TALL_ANGLES
        print("assembly-only using", len(infos), "existing parts", flush=True)
    else:
        infos, centers = build_parts(sw)
        print("parts built", len(infos), "elapsed", round(time.time()-t0,1), flush=True)
    asm, comps, inventory, mates = build_assembly(sw, infos, centers)
    print("A03-H done in %.1fs; parts=%d comps=%d mates=%d" % (time.time()-t0, len(infos), len(inventory), len(mates)), flush=True)
    # 导出中性STEP作为最后一个动作（避免影响SLDASM的保存）。
    try:
        step=OUT/"AGV_Cainiao_HighReach.step"
        src=asm.SaveAs3(str(step),0,1)
        print("STEP", step.exists(), step.stat().st_size if step.exists() else None, "rc", src, flush=True)
    except Exception as exc:
        print("STEP export warning", exc, flush=True)


if __name__ == "__main__":
    main()
