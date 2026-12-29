# -*- coding: utf-8 -*-
"""AGV-A03-R 重载关节臂抓取式：总览、细节、Motion序列图。"""
from __future__ import annotations
from pathlib import Path
from PIL import Image, ImageDraw
import build_report_figures as oldfig

ROOT = Path(__file__).resolve().parents[1]
OUTD = ROOT / "outputs"; SW = OUTD / "solidworks_ref"; PREV = SW / "previews"; FRAMES = SW / "motion_frames"
PAGE, INK, MUTED, BLUE, ORANGE, GREEN = (oldfig.PAGE, oldfig.INK, oldfig.MUTED, oldfig.BLUE, oldfig.ORANGE, oldfig.GREEN)
font, auto_crop, fit_paste, rounded_card = (oldfig.font, oldfig.auto_crop, oldfig.fit_paste, oldfig.rounded_card)
load_json, overall_size = oldfig.load_json, oldfig.overall_size
M = load_json(SW / "motion_report.json"); PARTS = load_json(SW / "parts_inventory.json") or []; ASM = load_json(SW / "assembly_inventory.json") or []
MATES = load_json(SW / "mate_summary.json") or []
H = M.get("height_checks", {}); TOP = H.get("deployed_robot_top_y_mm", 2345.0); WY = H.get("wrist_axis_final_mm", [600.0, 2250.0, 0.0])
STOW_TOP = H.get("stowed_robot_top_y_mm", 1957.0); STOW_W = H.get("wrist_axis_final_mm", [600.0,2250.0,0.0])
STOW_WRIST_Y = 1861.7
A = M.get("arm", {})


def pick(*names):
    for n in names:
        p = PREV / n
        if p.exists(): return p
    raise FileNotFoundError(names)


def overview():
    W, Hh = 2400, 1390
    im = Image.new("RGBA", (W, Hh), PAGE); d = ImageDraw.Draw(im)
    d.text((80, 32), "项目B ｜ 成员A · 结构与机构 ｜ 参考蓝图重做", font=font(24, True), fill=BLUE)
    d.text((80, 70), "AGV-A03-R 重载关节臂抓取式移动机器人", font=font(56, True), fill=INK)
    d.text((82, 144), "大直径花纹宽胎四轮  ·  宽低底盘  ·  950+850 mm粗壮关节臂  ·  大圆筒关节  ·  腕部方形相机头  ·  下挂细长两指长爪  ·  大货箱",
           font=font(23), fill=MUTED)
    for b in ((70, 202, 1160, 1030), (1240, 202, 2330, 1030)):
        rounded_card(im, b)
    left = auto_crop(Image.open(pick("a03r_stowed.png")).convert("RGB"), pad=36)
    right = auto_crop(Image.open(pick("a03r_deployed.png")).convert("RGB"), pad=36)
    fit_paste(im, left, (96, 222, 1134, 906)); fit_paste(im, right, (1266, 222, 2304, 906))
    d = ImageDraw.Draw(im)
    d.rounded_rectangle((108, 928, 180, 982), radius=14, fill=GREEN)
    d.text((126, 933), "01", font=font(31, True), fill="white")
    d.text((200, 923), "收拢位｜大圆筒关节折叠，长指已夹住大货", font=font(30, True), fill=INK)
    d.text((200, 970), "底盘/四轮/回转台固定；收拢时腕轴约y=%.0f mm，长指与大货箱已随动" % STOW_WRIST_Y, font=font(19), fill=MUTED)
    d.text((200, 1000), "下挂长指长255 mm、收拢在甲板上方；大货箱260×220×160 mm以Lock表示已夹持", font=font(19), fill=MUTED)
    d.rounded_rectangle((1278, 928, 1350, 982), radius=14, fill=ORANGE)
    d.text((1296, 933), "02", font=font(31, True), fill="white")
    d.text((1370, 923), "关节臂高位展开｜腕轴(600, 2250) mm，整机最高约%.0f mm" % TOP, font=font(29, True), fill=INK)
    d.text((1370, 970), "整机最高点%.0f mm >1800 mm；关节臂行程让腕轴从y≈%.0f升到2250 mm，不是固定柱子" % (TOP, STOW_WRIST_Y), font=font(19), fill=MUTED)
    d.text((1370, 1000), "大货箱底面y≈%.1f mm（>1.8 m基准%.0f mm）；长指开口380→220 mm，单指行程80 mm" % (H.get("cargo_bottom_final_y_mm", 1840.0), 1840.0-1800.0), font=font(19), fill=MUTED)
    d.rounded_rectangle((70, 1058, 2330, 1142), radius=20, fill="#E1EAF5", outline="#CFDCEC", width=2)
    specs = [("%.0f mm" % TOP, "整机最高点 实测"), ("2250 mm", "高位腕轴 y"), ("950+850", "两段臂长 mm"),
             ("255 mm", "细长指长度"), ("380→220", "夹爪开口 mm"), ("260×220×160", "大货箱 mm")]
    xs = [100, 440, 780, 1120, 1440, 1790]
    for (val, txt), xx in zip(specs, xs):
        d.text((xx, 1070), val, font=font(33, True), fill=BLUE); d.text((xx, 1110), txt, font=font(18), fill=MUTED)
    legend = [("#222C36", "深色底盘/粗臂"), (ORANGE, "关节环/指垫/箍"), (GREEN, "状态灯"), ("#BEC8D2", "银色轴/轮辐"),
              ("#11161B", "花纹轮胎"), ("#B9895F", "大货箱")]
    x = 90
    for col, txt in legend:
        d.rounded_rectangle((x, 1180, x + 28, 1208), radius=7, fill=col); d.text((x + 38, 1176), txt, font=font(20), fill=INK); x += 330
    d.text((82, 1236), "%d类零件 / %d个顶层组件 / %d个配合 · Motion 5个真实马达（肩/肘/腕+左右长指），4.0 s、41帧、1次求解；保存重开读到5个。" % (len(PARTS), len(ASM), len(MATES)), font=font(21), fill=MUTED)
    d.text((82, 1272), "摄像头没少：前向双目/RGB-D相机（2镜头+IR）+ LiDAR + 开放式计算板；腕部方形相机头（2镜头+IR+LED）随关节臂运动。", font=font(20), fill=MUTED)
    d.text((82, 1312), "边界：只驱动关节臂3旋转关节+长指2线性马达；底盘/四轮/回转台固定，不验证行驶；大货从t=0起Lock随腕部相机头，表示已夹持；无接触/夹持力/重力求解、无松爪/放箱；大货承载与整机稳定性未校核。", font=font(18), fill=INK)
    out = OUTD / "A03R_overview.png"; im.convert("RGB").save(out, optimize=True); return out


def detail():
    W, Hh = 2400, 1500
    im = Image.new("RGBA", (W, Hh), PAGE); d = ImageDraw.Draw(im)
    cam = M.get("wrist_camera", {}).get("lens_center_final_mm", [757.0, 2105.0, 48.0])
    d.text((80, 32), "项目B ｜ 成员A · SolidWorks 2022 实拍", font=font(24, True), fill=BLUE)
    d.text((80, 70), "A03-R细节：大圆筒关节、方形相机头、255 mm细长两指爪", font=font(48, True), fill=INK)
    d.text((82, 144), "按参考蓝图重做：大直径花纹宽胎四轮+宽低底盘，粗壮950+850 mm关节臂直接托起腕部；关节臂展开时腕轴到y=2250 mm。", font=font(23), fill=MUTED)
    rounded_card(im, (60, 194, 1515, 1418), radius=30)
    rounded_card(im, (1545, 194, 2340, 1418), radius=30, fill="#111A23", outline="#263443")
    img = auto_crop(Image.open(pick("a03r_closeup_final.png", "a03r_deployed.png")).convert("RGB"), pad=30)
    fit_paste(im, img, (90, 224, 1480, 1336))
    d = ImageDraw.Draw(im)
    d.text((110, 1358), "SolidWorks局部实拍｜腕部方形相机头下挂长指，夹住260×220×160 mm大货；相机镜头名义朝前+X，FOV/俯仰/识别未验证", font=font(18), fill=MUTED)
    d.text((1582, 230), "结构与边界索引", font=font(34, True), fill="#FFFFFF")
    d.text((1582, 276), "01–08：真实实体/真实配合；颜色为实体级配色", font=font(18), fill="#98A9BC")
    items = [
        ("01", GREEN, "四只大直径花纹宽胎", "外径约460 mm、20块深花纹、10辐轮辋+橙色轮毂盖；", "轴心y=230 mm着地；不是A03的小麦克纳姆轮"),
        ("02", ORANGE, "宽低底盘与壳体", "船形圆角车体约1040×710 mm，宽甲板、侧装甲、前后防撞梁、", "双前照灯、后甲板盖板与螺栓；四轮为固定展示，不驱动行驶"),
        ("03", ORANGE, "重载两段关节臂", "上臂950 mm+前臂850 mm，总长1800 mm；肩轴(100,650) mm；", "关节筒r150/r130/r95，臂厚150/125 mm，银色箍+橙色关节环"),
        ("04", ORANGE, "关节臂高位展开Motion", "J2−47.20°、J3相对+52.20°、J4−5.00°；腕轴从y≈1862到2250 mm；", "整机最高约%.0f mm（>1.8 m）；大货底面y≈%.1f mm" % (TOP, H.get("cargo_bottom_final_y_mm", 1840.0))),
        ("05", GREEN, "腕部方形相机头", "黑/石墨方形头2镜头+中央IR+绿色LED；橙色头顶条；", "随J4运动；终态镜头中心约(%.1f,%.1f) mm；FOV/识别未验证" % (cam[0], cam[1])),
        ("06", ORANGE, "下挂255 mm细长两指", "两指各255 mm长、185 mm胶垫，带收尖轮廓；单指闭合80 mm；", "开口380→220 mm；夹住220 mm宽大货，两侧间隙0 mm"),
        ("07", "#E3B34D", "前向相机/LiDAR/开放电子", "前甲板双目2镜头+IR、LiDAR、PCB+MCU+散热片+接口；", "摄像头与雷达数量未减少；车头相机固定，腕部相机随臂"),
        ("08", "#B9895F", "大货与能力边界", "大货箱260×220×160 mm；t=0起Lock在腕部相机头，表示已夹持；", "无接触/摩擦/夹持力/重力求解，无松爪/放箱；未验证承载/稳定"),
    ]
    yy = 332
    for num, col, title, l1, l2 in items:
        d.ellipse((1582, yy, 1634, yy + 52), fill=col)
        bb = d.textbbox((0, 0), num, font=font(24, True))
        d.text((1608 - (bb[2]-bb[0])/2, yy + 26 - (bb[3]-bb[1])/2 - bb[1]), num, font=font(24, True), fill="#0B1118")
        d.text((1656, yy - 5), title, font=font(23, True), fill="#FFFFFF")
        d.text((1656, yy + 25), l1, font=font(15), fill="#A9B7C7")
        d.text((1656, yy + 47), l2, font=font(15), fill="#A9B7C7")
        yy += 122
    d.text((82, 1452), "边界：Motion只驱动关节臂肩/肘/腕3个真实旋转马达与长指2个滑块；底盘/四轮/回转台固定。大货从t=0起Lock随腕部头，是运动学“已夹持”表示；没有接触/夹持力/重力求解，无松爪/放箱/完整取放。", font=font(19), fill=INK)
    out = OUTD / "A03R_arm_detail.png"; im.convert("RGB").save(out, optimize=True); return out


def motion():
    W, Hh = 2400, 1010
    im = Image.new("RGBA", (W, Hh), PAGE); d = ImageDraw.Draw(im)
    times = [0.0, 0.9, 2.3, 3.7, 4.0]
    labels = ["0.0 s｜收拢位", "0.9 s｜长指闭爪", "2.3 s｜关节臂展开中", "3.7 s｜到高位", "4.0 s｜腕轴y=2250"]
    G = M.get("grip_checks", {}); An = M.get("angle_checks", {}); HC = M.get("height_checks", {})
    d.text((80, 30), "项目B ｜ 成员A · SolidWorks Motion 实测", font=font(24, True), fill=BLUE)
    d.text((80, 66), "A03-R 4.0 s：重载关节臂把腕轴展到 2.25 m", font=font(50, True), fill=INK)
    d.text((80, 134), "5个真实马达：肩J2/肘J3/腕J4三个AEMRotationalMotor + 左右长指两个AEMLinearMotor；先闭爪，再展开；逐帧取自求解姿态。", font=font(23), fill=MUTED)
    tw, gap, x0, ytop = 430, 30, 80, 205
    for k, (t, lab) in enumerate(zip(times, labels)):
        x = x0 + k * (tw + gap); rounded_card(im, (x, ytop, x+tw, ytop+475), radius=22)
        fp = FRAMES / ("frame_%03d.png" % int(round(t*10)))
        if fp.exists():
            fr = auto_crop(Image.open(fp).convert("RGB"), pad=16); fit_paste(im, fr, (x+18, ytop+14, x+tw-18, ytop+390))
        d = ImageDraw.Draw(im); d.text((x+22, ytop+404), lab, font=font(23, True), fill=INK)
    d = ImageDraw.Draw(im)
    d.rounded_rectangle((80, 716, 2320, 890), radius=24, fill="#E1EAF5", outline="#CFDCEC", width=2)
    d.text((112, 730), "SolidWorks Motion 求解实测｜IComponent2.Transform2 / GetBox｜1次求解", font=font(25, True), fill=BLUE)
    specs = [("380→220 mm", "长指开口 / 大货宽220 mm"), ("±80 mm", "左右长指各自闭合行程"),
             ("(600, 2250) mm", "终态腕轴；整机最高%.0f mm" % TOP), ("%.1f mm" % H.get("cargo_bottom_final_y_mm", 1840.0), "终态货箱底 >1.8 m基准"),
             ("4.0 s / 41帧", "5个真实马达 · 1次求解")]
    xs = [112, 560, 960, 1400, 1900]
    for (val, txt), xx in zip(specs, xs):
        d.text((xx, 770), val, font=font(32, True), fill=GREEN); d.text((xx, 830), txt, font=font(18), fill=INK)
    d.text((88, 936), "边界：长指与关节臂运动学为实测；大货从t=0起Lock随腕部相机头，表示已夹持；无接触/摩擦/夹持力/重力求解，无松爪/放箱；底盘/车轮/回转台固定，不验证行驶；相机FOV/识别、关节静载、大货承载与整机稳定性未验证。", font=font(19), fill=MUTED)
    out = OUTD / "A03R_motion_sequence.png"; im.convert("RGB").save(out, optimize=True); return out


if __name__ == "__main__":
    for fn in (overview, detail, motion):
        print(fn())
