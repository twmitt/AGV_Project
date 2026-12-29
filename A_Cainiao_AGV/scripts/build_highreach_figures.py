# -*- coding: utf-8 -*-
"""AGV-A03-H 高架长爪抓取式：结构总览、长爪细节、Motion动作序列图。"""
from __future__ import annotations

from pathlib import Path
from PIL import Image, ImageDraw
import build_report_figures as oldfig

ROOT = Path(__file__).resolve().parents[1]
OUTD = ROOT / "outputs"
SW = OUTD / "solidworks_highreach"
PREV = SW / "previews"
FRAMES = SW / "motion_frames"
PAGE, INK, MUTED, BLUE, ORANGE, GREEN = (oldfig.PAGE, oldfig.INK, oldfig.MUTED, oldfig.BLUE, oldfig.ORANGE, oldfig.GREEN)
font, auto_crop, fit_paste, rounded_card = (oldfig.font, oldfig.auto_crop, oldfig.fit_paste, oldfig.rounded_card)
load_json, overall_size = oldfig.load_json, oldfig.overall_size
M = load_json(SW / "motion_report.json")
PARTS = load_json(SW / "parts_inventory.json") or []
ASM = load_json(SW / "assembly_inventory.json") or []
H = M.get("height_checks", {})
HEIGHT = H.get("robot_height_mm", 2015.0)
TOP = H.get("robot_max_y_mm", 2015.0)


def pick(*names):
    for n in names:
        p = PREV / n
        if p.exists():
            return p
    raise FileNotFoundError(names)


def overview():
    W, Hh = 2400, 1380
    im = Image.new("RGBA", (W, Hh), PAGE); d = ImageDraw.Draw(im)
    d.text((80, 32), "项目B ｜ 成员A · 结构与机构 ｜ 基于A03的高架长爪变体", font=font(24, True), fill=BLUE)
    d.text((80, 70), "AGV-A03-H 高架长爪抓取式移动机器人", font=font(58, True), fill=INK)
    d.text((82, 144), "四轮麦克纳姆底盘  ·  高位三级升降+关节臂(固定高架姿态)  ·  两节腕部伸缩120 mm  ·  166 mm长指  ·  大货箱 + 1.83 m高位货架  ·  车头相机+腕部相机",
           font=font(24), fill=MUTED)
    for b in ((70, 202, 1160, 1030), (1240, 202, 2330, 1030)):
        rounded_card(im, b)
    left = auto_crop(Image.open(pick("a03h_initial_open.png")).convert("RGB"), pad=32)
    right = auto_crop(Image.open(pick("a03h_extended.png", "a03h_closed.png")).convert("RGB"), pad=32)
    fit_paste(im, left, (96, 222, 1134, 906)); fit_paste(im, right, (1266, 222, 2304, 906))
    d = ImageDraw.Draw(im)
    d.rounded_rectangle((108, 928, 180, 982), radius=14, fill=GREEN)
    d.text((126, 933), "01", font=font(31, True), fill="white")
    d.text((200, 923), "高架初始张开｜大货在1.83 m货架上", font=font(32, True), fill=INK)
    d.text((200, 970), "货箱240×180×160 mm，底面y=1830 mm；夹爪开口300 mm（每侧与货箱间隙60 mm）", font=font(20), fill=MUTED)
    d.text((200, 1000), "相机一个不少：保留车头固定RGB-D相机+LiDAR，并在腕部根座上方保留双目/IR相机", font=font(19), fill=MUTED)
    d.rounded_rectangle((1278, 928, 1350, 982), radius=14, fill=ORANGE)
    d.text((1296, 933), "02", font=font(31, True), fill="white")
    d.text((1370, 923), "闭爪夹持 + 腕部伸缩全伸120 mm", font=font(32, True), fill=INK)
    d.text((1370, 970), "长指各向中心走60 mm：开口300→180 mm，贴住180 mm宽货箱两侧；长指伸出166 mm", font=font(20), fill=MUTED)
    d.text((1370, 1000), "机器人最高点实测 %.0f mm（>1800 mm）；高位货架台面1830 mm，高于1.8 m" % HEIGHT, font=font(19), fill=MUTED)

    d.rounded_rectangle((70, 1058, 2330, 1142), radius=20, fill="#E1EAF5", outline="#CFDCEC", width=2)
    specs = [("%.0f mm" % HEIGHT, "机器人最高点 实测"), ("1830 mm", "高位货架台面"), ("166 mm", "长指长度"),
             ("300→180", "夹爪开口 mm"), ("240×180×160", "大货箱 mm"), ("4 / 3.6 s", "马达 / Motion 37帧")]
    xs = [100, 440, 780, 1130, 1480, 1880]
    for (val, txt), xx in zip(specs, xs):
        d.text((xx, 1070), val, font=font(33, True), fill=BLUE); d.text((xx, 1110), txt, font=font(18), fill=MUTED)
    legend = [("#1E2630", "石墨底盘/黑铝臂"), (ORANGE, "橙色关节/指垫/箍"), (GREEN, "状态/安全灯"),
              ("#BEC8D2", "轴/导轨/紧固件"), ("#B9895F", "大货箱")]
    x = 92
    for col, txt in legend:
        d.rounded_rectangle((x, 1180, x + 28, 1208), radius=7, fill=col); d.text((x + 40, 1176), txt, font=font(21), fill=INK); x += 360
    d.text((82, 1236), "%d类参数化零件 / %d个顶层组件 / %d个配合  ·  基于A03，但高架姿态下三级升降和关节臂为固定件；只驱动长指+伸缩。" % (len(PARTS), len(ASM), len(load_json(SW/'mate_summary.json'))), font=font(21), fill=MUTED)
    d.text((82, 1272), "边界：参考图为形态灵感，图中模糊的装饰尺寸未照抄；本变体按“高度>1.8 m、抓大货、摄像头不少”落地。", font=font(20), fill=MUTED)
    d.text((82, 1312), "大货箱从t=0起Lock随滑架，表示已夹持；Motion没有接触/摩擦/夹持力/重力求解，也没有松爪/放箱；高架姿态不是行驶/折叠包络，原R=0.4 m不适用于该姿态。", font=font(19), fill=INK)
    out = OUTD / "A03H_overview.png"; im.convert("RGB").save(out, optimize=True); return out


def detail():
    W, Hh = 2400, 1500
    im = Image.new("RGBA", (W, Hh), PAGE); d = ImageDraw.Draw(im)
    cam = M.get("wrist_camera_lens_world_mm", [353.2, 1988.0, 0.0])
    d.text((80, 32), "项目B ｜ 成员A · SolidWorks 2022 实拍", font=font(24, True), fill=BLUE)
    d.text((80, 70), "A03-H细节：166 mm长指、大货箱、高位货架与完整相机配置", font=font(48, True), fill=INK)
    d.text((82, 144), "底盘、三级升降、关节臂、腕部伸缩和相机沿用A03；整机摆成高架姿态（腕轴y=1910 mm），只新增长夹具、大货与高位货架。", font=font(23), fill=MUTED)
    rounded_card(im, (60, 194, 1515, 1418), radius=30)
    rounded_card(im, (1545, 194, 2340, 1418), radius=30, fill="#111A23", outline="#263443")
    cp = pick("a03h_closeup_closed.png", "a03h_closeup_extended.png", "a03h_closed.png")
    img = auto_crop(Image.open(cp).convert("RGB"), pad=32); fit_paste(im, img, (90, 224, 1480, 1330))
    d = ImageDraw.Draw(im)
    d.text((110, 1354), "SolidWorks局部实拍｜长指夹住240×180×160 mm大货；相机在腕部根座上方，随腕固定；FOV/俯仰/标定未验证", font=font(19), fill=MUTED)
    d.text((1582, 230), "结构与边界索引", font=font(34, True), fill="#FFFFFF")
    d.text((1582, 276), "01–08：真实实体/真实配合；颜色为实体级配色", font=font(18), fill="#98A9BC")
    items = [
        ("01", GREEN, "A03底盘与电子保持不变", "四轮麦克纳姆、开放计算板、左右电池舱、LiDAR、车头固定相机均保留；", "本变体未验证行驶、转弯或四轮滑移"),
        ("02", ORANGE, "高架三级升降躯干", "升降预置在+300/+600/+900 mm固定位；最高点(长指滑座)%.0f mm >1800 mm；" % TOP, "不体验证升降运动/折叠；只作为固定高架平台"),
        ("03", ORANGE, "高位关节臂", "肩轴y=1410 mm；上臂300+前臂270 mm；高架角80.80°/49.03°/0°；", "腕轴世界(260,1910) mm；关节臂在本变体为固定件"),
        ("04", ORANGE, "两节腕部伸缩", "两级方管各60 mm，合计120 mm；单马达位移样条伸出/保持/缩回；", "Motion峰值时大货箱向前120 mm，回到初始0"),
        ("05", ORANGE, "166 mm长指夹具", "掌梁加宽到380×144 mm，顶部Z向圆导轨392 mm；长指166 mm；", "每指闭合60 mm：开口300→180 mm，贴住180 mm宽大货"),
        ("06", "#B9895F", "大货箱与1.83 m高位货架", "货箱240×180×160 mm，底面y=1830 mm，坐在1830 mm台面上；", "高于1.8 m货架30 mm；货箱以Lock随滑架表示已夹持"),
        ("07", ORANGE, "相机没少：车头+腕部", "车头固定RGB-D+LiDAR；腕部双目相机含2镜头+IR+LED；", "腕部镜头世界(%.1f,%.1f) mm；FOV/俯仰/识别未验证" % (cam[0], cam[1])),
        ("08", "#E3B34D", "明确的能力边界", "高架姿态是固定工作姿态，非行驶/折叠包络（原R=0.4 m不适用）；", "4马达只驱动长指+伸缩；无接触/摩擦/夹持力/重力/松爪/放箱"),
    ]
    yy = 332
    for num, col, title, l1, l2 in items:
        d.ellipse((1582, yy, 1634, yy + 52), fill=col)
        bb = d.textbbox((0, 0), num, font=font(24, True))
        d.text((1608 - (bb[2] - bb[0]) / 2, yy + 26 - (bb[3] - bb[1]) / 2 - bb[1]), num, font=font(24, True), fill="#0B1118")
        d.text((1656, yy - 5), title, font=font(23, True), fill="#FFFFFF")
        d.text((1656, yy + 25), l1, font=font(15), fill="#A9B7C7")
        d.text((1656, yy + 47), l2, font=font(15), fill="#A9B7C7")
        yy += 122
    d.text((82, 1454), "边界：高架固定姿态、长指闭合与大货随动是运动学演示；大货箱从t=0起Lock在LongGripperCarriage上（代表已可靠夹持），无接触/夹持力/重力求解，无松爪/放箱/完整取放；相机/货架/长指均未做实物承载校核。", font=font(19), fill=INK)
    out = OUTD / "A03H_longjaw_detail.png"; im.convert("RGB").save(out, optimize=True); return out


def motion():
    W, Hh = 2400, 1010
    im = Image.new("RGBA", (W, Hh), PAGE); d = ImageDraw.Draw(im)
    times = [0.0, 1.1, 2.1, 3.0, 3.6]
    labels = ["0.0 s｜高位张开", "1.1 s｜长指闭爪", "2.1 s｜伸缩全伸+120", "3.0 s｜缩回", "3.6 s｜高位保持"]
    grip = M.get("grip_checks", {}); tel = M.get("telescope_checks", {}); ret = M.get("retract_checks", {})
    d.text((80, 30), "项目B ｜ 成员A · SolidWorks Motion 实测", font=font(24, True), fill=BLUE)
    d.text((80, 66), "A03-H 3.6 s：长指夹大货 + 伸缩120 mm", font=font(50, True), fill=INK)
    d.text((80, 134), "4个真实AEMLinearMotor：长指左右各60 mm + 两节伸缩各60 mm；约1.05 s闭爪，1.20–2.00 s伸出，2.20–3.00 s缩回；逐帧取自求解姿态。", font=font(23), fill=MUTED)
    tile_w, gap, x0, ytop = 430, 30, 80, 205
    for k, (t, lab) in enumerate(zip(times, labels)):
        x = x0 + k * (tile_w + gap)
        rounded_card(im, (x, ytop, x + tile_w, ytop + 475), radius=22)
        fp = FRAMES / ("frame_%03d.png" % int(round(t * 10)))
        if fp.exists():
            fr = auto_crop(Image.open(fp).convert("RGB"), pad=16)
            fit_paste(im, fr, (x + 18, ytop + 14, x + tile_w - 18, ytop + 390))
        d = ImageDraw.Draw(im)
        d.text((x + 22, ytop + 404), lab, font=font(24, True), fill=INK)
    d = ImageDraw.Draw(im)
    d.rounded_rectangle((80, 716, 2320, 890), radius=24, fill="#E1EAF5", outline="#CFDCEC", width=2)
    d.text((112, 730), "SolidWorks Motion 求解实测｜IComponent2.Transform2 / GetBox｜1次求解", font=font(25, True), fill=BLUE)
    specs = [("%.0f→%.0f mm" % (grip.get("jaw_open_pad_inner_span_mm", 300.0), grip.get("jaw_closed_pad_inner_span_mm", 180.0)), "开口 / 大货宽180 mm"),
             ("±60 mm", "左右长指各自闭合行程"),
             ("60+60 = 120 mm", "两节伸缩伸出（再缩回0）"),
             ("%.0f mm" % ret.get("parcel_bottom_initial_mm", 1830.0), "货箱底面 / 1.83 m货架面"),
             ("%.0f mm > 1800" % TOP, "机器人最高点 实测")]
    xs = [112, 560, 960, 1430, 1830]
    for (val, txt), xx in zip(specs, xs):
        d.text((xx, 770), val, font=font(33, True), fill=GREEN); d.text((xx, 830), txt, font=font(18), fill=INK)
    d.text((88, 940), "边界：只驱动长指和腕部伸缩；高架升降/关节臂固定；大货自t=0起Lock随滑架，表示已夹持；没有接触/摩擦/夹持力/重力求解，也没有松爪/放箱；相机FOV/识别、关节静载、长指承载与整机稳定性均未验证。", font=font(19), fill=MUTED)
    out = OUTD / "A03H_motion_sequence.png"; im.convert("RGB").save(out, optimize=True); return out


if __name__ == "__main__":
    for fn in (overview, detail, motion):
        print(fn())
