# -*- coding: utf-8 -*-
"""成员A｜AGV-A03 伸缩夹爪抓取式：新版报告图卡。

复用 build_report_figures.py 中不依赖旧版结论的字体/裁图/圆角卡片工具；
运动数字全部来自本轮 outputs/solidworks/motion_report.json，SolidWorks预览来自本轮保存的模型。
输出：
  outputs/A_structure_overview.png
  outputs/A_arm_detail.png
  outputs/A_motion_sequence.png
  outputs/A_vision_qr_workflow.png
"""
from __future__ import annotations

from pathlib import Path
from PIL import Image, ImageDraw

import build_report_figures as oldfig

ROOT = Path(__file__).resolve().parents[1]
SW = ROOT / "outputs" / "solidworks"
PREV = SW / "previews"
FRAMES = SW / "motion_frames"
OUT = ROOT / "outputs"
PAGE, INK, MUTED, BLUE, ORANGE, GREEN = (
    oldfig.PAGE, oldfig.INK, oldfig.MUTED, oldfig.BLUE, oldfig.ORANGE, oldfig.GREEN)
font, auto_crop, fit_paste, rounded_card = (
    oldfig.font, oldfig.auto_crop, oldfig.fit_paste, oldfig.rounded_card)
load_json, overall_size = oldfig.load_json, oldfig.overall_size

MOTION = load_json(SW / "motion_report.json")
PARTS = load_json(SW / "parts_inventory.json") or []
ASM = load_json(SW / "assembly_inventory.json") or []


def pick_preview(*names):
    for n in names:
        p = PREV / n
        if p.exists():
            return p
    raise FileNotFoundError("preview missing: %s" % (names,))


def structure_overview():
    W, H = 2400, 1270
    im = Image.new("RGBA", (W, H), PAGE)
    d = ImageDraw.Draw(im)
    stowed = MOTION.get("stowed_robot_box_mm")
    extended = MOTION.get("extended_robot_box_mm")
    ext_carried = MOTION.get("extended_carried_box_mm")
    st_sz = overall_size(stowed) if stowed else (640.0, 889.0, 418.0)
    dp_sz = overall_size(extended) if extended else (694.0, 1910.0, 418.0)
    cargo_sz = overall_size(ext_carried) if ext_carried else dp_sz
    peak = MOTION.get("telescope_checks", {}).get("parcel_center_at_peak_mm", [618.0, 1845.0, 0.0])
    retract = MOTION.get("retract_checks", {}).get("final_parcel_center_mm", [498.0, 1845.0, 0.0])

    d.text((80, 32), "项目B ｜ 成员A · 结构与机构 ｜ 抓取式升级", font=font(24, True), fill=BLUE)
    d.text((80, 70), "AGV-A03 伸缩夹爪抓取式移动操作机器人", font=font(58, True), fill=INK)
    d.text((82, 144), "四轮全向底盘  ·  三级升降900 mm  ·  两节腕部伸缩120 mm  ·  独立开合夹爪  ·  车头固定相机+腕部近距相机  ·  黑铝/黑橙关节/开放计算板",
           font=font(24), fill=MUTED)

    for b in ((70, 202, 1160, 1000), (1240, 202, 2330, 1000)):
        rounded_card(im, b)
    st = auto_crop(Image.open(pick_preview("agv_stowed.png")).convert("RGB"), pad=40)
    dp = auto_crop(Image.open(pick_preview("agv_deployed.png", "agv_carried_retracted.png")).convert("RGB"), pad=32)
    fit_paste(im, st, (96, 224, 1134, 876))
    fit_paste(im, dp, (1266, 224, 2304, 876))

    d = ImageDraw.Draw(im)
    d.rounded_rectangle((108, 900, 180, 954), radius=14, fill=GREEN)
    d.text((126, 905), "01", font=font(31, True), fill="white")
    d.text((200, 895), "低位取货台｜张爪对准货物，闭爪后夹持", font=font(33, True), fill=INK)
    d.text((200, 944), "模型实拍含取货台；机器人本体 %.0f×%.0f×%.0f mm（长×宽×高，不含货物与取货台）" % (
        round(st_sz[0]), round(st_sz[2]), round(st_sz[1])), font=font(20), fill=MUTED)
    d.text((200, 974), "闭爪开口100 mm；货箱140×90×100 mm，是图中被夹持的独立货物件（运动学随动，不是仅画上去的背景）", font=font(19), fill=MUTED)

    d.rounded_rectangle((1278, 900, 1350, 954), radius=14, fill=ORANGE)
    d.text((1296, 905), "02", font=font(31, True), fill="white")
    d.text((1370, 895), "高位取货｜升降全伸 + 腕部两节伸缩全伸", font=font(33, True), fill=INK)
    d.text((1370, 944), "峰值含夹持货箱包络 %.0f×%.0f×%.0f mm；机器人本体 %.0f×%.0f×%.0f mm" % (
        round(cargo_sz[0]), round(cargo_sz[2]), round(cargo_sz[1]), round(dp_sz[0]), round(dp_sz[2]), round(dp_sz[1])),
        font=font(20), fill=MUTED)
    d.text((1370, 974), "货箱中心：全伸 (%.1f, %.1f) mm，缩回 (%.1f, %.1f) mm；缩回箱底y=1800 mm，对齐顶层货架面" % (
        peak[0], peak[1], retract[0], retract[1]), font=font(18), fill=MUTED)

    d.rounded_rectangle((70, 1042, 2330, 1122), radius=20, fill="#E1EAF5", outline="#CFDCEC", width=2)
    specs = [("4×", "麦克纳姆轮"), ("900 mm", "三级升降总行程"), ("120 mm", "腕部伸缩（2×60）"),
             ("10", "Motion驱动马达"), ("164→100 mm", "夹爪开口 / 货宽"), ("0.40 m", "行驶外包圆 / R=2格")]
    xs = [100, 430, 760, 1090, 1400, 1835]
    for (val, txt), xx in zip(specs, xs):
        d.text((xx, 1056), val, font=font(34, True), fill=BLUE)
        d.text((xx, 1096), txt, font=font(18), fill=MUTED)

    legend = [("#1E2630", "石墨底盘/黑铝臂"), (ORANGE, "橙色关节/指垫/箍"), (GREEN, "状态/安全灯"),
              ("#BEC8D2", "轴/导轨/紧固件"), ("#B9895F", "夹持货物箱")]
    x = 92
    for col, txt in legend:
        d.rounded_rectangle((x, 1160, x + 28, 1188), radius=7, fill=col)
        d.text((x + 40, 1156), txt, font=font(21), fill=INK)
        x += 360
    d.text((82, 1216), "%d类参数化零件 / %d个顶层组件  ·  10个真实马达只验证运动学；货物Lock随动、无接触/摩擦/夹持力/重力求解，无松爪或放箱。" % (
        len(PARTS), len(ASM)), font=font(20), fill=MUTED)
    out = OUT / "A_structure_overview.png"
    im.convert("RGB").save(out, optimize=True)
    return out


def grasp_detail():
    W, H = 2400, 1500
    im = Image.new("RGBA", (W, H), PAGE)
    d = ImageDraw.Draw(im)
    cam0 = MOTION.get("wrist_camera_lens_initial_model_mm", [226.94, 667.55, 0.0])
    cam1 = MOTION.get("wrist_camera_lens_final_measured_mm", [387.2, 1923.0, 0.0])
    d.text((80, 32), "项目B ｜ 成员A · SolidWorks 2022 实拍", font=font(24, True), fill=BLUE)
    d.text((80, 70), "抓取式升级：两节伸缩腕 + 独立左右指 + 腕部近距相机", font=font(49, True), fill=INK)
    d.text((82, 144), "保留三节升降躯干和黑色关节臂；腕部工具改为水平、新增120 mm伸缩与独立夹爪；低位取货台上的货箱被闭爪夹住后随臂举高。",
           font=font(24), fill=MUTED)

    rounded_card(im, (60, 194, 1515, 1410), radius=30)
    rounded_card(im, (1545, 194, 2340, 1410), radius=30, fill="#111A23", outline="#263443")
    side = auto_crop(Image.open(pick_preview("agv_grasp_closeup_extended.png", "agv_grasp_closed.png", "agv_stowed.png")).convert("RGB"), pad=36)
    fit_paste(im, side, (90, 230, 1480, 1310))
    d = ImageDraw.Draw(im)
    d.text((112, 1338), "SolidWorks局部实拍｜两节伸缩全伸+120 mm；腕部相机固定在伸缩臂根座上方，随腕/臂/升降运动，不随伸缩段平移", font=font(20), fill=MUTED)

    d.text((1582, 230), "结构与机构索引", font=font(34, True), fill="#FFFFFF")
    d.text((1582, 276), "01–09：本版真实实体；颜色为实体级配色，不是外观贴图", font=font(18), fill="#98A9BC")
    items = [
        ("01", GREEN, "四轮麦克纳姆底盘", "四轮独立驱动概念；轮系经甲板立臂+轮毂电机舱连接车架；", "全向运动/辊子滑移未仿真"),
        ("02", "#E3B34D", "开放计算板与双电池舱", "外露PCB、MCU、散热片与接口外形；电池舱拆为左右两舱", "避让中央升降柱；板级/温升未设计"),
        ("03", ORANGE, "一体式三级升降躯干", "3级各升300 mm、总行程900 mm；封闭套筒无外露链条；", "本算例0.85–3.00 s举升至高位"),
        ("04", ORANGE, "关节臂与腕部反向调平", "上臂300+前臂270 mm；肩/肘展开时腕反向-82.27°，", "使腕部工具全程保持水平：便于水平夹取货物"),
        ("05", ORANGE, "两节腕部伸缩臂", "两节方管各60 mm、合计120 mm；单马达位移样条：", "2.95–3.85 s伸出，保持，4.10–4.80 s缩回"),
        ("06", ORANGE, "独立开合两指夹爪", "滑架顶部Z向圆导轨；左右指各闭合32 mm，开口164→100 mm；", "胶垫最终贴住货物z=±50 mm；真实滑块运动"),
        ("07", "#B9895F", "夹持货箱与低位取货台", "货箱140×90×100 mm，3 kg额定目标；低位台面y≈544.6 mm；", "终点箱底y=1800 mm；Lock仅代表“已夹持”"),
        ("08", ORANGE, "腕部近距双目相机（新增）", "2镜头+IR+状态灯，装在伸缩臂根座上方，随J4/肩肘/升降；", "镜头中心(%.1f,%.1f)→(%.1f,%.1f) mm；FOV/俯仰未标定" % (cam0[0], cam0[1], cam1[0], cam1[1])),
        ("09", GREEN, "车头固定相机+LiDAR（保留）", "相机装在前挡板内、LiDAR上方，不随臂动；", "保留为低位停靠点/格口识别接口；腕部相机负责随臂近距观察"),
    ]
    yy = 332
    for num, col, title, l1, l2 in items:
        d.ellipse((1582, yy, 1634, yy + 52), fill=col)
        bb = d.textbbox((0, 0), num, font=font(24, True))
        d.text((1608 - (bb[2] - bb[0]) / 2, yy + 26 - (bb[3] - bb[1]) / 2 - bb[1]), num, font=font(24, True), fill="#0B1118")
        d.text((1656, yy - 5), title, font=font(23, True), fill="#FFFFFF")
        d.text((1656, yy + 25), l1, font=font(15), fill="#A9B7C7")
        d.text((1656, yy + 47), l2, font=font(15), fill="#A9B7C7")
        yy += 112
    d.text((82, 1445), "边界：10个马达只验证运动学关节/滑块/伸缩；货物自t=0起Lock在夹爪滑架上（代表已可靠夹持），夹爪真实运动到箱体两侧，但没有接触/摩擦/夹持力/重力/柔性/碰撞求解；没有松爪或放箱；相机FOV/标定/识别未验证。",
           font=font(20), fill=INK)
    out = OUT / "A_arm_detail.png"
    im.convert("RGB").save(out, optimize=True)
    return out


def motion_sequence():
    W, H = 2400, 1040
    im = Image.new("RGBA", (W, H), PAGE)
    d = ImageDraw.Draw(im)
    times = [0.0, 0.8, 1.6, 2.4, 3.0, 3.9, 5.0]
    labels = ["0.0 s｜张开等货", "0.8 s｜闭爪夹持", "1.6 s｜举升离台", "2.4 s｜继续展开",
              "3.0 s｜高位工具水平", "3.9 s｜伸缩全伸+120", "5.0 s｜缩回高位夹持"]
    grip = MOTION.get("grip_checks", {})
    tel = MOTION.get("telescope_checks", {})
    ret = MOTION.get("retract_checks", {})
    peak = tel.get("parcel_center_at_peak_mm", [618.0, 1845.0, 0.0])
    finalc = ret.get("final_parcel_center_mm", [498.0, 1845.0, 0.0])
    d.text((80, 30), "项目B ｜ 成员A · SolidWorks Motion 实测", font=font(24, True), fill=BLUE)
    d.text((80, 66), "5 s 顺序抓取与伸缩：闭爪 → 举升展开 → 伸出 → 缩回", font=font(48, True), fill=INK)
    d.text((80, 132), "10个真实马达（3旋转+7线性：升降3、夹爪2、伸缩2）；升降/展开/闭爪用限时DistanceMotor，伸缩用单马达位移样条；逐帧取自求解姿态。",
           font=font(23), fill=MUTED)
    tile_w, gap, x0, ytop = 296, 18, 80, 202
    for k, (t, lab) in enumerate(zip(times, labels)):
        x = x0 + k * (tile_w + gap)
        rounded_card(im, (x, ytop, x + tile_w, ytop + 480), radius=20)
        idx = int(round(t * 10))
        fp = FRAMES / ("frame_%03d.png" % idx)
        if fp.exists():
            frame = auto_crop(Image.open(fp).convert("RGB"), pad=14)
            fit_paste(im, frame, (x + 12, ytop + 12, x + tile_w - 12, ytop + 390))
        d = ImageDraw.Draw(im)
        d.text((x + 18, ytop + 404), lab, font=font(20, True), fill=INK)
    d = ImageDraw.Draw(im)
    d.rounded_rectangle((80, 710, 2320, 898), radius=24, fill="#E1EAF5", outline="#CFDCEC", width=2)
    d.text((112, 724), "SolidWorks Motion 求解实测｜IComponent2.Transform2 / GetBox｜1次求解", font=font(25, True), fill=BLUE)
    metrics = [
        ("%+.0f / %+.0f mm" % (grip.get("jaw_R_dz_mm", -32.0), grip.get("jaw_L_dz_mm", 32.0)), "右/左夹爪闭合行程"),
        ("164→100 mm", "开口闭合到100 mm货物宽"),
        ("60+60 = 120 mm", "两节伸缩伸出（缩回0）"),
        ("(%.1f, %.1f) mm" % (finalc[0], finalc[1]), "终点货物中心；全伸(%.1f,%.1f)" % (peak[0], peak[1])),
        ("5.0 s / 51帧", "10个马达 · 1次求解"),
    ]
    xs = [112, 545, 945, 1390, 1905]
    for i, ((val, txt), xx) in enumerate(zip(metrics, xs)):
        d.text((xx, 768), val, font=font(34, True), fill=GREEN)
        d.text((xx, 826), txt, font=font(18), fill=INK)
    d.text((88, 944), "边界：货物自t=0起用Lock配合随GripperCarriage运动，表示“已经夹持”；夹爪真实闭合并贴到箱体两侧，但没有接触/摩擦/夹持力/重力/柔性/碰撞动力学，也没有松爪/放箱；J1回转台和四轮不驱动；本结果不是抓手承载或完整取放闭环证据。",
           font=font(20), fill=MUTED)
    out = OUT / "A_motion_sequence.png"
    im.convert("RGB").save(out, optimize=True)
    return out


def _text_block(d, x, y, lines, size=18, lh=30, color=INK, bold_first=False):
    for i, line in enumerate(lines):
        d.text((x, y + i * lh), line, font=font(size, bold_first and i == 0), fill=color)


def vision_camera_workflow():
    """双相机分工示意；左图明确标“非CAD”，只说明安装与识别接口。"""
    W, H = 2400, 1310
    im = Image.new("RGBA", (W, H), PAGE)
    d = ImageDraw.Draw(im)
    cam0 = MOTION.get("wrist_camera_lens_initial_model_mm", [226.94, 667.55, 0.0])
    cam1 = MOTION.get("wrist_camera_lens_final_measured_mm", [387.2, 1923.0, 0.0])
    d.text((80, 32), "项目B ｜ 成员A · 结构与机构 ｜ 相机与二维码接口", font=font(24, True), fill=BLUE)
    d.text((80, 70), "双相机分工：车头固定相机保留，腕部近距相机新增", font=font(49, True), fill=INK)
    d.text((82, 140), "车头相机不随臂动；腕部相机固定在腕部伸缩臂根座WristBoomBase上，随J4、肩肘和三级升降运动，但不随伸出段平移。",
           font=font(23), fill=MUTED)

    rounded_card(im, (60, 194, 1120, 940), radius=28)
    d.text((92, 216), "相机装在哪里（结构示意 · 非CAD，仅说明分工）", font=font(28, True), fill=INK)
    # 车体与轮
    d.rounded_rectangle((140, 630, 760, 800), radius=24, fill="#1E2630", outline="#111A23", width=3)
    d.rounded_rectangle((170, 652, 730, 742), radius=14, fill="#2A3540")
    for x in (255, 650):
        d.ellipse((x - 52, 760, x + 52, 864), fill="#11161B", outline="#596774", width=4)
        d.ellipse((x - 22, 790, x + 22, 834), fill="#98A4B1", outline=ORANGE, width=3)
    # 三级升降柱
    d.rounded_rectangle((386, 420, 454, 640), radius=8, fill="#26323E", outline="#3C4B5B", width=2)
    for yy in (470, 520, 570):
        d.rounded_rectangle((381, yy, 459, yy + 10), radius=4, fill=ORANGE if yy == 470 else "#BEC8D2")
    # 关节臂（侧视示意）
    d.line((420, 430, 520, 300), fill="#111820", width=28)
    d.line((520, 300, 730, 380), fill="#111820", width=24)
    for (x, y, r) in ((420, 430, 30), (520, 300, 25), (730, 380, 22)):
        d.ellipse((x - r, y - r, x + r, y + r), fill=ORANGE, outline="#111820", width=3)
        d.ellipse((x - r // 2, y - r // 2, x + r // 2, y + r // 2), fill="#26323E")
    # 伸缩臂两节 + 滑架/夹爪
    d.rounded_rectangle((742, 368, 842, 392), radius=6, fill="#26323E", outline="#111820", width=2)
    d.rounded_rectangle((820, 374, 884, 386), radius=4, fill="#556575", outline="#111820", width=2)
    d.rounded_rectangle((880, 356, 896, 404), radius=5, fill="#27323E", outline="#111820", width=2)
    d.rounded_rectangle((896, 348, 960, 372), radius=5, fill="#27323E", outline="#111820", width=2)
    d.rounded_rectangle((896, 390, 960, 414), radius=5, fill="#27323E", outline="#111820", width=2)
    d.rectangle((934, 372, 947, 390), fill="#B9895F", outline="#7E5535")
    # 车头固定相机（前上角）+ 视线到低位牌
    d.rounded_rectangle((682, 592, 752, 628), radius=10, fill="#222C36", outline="#F27A1A", width=2)
    for xx in (700, 722, 740):
        d.ellipse((xx - 6, 608, xx + 6, 620), fill="#12324D", outline="#9AA6B3", width=2)
    d.line((752, 610, 948, 606), fill=GREEN, width=3)
    d.polygon([(950, 606), (930, 598), (934, 615)], fill=GREEN)
    d.text((660, 540), "车头固定相机", font=font(20, True), fill=ORANGE)
    d.text((660, 566), "不随臂/升降", font=font(16), fill=MUTED)
    # 腕部相机（装在WristBoomBase上方）
    cam_box = (748, 314, 824, 348)
    d.rounded_rectangle(cam_box, radius=10, fill="#222C36", outline=ORANGE, width=2)
    for xx in (766, 800):
        d.ellipse((xx - 9, 322, xx + 9, 340), fill="#12324D", outline="#9AA6B3", width=3)
    d.ellipse((782, 326, 790, 334), fill="#24527A", outline="#596774", width=1)
    d.text((600, 262), "腕部近距相机（新增）", font=font(20, True), fill=ORANGE)
    d.text((590, 290), "随腕/臂/升降，不随伸缩段平移", font=font(14), fill=MUTED)
    # 高处目标码牌 + 视线
    d.line((824, 330, 962, 300), fill=GREEN, width=3)
    d.polygon([(964, 300), (944, 294), (949, 311)], fill=GREEN)
    # 两个目标码牌
    def qr_card(box, title, sub):
        x0, y0, x1, y1 = box
        d.rounded_rectangle(box, radius=12, fill="white", outline="#C7D2DE", width=2)
        d.text((x0 + 12, y0 + 9), title, font=font(17, True), fill=INK)
        size, n = 74, 7
        qx, qy = x0 + 22, y0 + 38
        cell = size / n
        d.rectangle((qx - 3, qy - 3, qx + size + 3, qy + size + 3), fill="white")
        for i in range(n):
            for j in range(n):
                on = (i < 3 and j < 3) or (i < 3 and j >= n - 3) or (i >= n - 3 and j < 3) or ((i * 3 + j * 5 + i * j) % 3 == 0)
                if on:
                    d.rectangle((qx + j * cell, qy + i * cell, qx + (j + 1) * cell, qy + (i + 1) * cell), fill="#111A23")
        d.text((x0 + 110, y0 + 50), sub, font=font(15), fill=INK)
    qr_card((900, 512, 1088, 668), "低位停靠点/格口码", "固定相机可见")
    qr_card((900, 236, 1088, 392), "目标层/包裹二维码", "腕部相机目标")
    d.text((110, 884), "腕部相机镜头中心(%.1f, %.1f)→(%.1f, %.1f) mm；光轴名义+tool X水平。" % (
        cam0[0], cam0[1], cam1[0], cam1[1]), font=font(15), fill=MUTED)
    d.text((110, 908), "FOV/俯仰未标定；左图省略线束/紧固件，不能用于判断实体接触。", font=font(15), fill=MUTED)

    rounded_card(im, (1150, 194, 2340, 940), radius=28, fill="#FFFFFF", outline="#D8E0EA")
    d.text((1182, 214), "两种安装位置，两种识别任务", font=font(30, True), fill=INK)
    rounded_card(im, (1186, 264, 2304, 462), radius=18, fill="#F0F6FC", outline="#C9DBEE")
    d.text((1206, 276), "① 车头固定相机（保留）", font=font(25, True), fill=BLUE)
    _text_block(d, 1206, 318, [
        "安装：前挡板内侧、LiDAR上方；机身 x=282..320、y=221..347、z=±48 mm；镜头中心 y≈331 mm。",
        "任务：停靠后识别低位固定扫描牌/目标点二维码；团队当前流程 DRIVE→IDENTIFY→DROP 的 qr_success。",
        "限制：不随臂/升降运动，看不到高处各层的格口或包裹码；镜头高度/俯仰与FOV需C/D标定。",
    ], size=18, lh=30, color=INK)
    rounded_card(im, (1186, 482, 2304, 724), radius=18, fill="#FFF6EC", outline="#EBC49D")
    d.text((1206, 494), "② 腕部近距相机（本次新增）", font=font(25, True), fill="#C45E12")
    _text_block(d, 1206, 536, [
        "安装：固定在WristBoomBase上方（外筒之上）；双镜头+中央IR+绿色状态灯；随腕关节J4、肩肘、三级升降。",
        "位置：镜头中心初态(%.1f, %.1f) mm → 升降/展开高位(%.1f, %.1f) mm；伸缩段相对根座向前伸出，相机不随伸缩段平移。" % (cam0[0], cam0[1], cam1[0], cam1[1]),
        "任务设想：在升降/抬臂后近距离观察目标层二维码、包裹标签和夹取区域；作为新增接口建议，不能替代团队现有识别流程验证。",
    ], size=17, lh=28, color=INK)
    rounded_card(im, (1186, 744, 2304, 920), radius=18, fill="#111A23", outline="#263443")
    d.text((1206, 756), "建议时序（只改A包，C/D需同步实现）", font=font(23, True), fill=ORANGE)
    _text_block(d, 1206, 794, [
        "DRIVE/PARK → 若需高位，RAISE/ARM升到目标层 → 腕部相机 IDENTIFY（success且content==目标码）",
        "→ 允许伸缩FORK +120 mm、闭合夹爪 → 继续搬运/后续交付；识别失败累计重试，超过qr_max_retries=3→SAFE_STOP。",
        "当前团队状态机只有 qr_success，没有RAISE/GRASP/FORK枚举；这是A侧接口建议，未改B/C/D代码。",
    ], size=17, lh=29, color="#DDE6EF")

    rounded_card(im, (60, 966, 2340, 1252), radius=24, fill="#E1EAF5", outline="#CFDCEC")
    d.text((92, 982), "答辩口径（按这四句回答）", font=font(25, True), fill=BLUE)
    notes = [
        "1. 识别什么：目标投递点/格口或目标包裹的身份码（D6货物码），例如AGV-BIN-001；不是AGV自身ID，也不是地面导航二维码。",
        "2. 什么时候识别：低位停靠点可由车头固定相机在抬臂前识别；高位各层码需先把升降/关节臂送到位，再由腕部相机识别，之后才允许伸伸缩臂和闭爪。",
        "3. 相机跟不跟着动：车头相机不跟；腕部相机固定在WristBoomBase上，跟J4/肩肘/升降动，但不随机伸段前进；安装结构已建，识别算法/FOV/俯仰/线束不在A范围。",
        "4. 最大限制：腕部相机名义光轴是工具+X水平，货箱中心在其下方约78 mm、前方约110.8 mm（直线约135.5 mm，需约35°下俯才能正对）；当前无俯仰/FOV定义，不能宣称已能识别包裹或层口码。",
    ]
    yy = 1024
    for note in notes:
        d.text((96, yy), note, font=font(19), fill=INK)
        yy += 50
    d.text((96, 1224), "A包边界：只新增相机安装结构与接口说明；没有实现decode_qr、相机标定、成功率或抓取力验证。本包未修改团队B/C/D代码与公共参数。",
           font=font(18), fill=MUTED)
    out = OUT / "A_vision_qr_workflow.png"
    im.convert("RGB").save(out, optimize=True)
    return out


if __name__ == "__main__":
    for fn in (structure_overview, grasp_detail, motion_sequence, vision_camera_workflow):
        print(fn())
