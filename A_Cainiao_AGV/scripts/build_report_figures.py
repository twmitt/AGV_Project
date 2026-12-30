# -*- coding: utf-8 -*-
"""成员A｜A03基础版绘图工具（旧入口已停用，仅保留字体/裁图/圆角卡片函数给新版共用）。

当前A03抓取式图卡请运行 build_grasp_figures.py。不要直接运行本文件，否则会用旧口径
覆盖 outputs 下的四张报告图。
"""
from __future__ import annotations

from pathlib import Path
import json
import numpy as np
from PIL import Image, ImageDraw, ImageFont, ImageFilter

ROOT = Path(__file__).resolve().parents[1]
SW = ROOT / "outputs" / "solidworks"
PREV = SW / "previews"
FRAMES = SW / "motion_frames"
OUT = ROOT / "outputs"
FONT = r"C:\Windows\Fonts\msyh.ttc"
FONTB = r"C:\Windows\Fonts\msyhbd.ttc"
INK = "#111A23"; MUTED = "#5D6C7D"; BLUE = "#155E9E"; ORANGE = "#F27A1A"; GREEN = "#0FA77A"; PAGE = "#EEF1F5"


def load_json(path):
    try:
        return json.loads(Path(path).read_text(encoding="utf-8"))
    except Exception:
        return {}


MOTION = load_json(SW / "motion_report.json")
MECH = load_json(OUT / "mechanical_design.json")


def overall_size(box):
    return (box["max_x"] - box["min_x"], box["max_y"] - box["min_y"], box["max_z"] - box["min_z"])


def font(size, bold=False):
    return ImageFont.truetype(FONTB if bold else FONT, size)


def auto_crop(im, pad=24, thresh=205):
    """裁去 SolidWorks 浅灰背景的外围留白，保留模型和投影。"""
    arr = np.asarray(im.convert("RGB")).astype(np.int16)
    mx = arr.max(axis=2)
    mn = arr.min(axis=2)
    sat = mx - mn
    mask = (mx < thresh) | (sat > 38)
    ys, xs = np.where(mask)
    if len(xs) == 0:
        return im
    x0, x1 = max(0, xs.min() - pad), min(im.width, xs.max() + pad + 1)
    y0, y1 = max(0, ys.min() - pad), min(im.height, ys.max() + pad + 1)
    return im.crop((x0, y0, x1, y1))


def fit_paste(canvas, im, box):
    x0, y0, x1, y1 = box
    w, h = x1 - x0, y1 - y0
    scale = min(w / im.width, h / im.height)
    new = im.resize((max(1, int(im.width * scale)), max(1, int(im.height * scale))), Image.LANCZOS)
    px = x0 + (w - new.width) // 2
    py = y0 + (h - new.height) // 2
    canvas.paste(new, (px, py))
    return (px, py, px + new.width, py + new.height)


def rounded_card(canvas, box, radius=28, fill="#FFFFFF", outline="#D8E0EA"):
    sh = Image.new("RGBA", canvas.size, (0, 0, 0, 0))
    sd = ImageDraw.Draw(sh)
    x0, y0, x1, y1 = box
    sd.rounded_rectangle((x0 + 5, y0 + 9, x1 + 5, y1 + 9), radius=radius, fill=(30, 45, 63, 34))
    sh = sh.filter(ImageFilter.GaussianBlur(14))
    canvas.alpha_composite(sh)
    d = ImageDraw.Draw(canvas)
    d.rounded_rectangle(box, radius=radius, fill=fill, outline=outline, width=2)


def structure_overview():
    W, H = 2400, 1270
    im = Image.new("RGBA", (W, H), PAGE)
    d = ImageDraw.Draw(im)
    res = MOTION.get("results", {})
    stowed = res.get("stowed_overall_box_mm")
    deployed = res.get("deployed_overall_box_mm")
    st_sz = overall_size(stowed) if stowed else (640.0, 776.0, 418.0)
    dp_sz = overall_size(deployed) if deployed else (997.1, 852.5, 418.0)
    tip = res.get("tip_marker_final_measured_mm", [660.24, 740.54])
    d.text((80, 32), "项目B ｜ 成员A · 结构与机构 ｜ 现代改型概念", font=font(24, True), fill=BLUE)
    d.text((80, 70), "AGV-A03 关节臂移动操作机器人", font=font(58, True), fill=INK)
    d.text((82, 144), "四轮全向底盘  ·  一体式三级升降躯干（总行程900 mm）  ·  四自由度关节臂+宽口夹爪  ·  固定车头相机/黑铝/开放计算板", font=font(25), fill=MUTED)

    cards = [(70, 202, 1160, 1000), (1240, 202, 2330, 1000)]
    for b in cards:
        rounded_card(im, b)
    st = auto_crop(Image.open(PREV / "arm_stowed_iso.png").convert("RGB"), pad=42)
    dp = auto_crop(Image.open(PREV / "agv_deployed.png").convert("RGB"), pad=28)
    fit_paste(im, st, (96, 224, 1134, 884))
    fit_paste(im, dp, (1266, 224, 2304, 884))

    d = ImageDraw.Draw(im)
    d.rounded_rectangle((108, 918, 180, 972), radius=14, fill=GREEN)
    d.text((126, 923), "01", font=font(31, True), fill="white")
    d.text((200, 913), "行驶/搬运｜关节臂折叠、三级升降收拢", font=font(34, True), fill=INK)
    d.text((200, 960), "模型实测外包 %d×%d×%d mm；四轮全向；固定车头相机不随臂/升降运动" % (
        round(st_sz[0]), round(st_sz[2]), round(st_sz[1])), font=font(21), fill=MUTED)

    d.rounded_rectangle((1278, 918, 1350, 972), radius=14, fill=ORANGE)
    d.text((1296, 923), "02", font=font(31, True), fill="white")
    d.text((1370, 913), "高位展开｜三级升降全伸 + 关节臂", font=font(34, True), fill=INK)
    d.text((1370, 960), "顶层目标末端中心 (%.1f, %.1f) mm；外包 %d×%d×%d mm；仅目标位定点作业" % (
        tip[0], tip[1], round(dp_sz[0]), round(dp_sz[2]), round(dp_sz[1])), font=font(21), fill=MUTED)

    # 关键规格条
    d.rounded_rectangle((70, 1042, 2330, 1122), radius=20, fill="#E1EAF5", outline="#CFDCEC", width=2)
    specs = [
        ("4×", "麦克纳姆轮"), ("3级", "升降躯干 / 900 mm"), ("6", "Motion驱动马达"),
        ("3 kg", "额定载荷目标"), ("33.3 kg", "整备质量预算"), ("0.40 m", "行驶外包圆 / R=2格"),
    ]
    xs = [100, 440, 760, 1140, 1470, 1820]
    for (val, txt), xx in zip(specs, xs):
        d.text((xx, 1056), val, font=font(36, True), fill=BLUE)
        d.text((xx, 1094), txt, font=font(19), fill=MUTED)

    legend = [("#1E2630", "石墨底盘/黑铝臂"), (ORANGE, "橙色关节模块"), (GREEN, "状态/安全灯"), ("#BEC8D2", "轴/紧固件"), ("#8C98A5", "外露计算板散热件")]
    x = 92
    for col, txt in legend:
        d.rounded_rectangle((x, 1160, x + 28, 1188), radius=7, fill=col)
        d.text((x + 40, 1156), txt, font=font(22), fill=INK)
        x += 380
    d.text((82, 1218), "15类参数化零件 / 18个顶层组件  ·  外形参考公开的轮式移动操作机器人形态，但结构、尺寸与载荷为本课程A方案，不复制任一商用型号的性能。", font=font(21), fill=MUTED)
    out = OUT / "A_structure_overview.png"
    im.convert("RGB").save(out, optimize=True)
    return out


def arm_detail():
    """侧视实拍 + 机构索引：强调关节臂构型，不做误导性的零件等比例标注。"""
    W, H = 2400, 1500
    im = Image.new("RGBA", (W, H), PAGE)
    d = ImageDraw.Draw(im)
    d.text((80, 32), "项目B ｜ 成员A · SolidWorks 2022 实拍", font=font(24, True), fill=BLUE)
    d.text((80, 70), "现代改型的核心：能被一眼读懂的关节臂与开放电子", font=font(50, True), fill=INK)
    d.text((82, 144), "保留关节臂形态，在回转台下加一体式三级升降躯干：总行程900 mm，把肩轴托到1.41 m；固定车头相机不随臂上升前伸。", font=font(25), fill=MUTED)

    rounded_card(im, (60, 194, 1515, 1410), radius=30)
    rounded_card(im, (1545, 194, 2340, 1410), radius=30, fill="#111A23", outline="#263443")
    side = auto_crop(Image.open(PREV / "arm_stowed_side.png").convert("RGB"), pad=36)
    fit_paste(im, side, (90, 230, 1480, 1300))
    d = ImageDraw.Draw(im)
    d.text((112, 1320), "SolidWorks正视实拍（沿Z方向）｜ 折叠姿态下关节臂仍在自车投影内", font=font(22), fill=MUTED)

    d.text((1582, 230), "结构与零件索引", font=font(34, True), fill="#FFFFFF")
    d.text((1582, 276), "01–09：本版真实实体；未采用仅外观贴图", font=font(19), fill="#98A9BC")
    items = [
        ("01", GREEN, "四轮麦克纳姆底盘", "4个轮组经甲板立臂+轮毂电机舱连接车架；四轮全向运动和辊子滑移尚未仿真"),
        ("02", "#E3B34D", "外露计算板", "PCB、MCU、散热片、电源/数据/USB接口外形；非实际板级设计"),
        ("03", GREEN, "固定车头相机+LiDAR", "相机装在前挡板内、LiDAR上方；相机固定不随臂动，扫码在升降/伸臂之前"),
        ("04", ORANGE, "一体式三级升降躯干", "3级各升300 mm、总行程900 mm；封闭套筒，无外露链条；经r63甲板升降井贯穿"),
        ("05", ORANGE, "回转台与肩轴", "全伸时肩轴y=1410 mm；J1绕Y保留自由度但Motion不驱动"),
        ("06", ORANGE, "上臂/前臂/腕", "300+270+160 mm；肩/肘/腕三个俯仰关节由真实旋转马达驱动"),
        ("07", ORANGE, "宽口两指夹爪", "开口118 mm，固定张开造型；夹持驱动、接触和开合未仿真"),
        ("08", "#8FA3B8", "左右电池舱与驱动器", "原单舱拆为z=±72..±132 mm左右两舱，避让中央升降柱；质量/温升未验证"),
        ("09", "#BEC8D2", "前后防撞挡板", "顶部加高到238 mm，由甲板下承托横梁和4根斜撑连接；MobilityFrame共33实体"),
    ]
    yy = 336
    for num, col, title, desc in items:
        d.ellipse((1582, yy, 1634, yy + 52), fill=col)
        b = d.textbbox((0, 0), num, font=font(24, True))
        d.text((1608 - (b[2] - b[0]) / 2, yy + 26 - (b[3] - b[1]) / 2 - b[1]), num, font=font(24, True), fill="#0B1118")
        d.text((1656, yy - 5), title, font=font(24, True), fill="#FFFFFF")
        # 描述最多两行；统一行距，9项必须在卡片内完整显示
        if len(desc) > 27:
            split = desc.rfind("；", 0, 29)
            if split < 16:
                split = 26
            l1, l2 = desc[:split + 1], desc[split + 1:]
            d.text((1656, yy + 26), l1, font=font(17), fill="#A9B7C7")
            d.text((1656, yy + 48), l2, font=font(17), fill="#A9B7C7")
        else:
            d.text((1656, yy + 26), desc, font=font(17), fill="#A9B7C7")
        yy += 112
    d.text((82, 1448), "工程边界：肩关节水平静载约42 N·m，常见20 kg·cm小舵机不足以承载3 kg；升降丝杠/保持制动、相机FOV和夹爪抓取均未验证。", font=font(21), fill=INK)
    out = OUT / "A_arm_detail.png"
    im.convert("RGB").save(out, optimize=True)
    return out


def motion_sequence():
    W, H = 2400, 1010
    im = Image.new("RGBA", (W, H), PAGE)
    d = ImageDraw.Draw(im)
    res = MOTION.get("results", {})
    checks = res.get("joint_angle_checks", {})
    tip = res.get("tip_marker_final_measured_mm", [500.0, 1845.0])
    err = res.get("tip_marker_error_mm", 0.0)
    lift = res.get("lift_checks", {})
    lift_text = "/".join("%+.0f" % (v.get("dy_max_mm", 0.0)) for v in lift.values())
    d.text((80, 30), "项目B ｜ 成员A · SolidWorks Motion 实测", font=font(24, True), fill=BLUE)
    d.text((80, 66), "4 s 升降+关节臂：折叠收拢 → 高位目标", font=font(49, True), fill=INK)
    d.text((80, 134), "3个 AEMLinearMotor（三级各上移300 mm）+ 3个 AEMRotationalMotor（肩/肘/腕）；每个时刻由求解姿态导出", font=font(24), fill=MUTED)
    times = [0, 1, 2, 3, 4]
    labels = ["0 s｜折叠/升降收拢", "1 s｜升举并展开", "2 s｜高位联动", "3 s｜接近顶层目标", "4 s｜高位目标位"]
    tile_w = 430
    gap = 30
    x0 = 80
    ytop = 208
    for k, (t, lab) in enumerate(zip(times, labels)):
        x = x0 + k * (tile_w + gap)
        rounded_card(im, (x, ytop, x + tile_w, ytop + 480), radius=22)
        fp = FRAMES / ("frame_%03d.png" % (t * 10))
        frame = auto_crop(Image.open(fp).convert("RGB"), pad=16)
        fit_paste(im, frame, (x + 20, ytop + 16, x + tile_w - 20, ytop + 392))
        d = ImageDraw.Draw(im)
        d.text((x + 24, ytop + 405), lab, font=font(25, True), fill=INK)
    d = ImageDraw.Draw(im)
    d.rounded_rectangle((80, 724, 2320, 904), radius=24, fill="#E1EAF5", outline="#CFDCEC", width=2)
    d.text((112, 738), "SolidWorks Motion 求解实测｜IComponent2.Transform2 / GetBox", font=font(26, True), fill=BLUE)
    metrics = [("%+.2f°" % checks.get("UpperArm", {}).get("delta_deg", 0.0), "肩组件总转动"),
               ("%+.2f°" % checks.get("Forearm", {}).get("delta_deg", 0.0), "前臂组件累计转动"),
               ("%+.2f°" % checks.get("WristGripper", {}).get("delta_deg", 0.0), "腕组件累计转动"),
               ("(%.1f, %.1f)" % (tip[0], tip[1]), "末端中心 / mm")]
    for i, (val, txt) in enumerate(metrics):
        xx = 114 + i * 425
        fs = 37 if i == 3 else 42
        d.text((xx, 782), val, font=font(fs, True), fill=GREEN)
        d.text((xx, 850), txt, font=font(22), fill=INK)
    d.text((1880, 780), "算例 4.0 s", font=font(23, True), fill=INK)
    d.text((1880, 812), "各级Y向实测 %s mm" % (lift_text or "+300/+600/+900"), font=font(18), fill=INK)
    d.text((1880, 840), "41帧 @ 10 fps", font=font(20), fill=INK)
    d.text((1880, 866), "末端/解析FK误差 %.3f mm" % err, font=font(18), fill=MUTED)
    d.text((88, 946), "边界：3线性+3旋转马达真实驱动；J1回转台、夹爪、四轮未驱动，无载荷/接触/柔性/丝杠或舵机动力学；本运动学结果不等同于实机承载与安全验证。", font=font(21), fill=MUTED)
    out = OUT / "A_motion_sequence.png"
    im.convert("RGB").save(out, optimize=True)
    return out


def vision_qr_workflow():
    """说明固定车头相机的位置、二维码识别对象和“先识别后动作”的接口边界。"""
    W, H = 2400, 1280
    im = Image.new("RGBA", (W, H), PAGE)
    d = ImageDraw.Draw(im)
    d.text((80, 32), "项目B ｜ 成员A · 结构与机构 ｜ 相机与二维码接口说明", font=font(24, True), fill=BLUE)
    d.text((80, 70), "固定车头相机：识别的是投递点/格口，识别在升降和伸臂之前", font=font(48, True), fill=INK)
    d.text((82, 140), "相机不随机械臂或三级升降躯干移动；流程证据来自团队仓库的 state_machine.py、simulation.py、vision.py 与 station_3d.json。", font=font(23), fill=MUTED)

    rounded_card(im, (60, 194, 1120, 930), radius=28)
    d.text((92, 218), "相机装在哪里：固定车头、前向", font=font(31, True), fill=INK)
    d.text((92, 258), "示意图，非加工图；镜头高度/俯仰与FOV需C/D现场标定", font=font(18), fill=MUTED)
    # 地面与车体示意（只画固定相机所在的车头部分）
    d.rounded_rectangle((150, 560, 780, 835), radius=24, fill="#202A34", outline="#111A23", width=3)
    d.rounded_rectangle((185, 600, 745, 742), radius=18, fill="#303D49")
    for x in (300, 635):
        d.ellipse((x - 55, 788, x + 55, 898), fill="#11161B", outline="#596774", width=4)
        d.ellipse((x - 22, 821, x + 22, 865), fill="#98A4B1", outline="#FF7A1A", width=3)
    d.rounded_rectangle((400, 490, 668, 552), radius=14, fill="#222C36", outline="#4B5866", width=3)
    d.rounded_rectangle((416, 486, 620, 496), radius=4, fill=ORANGE)
    for x, r in ((460, 22), (548, 22), (628, 13)):
        d.ellipse((x - r, 521 - r, x + r, 521 + r), fill="#0D1B28", outline="#9AA6B3", width=3)
        d.ellipse((x - r // 2, 521 - r // 2, x + r // 2, 521 + r // 2), fill="#1E5D8C")
    d.line((458, 470, 458, 486), fill=ORANGE, width=4)
    d.line((628, 470, 628, 486), fill=ORANGE, width=4)
    d.text((92, 320), "固定相机（前视，不随臂动）", font=font(23, True), fill=ORANGE)
    d.line((385, 332, 468, 478), fill=ORANGE, width=3)
    d.polygon([(468, 478), (447, 472), (459, 456)], fill=ORANGE)
    # 前方固定扫描牌与视线
    d.line((668, 521, 907, 505), fill=GREEN, width=3)
    for t in (0.15, 0.30, 0.45, 0.60, 0.75):
        x = 668 + (907 - 668) * t
        y = 521 + (505 - 521) * t
        d.ellipse((x - 2, y - 2, x + 2, y + 2), fill=GREEN)
    d.polygon([(907, 505), (889, 499), (894, 516)], fill=GREEN)
    rounded_card(im, (900, 352, 1088, 588), radius=16, fill="#FFFFFF", outline="#C7D2DE")
    d.text((925, 365), "目标点二维码", font=font(18, True), fill=INK)
    # 简化二维码图案，仅表达“码贴在固定扫描牌上”
    qx, qy, qs, n = 928, 405, 132, 11
    cell = qs / n
    d.rectangle((qx - 8, qy - 8, qx + qs + 8, qy + qs + 8), fill="#FFFFFF")
    for i in range(n):
        for j in range(n):
            if i < 3 and j < 3 or i < 3 and j >= n - 3 or i >= n - 3 and j < 3:
                on = not (i == 1 and j == 1) if i < 3 and j < 3 else True
                if (i in (0, 2) or j in (0, 2)):
                    on = True
                if i == 1 and j == 1:
                    on = False
            else:
                on = ((i * 7 + j * 5 + (i * j) % 3) % 4 == 0)
            if on:
                d.rectangle((qx + j * cell, qy + i * cell, qx + (j + 1) * cell, qy + (i + 1) * cell), fill="#131A22")
    d.text((913, 548), "如 AGV-BIN-001", font=font(16), fill=INK)
    d.text((898, 606), "停靠点/低位柜口固定扫描牌", font=font(20, True), fill=INK)
    d.text((898, 636), "安装位置与俯仰由C/D联调标定", font=font(17), fill=MUTED)
    d.text((150, 704), "模型位置：相机机身x=282..320、y=221..347、z=±48 mm；", font=font(18), fill="#AEBBC8")
    d.text((150, 732), "镜头中心y≈331 mm；固定车头前挡板内侧，LiDAR上方。", font=font(18), fill="#AEBBC8")

    rounded_card(im, (1150, 194, 2340, 930), radius=28, fill="#FFFFFF", outline="#D8E0EA")
    d.text((1182, 218), "识别顺序：先扫码，成功后才允许后续动作", font=font(31, True), fill=INK)
    d.text((1182, 258), "团队当前状态机：START → PLAN → DRIVE → IDENTIFY → DROP → DONE", font=font(20), fill=MUTED)
    # 步骤1
    rounded_card(im, (1190, 300, 2296, 384), radius=16, fill="#EAF2FB", outline="#C9DBEE")
    d.text((1210, 313), "① DRIVE｜到位停稳", font=font(24, True), fill=BLUE)
    d.text((1210, 348), "固定相机随车体停稳；升降躯干收拢、关节臂折叠，识别前不抬臂。", font=font(19), fill=INK)
    d.polygon([(1700, 384), (1740, 384), (1720, 411)], fill="#6C8197")
    # 步骤2
    rounded_card(im, (1190, 414, 2296, 512), radius=16, fill="#EAF2FB", outline="#C9DBEE")
    d.text((1210, 428), "② IDENTIFY｜固定前视相机识别", font=font(24, True), fill=BLUE)
    d.text((1210, 465), "decode_qr(image)：校验当前停靠点是不是订单指定投递点；对象是投递点/格口身份码，不是AGV自身ID。", font=font(18), fill=INK)
    # 分支
    d.line((1720, 512, 1720, 536), fill="#6C8197", width=3)
    d.line((1480, 536, 1960, 536), fill="#6C8197", width=3)
    d.line((1480, 536, 1480, 556), fill=GREEN, width=3)
    d.line((1960, 536, 1960, 556), fill="#D6564A", width=3)
    rounded_card(im, (1190, 556, 1724, 722), radius=16, fill="#EFFAF5", outline="#8ED3B7")
    d.text((1210, 570), "成功：qr_success = true", font=font(23, True), fill=GREEN)
    d.text((1210, 607), "进入 DROP；识别通过后，才允许：", font=font(18), fill=INK)
    d.text((1210, 639), "三级升降 → 关节臂展开 → 夹爪投放", font=font(19, True), fill=INK)
    d.text((1210, 676), "固定相机仍在车头，不随臂上升或前伸。", font=font(17), fill=MUTED)
    rounded_card(im, (1756, 556, 2296, 722), radius=16, fill="#FFF3F1", outline="#E5A59D")
    d.text((1776, 570), "失败：qr_success = false", font=font(23, True), fill="#C94B3F")
    d.text((1776, 607), "累计重试；超过 qr_max_retries = 3", font=font(18), fill=INK)
    d.text((1776, 639), "→ SAFE_STOP（安全停车）", font=font(21, True), fill="#C94B3F")
    d.text((1776, 676), "固定相机看不到高处层口上的码。", font=font(17), fill=MUTED)
    rounded_card(im, (1190, 754, 2296, 842), radius=16, fill="#111A23", outline="#263443")
    d.text((1210, 767), "固定相机 ≠ 随臂相机", font=font(23, True), fill=ORANGE)
    d.text((1210, 800), "二维码若贴在各层高处货架格口或包裹上：需腕部随臂相机，并把流程改为“抬臂/前伸 → 识别 → 抓取/投放”。", font=font(18), fill="#DDE6EF")
    d.text((1190, 858), "证据：modules/state_machine.py、modules/simulation.py、modules/vision.py、config/station_3d.json、data/b_sensor_spec.json", font=font(17), fill=MUTED)
    d.text((1190, 888), "相机标称图像640×480 BGR、QR识别距离0.15–0.5 m，来自团队 b_sensor_spec.json；本A包未实现decode_qr。", font=font(17), fill=MUTED)

    rounded_card(im, (60, 960, 2340, 1222), radius=24, fill="#E1EAF5", outline="#CFDCEC")
    d.text((92, 978), "四个口径（答辩时直接按这四句回答）", font=font(25, True), fill=BLUE)
    notes = [
        "1. 识别哪里的二维码：目标投递点/格口自身身份码（D6货物码），例如团队配置中的 AGV-BIN-001；每个投递点唯一，货架/层位由配置字段承载。不是AGV自身ID。",
        "2. 什么时候识别：到站停稳后先 IDENTIFY；固定前视相机 decode_qr 成功后才进入 DROP，之后才是升降躯干、关节臂和夹爪动作。",
        "3. 相机跟着上升吗：不跟。固定车头相机不随机械臂/升降移动；若相机装到腕部，则时序变成先抬臂再识别，团队当前流程会被改变。",
        "4. 最大限制：固定前视只看停靠点/低位柜口的固定扫描牌。高处每层格口或包裹上的二维码，固定相机看不到；腕部相机方案需另做且本包未实施。",
    ]
    yy = 1022
    for note in notes:
        d.text((96, yy), note, font=font(21), fill=INK)
        yy += 43
    d.text((96, 1190), "A包边界：只建立相机安装结构、视场口径与接口说明；decode_qr/识别验证属D，状态机和SAFE_STOP属C。本包没有修改团队代码，也没有把以上示意当作识别成功率证据。", font=font(18), fill=MUTED)
    out = OUT / "A_vision_qr_workflow.png"
    im.convert("RGB").save(out, optimize=True)
    return out


if __name__ == "__main__":
    raise SystemExit("旧版图卡入口已停用：请运行 python scripts/build_grasp_figures.py。本文件仅供新版导入绘图工具。")
