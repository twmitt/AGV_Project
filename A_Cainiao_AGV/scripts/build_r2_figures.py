# -*- coding: utf-8 -*-
"""AGV-A03-R2 总览与细节图（全部为SolidWorks 2022实拍）。"""
from __future__ import annotations
from pathlib import Path
from PIL import Image, ImageDraw, ImageEnhance
import build_report_figures as oldfig

ROOT = Path(__file__).resolve().parents[1]
OUTD = ROOT / "outputs"; PREV = OUTD / "solidworks_r2" / "previews"
PAGE, INK, MUTED, BLUE, ORANGE, GREEN = (oldfig.PAGE, oldfig.INK, oldfig.MUTED, oldfig.BLUE, oldfig.ORANGE, oldfig.GREEN)
font, auto_crop, fit_paste, rounded_card = (oldfig.font, oldfig.auto_crop, oldfig.fit_paste, oldfig.rounded_card)


def img(name, crop=None, bright=1.0):
    im = Image.open(PREV / name).convert("RGB")
    if crop:
        im = im.crop(crop)
    im = auto_crop(im, pad=24)
    if bright != 1.0:
        im = ImageEnhance.Brightness(im).enhance(bright)
        im = ImageEnhance.Contrast(im).enhance(1.12)
    return im


def overview():
    W, H = 2400, 1500
    im = Image.new("RGBA", (W, H), PAGE); d = ImageDraw.Draw(im)
    d.text((80, 28), "项目B ｜ 成员A · 结构与机构 ｜ SolidWorks 2022 实拍", font=font(24, True), fill=BLUE)
    d.text((80, 64), "AGV-A03-R2：臂后移90 mm · 货台400×320 · 相机锁2台", font=font(49, True), fill=INK)
    d.text((82, 134), "按确认方案升级：转台/两段臂/腕部相机头/两指整体后移90 mm；货台从前甲板向后、向前扩展；现有包裹随夹爪中心后移，前端留出更多包裹空间。", font=font(22), fill=MUTED)
    rounded_card(im, (60, 190, 1000, 1300), radius=28)
    rounded_card(im, (1020, 190, 1500, 1300), radius=28)
    rounded_card(im, (1520, 190, 2340, 1300), radius=28, fill="#111A23", outline="#263443")
    fit_paste(im, img("r2_overview_iso.png"), (82, 215, 978, 1272))
    fit_paste(im, img("r2_overview_front.png"), (1042, 215, 1478, 1272))
    d = ImageDraw.Draw(im)
    d.text((1552, 222), "臂后移 + 货台扩大，四处已落实", font=font(29, True), fill="#FFFFFF")
    d.text((1554, 263), "R2主模型是SW实拍，不是草图；相机口径按2个模块锁死", font=font(17), fill="#98A9BC")
    items = [
        ("01", GREEN, "货物就在机器人自己车上", [
            "货台400×320 mm；货箱仍260×220×160，底面y=505 mm坐在货台；",
            "货箱x=225–485随夹爪中心后移；前端留约115×300 mm空间；PCB移右后。"]),
        ("02", ORANGE, "夹爪改干净：掌座 + 直指平行两指", [
            "保留腕部相机头光学件；新做掌座、圆角长槽和绿色状态灯；",
            "两指沿Z滑动配合，单指行程80 mm；当前保持开启。"]),
        ("03", "#8EDCFF", "相机锁死2台（模块），前向相机已删除", [
            "腕部WristCameraHead（不动，读AGV-BIN-/RACK-）；",
            "车头下视DownCamera（x=+595、z=0、光轴朝下，读LMK-）；LiDAR不计入。"]),
        ("04", ORANGE, "关节臂把腕部举到高位", [
            "转台/臂/腕/两指整体后移90 mm；腕轴(305,2250) mm；",
            "夹爪中心x=355 mm正对货箱中心；整机最高约2368 mm。"]),
    ]
    yy = 320
    for num, col, title, lines in items:
        d.rounded_rectangle((1552, yy, 1594, yy + 42), radius=11, fill=col)
        bb = d.textbbox((0, 0), num, font=font(19, True))
        d.text((1573 - (bb[2]-bb[0])/2, yy + 21 - (bb[3]-bb[1])/2 - bb[1]), num, font=font(19, True), fill="#0B1118")
        d.text((1610, yy - 5), title, font=font(23, True), fill="#FFFFFF")
        d.text((1560, yy + 48), lines[0], font=font(18), fill="#BECBD8")
        d.text((1560, yy + 79), lines[1], font=font(18), fill="#BECBD8")
        yy += 222
    d = ImageDraw.Draw(im)
    # specs band
    d.rounded_rectangle((60, 1325, 2340, 1408), radius=20, fill="#E1EAF5", outline="#CFDCEC", width=2)
    specs = [("90 mm", "转台/整臂后移"), ("400×320", "前甲板货台 mm"), ("260×220×160", "货箱仍不改尺寸"),
             ("305, 2250", "腕轴 x,y / mm"), ("2 模块", "相机：腕部+下视"), ("LiDAR", "保留 / 不计入相机")]
    xs = [88, 470, 850, 1200, 1555, 1945]
    for (val, txt), xx in zip(specs, xs):
        d.text((xx, 1336), val, font=font(31, True), fill=BLUE); d.text((xx, 1377), txt, font=font(17), fill=MUTED)
    d.text((80, 1422), "总装：15个顶层组件 / 14个配合 / 12类零件；主模型保存为概念姿态（高位展开、货上车、夹爪开启），两指可沿Z滑动80 mm/指；动作链另建STOW↔展开Motion算例，取放闭环为运动学规划层。货箱仍260×220×160，货台前方预留约115×300 mm。", font=font(19), fill=INK)
    d.text((80, 1452), "边界：货箱用Lock锁在货台上，只表达“放在自己车上”；没有接触/摩擦/承载/重力/动力学求解，倾覆为静载手算。相机FOV/内参为设计标称基线，不是实测标定；LiDAR不计入2个相机模块。", font=font(18), fill=MUTED)
    out = OUTD / "A03R2_overview.png"; im.convert("RGB").save(out, optimize=True); return out


def detail():
    W, H = 2400, 1540
    im = Image.new("RGBA", (W, H), PAGE); d = ImageDraw.Draw(im)
    d.text((80, 28), "项目B ｜ 成员A · 结构与机构 ｜ AGV-A03-R2 细节实拍", font=font(24, True), fill=BLUE)
    d.text((80, 64), "夹爪改净 · 货上自己车 · 车头前向改下视", font=font(52, True), fill=INK)
    d.text((82, 134), "全部来自R2 SolidWorks总装；下视相机安装位置图为看清相机临时隐藏货台/货箱，仅影响该张渲染，不代表模型缺件。", font=font(22), fill=MUTED)
    boxes = [(60, 190, 800, 1460), (820, 190, 1560, 1460), (1580, 190, 2340, 1460)]
    for b in boxes:
        rounded_card(im, b, radius=28)
    d = ImageDraw.Draw(im)
    # 01 gripper front
    d.text((82, 208), "01 夹爪正视｜掌座 + 直指平行两指", font=font(24, True), fill=INK)
    fit_paste(im, img("r2_gripper_front.png"), (82, 250, 778, 1320))
    d.text((82, 1342), "两指直指、收尖、圆角指尖；内侧橙色胶垫。", font=font(18), fill=MUTED)
    d.text((82, 1372), "沿Z滑动配合，单指行程80 mm（闭合可夹220 mm货箱）；", font=font(18), fill=MUTED)
    d.text((82, 1402), "本姿态保持开启，货箱不在爪下。", font=font(18), fill=MUTED)
    # 02 cargo and installed camera context
    d.text((842, 208), "02 货箱坐在自己车前货台", font=font(24, True), fill=INK)
    fit_paste(im, img("r2_cargo_platform.png"), (840, 248, 1540, 735))
    d.text((842, 750), "货台x=210–610、z=±160，400×320 mm；", font=font(18), fill=MUTED)
    d.text((842, 780), "货箱后移至x=225–485、底面y=505，前端预留约115 mm。", font=font(18), fill=MUTED)
    d.line((845, 818, 1535, 818), fill="#D5DFEA", width=2)
    d.text((842, 834), "03 下视相机装车位置（隐藏货台/货箱示意）", font=font(23, True), fill=INK)
    ctx = img("r2_down_camera_context_front.png", crop=(450, 620, 1700, 1400), bright=2.3)
    fit_paste(im, ctx, (840, 882, 1540, 1265))
    d.text((842, 1280), "已前移到前防撞梁前方、z=0居中；", font=font(18), fill=MUTED)
    d.text((842, 1310), "x=+595 mm，光轴竖直向下（前倾0°）；", font=font(18), fill=MUTED)
    d.text((842, 1340), "光学参考高y=320 mm，镜头前玻璃y=300 mm。", font=font(18), fill=MUTED)
    d.text((842, 1372), "此张隐藏货台/货箱以露出相机，模型已按避让方案前移。", font=font(17), fill=ORANGE)
    # 03 camera part views
    d.text((1602, 208), "04 下视相机本体｜光轴竖直向下", font=font(24, True), fill=INK)
    fit_paste(im, img("r2_down_camera_part_side.png"), (1604, 250, 1860, 870))
    fit_paste(im, img("r2_down_camera_part_bottom.png"), (1882, 290, 2320, 870))
    d.text((1718, 885), "侧视：镜头在最下端", font=font(18), fill=MUTED)
    d.text((2060, 885), "仰视：圆形玻璃镜头", font=font(18), fill=MUTED)
    d.line((1605, 930, 2320, 930), fill="#D5DFEA", width=2)
    d.text((1602, 952), "安装高度：光学参考点0.32 m（前玻璃0.30 m）", font=font(21, True), fill=INK)
    d.text((1602, 992), "安装位置：前防撞梁前方，z=0居中，避开回转台/四轮/货台", font=font(20), fill=INK)
    d.text((1602, 1034), "相机总数锁死2台（模块）：", font=font(21, True), fill=BLUE)
    d.text((1602, 1074), "① 腕部 WristCameraHead：随臂，读 AGV-BIN- / RACK-", font=font(19), fill=MUTED)
    d.text((1602, 1108), "② 车头下视 DownCamera：z=0，读地面 LMK-", font=font(19), fill=MUTED)
    d.text((1602, 1142), "LiDAR保留，但不计入摄像头。", font=font(20, True), fill=ORANGE)
    d.text((1602, 1186), "FOV/内参/fx/fy/cx/cy/畸变详见JSON；", font=font(18), fill=MUTED)
    d.text((1602, 1216), "为设计标称基线，不是实测标定；", font=font(18), fill=MUTED)
    d.text((1602, 1246), "畸变系数0是理想针孔零基线。", font=font(18), fill=MUTED)
    # footer
    d.text((80, 1482), "相机口径：前向相机已删除，全车只有腕部+车头下视2个相机模块；LiDAR另计且不是摄像头。R2主模型为概念姿态静态装配；货箱Lock在货台；无接触/承载/重力求解。", font=font(18), fill=INK)
    out = OUTD / "A03R2_detail.png"; im.convert("RGB").save(out, optimize=True); return out


if __name__ == "__main__":
    for fn in (overview, detail):
        print(fn())
