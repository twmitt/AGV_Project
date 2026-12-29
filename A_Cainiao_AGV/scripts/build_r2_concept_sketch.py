# -*- coding: utf-8 -*-
"""先出概念合成图（不打开SolidWorks）：参考蓝图 + 货放自己甲板货台 + 干净直指两指夹爪。"""
from pathlib import Path
import math
from PIL import Image, ImageDraw, ImageFont, ImageFilter

REF = Path(r"D:\作业\111")
OUTDIR = Path(r"D:\zuoye")
FONT = r"C:\Windows\Fonts\msyh.ttc"
FONTB = r"C:\Windows\Fonts\msyhbd.ttc"

def font(size, bold=False):
    return ImageFont.truetype(FONTB if bold else FONT, int(size))

# ---------- 1) Modify the reference blueprint at 2x for smooth overlays ----------
im = Image.open(REF).convert("RGB")
W0, H0 = im.size
S = 2
hi = im.resize((W0*S, H0*S), Image.LANCZOS)
d = ImageDraw.Draw(hi)
BG = (63, 80, 88)
LINE = "#E5EDF5"
DARK = "#1A232C"
DARK2 = "#24313C"
ORANGE = "#F28C28"
ORANGE2 = "#FFB25A"

def P(pts): return [(int(x*S), int(y*S)) for x, y in pts]
def rect(box, fill, outline=None, width=2, radius=0):
    b = [int(v*S) for v in box]
    if radius:
        d.rounded_rectangle(b, radius=int(radius*S), fill=fill, outline=outline, width=int(width*S))
    else:
        d.rectangle(b, fill=fill, outline=outline, width=int(width*S))
def poly(pts, fill, outline=None, width=2):
    d.polygon(P(pts), fill=fill)
    if outline:
        d.line(P(pts + [pts[0]]), fill=outline, width=int(width*S), joint="curve")
def line(pts, fill, width=2):
    d.line(P(pts), fill=fill, width=int(width*S), joint="curve")

# 1a. erase old spindly gripper below camera head (background is flat there)
rect((268, 318, 548, 610), BG)

# 1b. onboard cargo platform on the front deck
# base parallelogram of box (sitting on deck): b0 front-left, b1 back-left, b2 back-right, b3 front-right
b0, b1, b2, b3 = (340, 770), (480, 715), (660, 760), (520, 820)
plat = [(316, 785), (470, 698), (685, 751), (536, 839)]
poly([(p[0], p[1]+9) for p in plat], "#0F1B23", outline=LINE, width=3)   # platform edge thickness
poly(plat, "#1D2A34", outline=ORANGE, width=4)                           # platform with orange perimeter
poly([(p[0]+(4 if p[0]<500 else -4), p[1]+4) for p in plat], "#223541", outline="#8FA0AC", width=1)
# small anti-slip strips on platform (subtle)
for k in range(3):
    yy = 735 + k*22
    line([(382+k*8, yy), (530+k*8, yy+34)], "#2E4754", 2)

# 1c. big cardboard carton on the platform
hvec = (0, 130)
p0, p1, p2, p3 = (340, 640), (480, 585), (660, 630), (520, 690)
q0 = (p0[0], p0[1]+hvec[1]); q1 = (p1[0], p1[1]+hvec[1]); q2 = (p2[0], p2[1]+hvec[1]); q3 = (p3[0], p3[1]+hvec[1])
# visible lower-left face (p0,p3,q3,q0) and lower-right face (p3,p2,q2,q3)
poly([p0, p3, q3, q0], "#A97B52", outline="#5B3D27", width=3)
poly([p3, p2, q2, q3], "#8B6241", outline="#5B3D27", width=3)
poly([p0, p1, p2, p3], "#D7B083", outline="#6A4A32", width=3)
# tape strip across top
v1 = (p1[0]-p0[0], p1[1]-p0[1]); v2 = (p3[0]-p0[0], p3[1]-p0[1])
def top_pt(a, b): return (p0[0]+a*v1[0]+b*v2[0], p0[1]+a*v1[1]+b*v2[1])
poly([top_pt(0.40, 0.02), top_pt(0.58, 0.02), top_pt(0.58, 0.98), top_pt(0.40, 0.98)], "#EAD2A9", outline="#C8A878", width=1)
# white label on top
poly([top_pt(0.64, 0.20), top_pt(0.82, 0.20), top_pt(0.82, 0.58), top_pt(0.64, 0.58)], "#F3EFE4", outline="#B99C78", width=1)
# a small orange strap down right face for "own vehicle cargo" clarity
poly([(556, 652), (574, 657), (574, 787), (556, 782)], "#D97A22", outline="#8F4F16", width=1)
# highlight folds on top
line([p0, p1], "#F2D9B2", 2)
line([p0, p3], "#F2D9B2", 2)

# 1d. clean parallel two-finger gripper hanging below the camera head
# wrist neck/cuff
rect((392, 314, 460, 348), DARK2, outline=LINE, width=3, radius=8)
rect((400, 337, 452, 352), "#8C9AA8", outline=LINE, width=2, radius=5)
# gripper palm / actuator body
rect((342, 347, 544, 392), DARK, outline=LINE, width=3, radius=15)
rect((398, 354, 488, 386), "#2C3A47", outline="#C3CED9", width=2, radius=8)
rect((414, 365, 472, 374), ORANGE, outline="#FFD6A4", width=2, radius=3)
# two straight tapered fingers
fingerL = [(351, 389), (392, 389), (385, 560), (379, 574), (361, 574), (355, 560)]
fingerR = [(491, 389), (532, 389), (528, 560), (522, 574), (504, 574), (498, 560)]
for fp in (fingerL, fingerR):
    poly(fp, "#18212A", outline=LINE, width=3)
# rounded finger tips
for cxx in (370, 513):
    d.ellipse(((cxx-10)*S, (563)*S, (cxx+10)*S, (578)*S), fill="#18212A", outline=LINE, width=3*S)
# silver bands near finger roots
poly([(354, 393), (388, 393), (388, 407), (355, 407)], "#AEBBC8", outline=LINE, width=1)
poly([(495, 393), (529, 393), (527, 407), (495, 407)], "#AEBBC8", outline=LINE, width=1)
# orange rubber pads on inner faces
poly([(374, 414), (385, 414), (379, 550), (368, 550)], ORANGE, outline="#FFD39E", width=1)
poly([(498, 414), (508, 414), (517, 550), (506, 550)], ORANGE, outline="#FFD39E", width=1)
# a small green status light on palm
rect((510, 360, 523, 368), "#39D99A", radius=3)

# 1e. numbered markers
def marker(x, y, num, color):
    r = 19
    d.ellipse(((x-r)*S, (y-r)*S, (x+r)*S, (y+r)*S), fill=color, outline="#FFFFFF", width=3*S)
    ft = font(24, True)
    txt = str(num)
    bb = d.textbbox((0,0), txt, font=ft)
    d.text(((x)*S-(bb[2]-bb[0])/2, (y)*S-(bb[3]-bb[1])/2-bb[1]), txt, font=ft, fill="#0B1118")
marker(642, 694, 1, ORANGE)
marker(566, 424, 2, "#65D6FF")
# thin pointers
line([(624, 675), (616, 706)], "#FFFFFF", 2)
line([(549, 428), (536, 430)], "#FFFFFF", 2)

# downscale modified reference
mod = hi.resize((W0, H0), Image.LANCZOS)
mod.save(OUTDIR / "_concept_reference_modified.png")

# ---------- 2) Compose concept board ----------
BW, BH = 2400, 1640
board = Image.new("RGB", (BW, BH), "#15242C")
bd = ImageDraw.Draw(board)
# subtle top gradient band
for y in range(0, 250):
    t = y / 250.0
    col = (int(18+10*t), int(33+12*t), int(41+12*t))
    bd.line((0, y, BW, y), fill=col)
# header
bd.text((72, 35), "项目B ｜ 成员A · 概念合成草稿（先看图，还不是CAD）", font=font(26, True), fill="#6DB8E8")
bd.text((70, 76), "AGV-A03-R2 方向图：货放自己车上 + 夹爪改净 + 相机锁2台", font=font(58, True), fill="#FFFFFF")
bd.text((74, 154), "在参考蓝图上合成：货放自己甲板货台，夹爪改直指平行两指；相机锁死2台——腕部相机头不动 + 车头前向改下视，LiDAR保留但不计入摄像头。",
        font=font(23), fill="#A8B8C4")
# left: modified reference image
bx, by = 66, 222
board.paste(mod, (bx, by))
# a subtle border around the image panel
bd.rectangle((bx-6, by-6, bx+W0+6, by+H0+6), outline="#3B4F5B", width=3)
# small caption under image
bd.text((bx+8, by+H0+16), "示意图：在参考蓝图上直接合成，非最终CAD；尺寸、结构与细部等你确认方向后再用SolidWorks建模。", font=font(19), fill="#93A7B5")

# right panel
px0, py0, px1, py1 = 1320, 220, 2350, 1580
bd.rounded_rectangle((px0, py0, px1, py1), radius=26, fill="#1D2E37", outline="#46606D", width=3)
x = px0 + 38
y = py0 + 28
bd.text((x, y), "方向已确认：货上车 + 夹爪改净 + 相机锁2台", font=font(31, True), fill="#FFFFFF"); y += 62

def badge(xx, yy, n, color, r=20):
    bd.ellipse((xx-r, yy-r, xx+r, yy+r), fill=color, outline="#FFFFFF", width=3)
    ft = font(25, True); bb = bd.textbbox((0,0), str(n), font=ft)
    bd.text((xx-(bb[2]-bb[0])/2, yy-(bb[3]-bb[1])/2-bb[1]), str(n), font=ft, fill="#0B1118")

badge(x+18, y+18, 1, ORANGE)
bd.text((x+48, y-2), "货物放到机器人自己车上", font=font(27, True), fill="#FFFFFF"); y += 44
for txt in ["货箱直接坐在前甲板新增的“车载货台”上，带低挡边和橙色围边；",
            "不再吊在夹爪下面当挂件；机器人带着自己的货走，取放更合理。"]:
    bd.text((x+48, y), txt, font=font(20), fill="#C2D0DA"); y += 32
y += 24

badge(x+18, y+18, 2, "#65D6FF")
bd.text((x+48, y-2), "夹爪改成干净的直指平行两指", font=font(27, True), fill="#FFFFFF"); y += 44
for txt in ["两指细长、直段收尖、圆角指尖+橙色胶垫；左右对称，不再弯黑钩/大黑块；",
            "相机头保留在两指上方；开口和指长在方向确认后再用SW精调。"]:
    bd.text((x+48, y), txt, font=font(20), fill="#C2D0DA"); y += 32
y += 30

bd.text((x, y), "参考图特征保留；相机总数口径已锁定", font=font(25, True), fill="#FFB25A"); y += 40
for txt in ["大花纹宽胎四轮  ·  宽低底盘  ·  粗壮关节臂+大圆筒关节  ·  腕部方形相机头",
            "相机锁死2台（模块）：腕部相机头不动 + 车头下视；LiDAR保留、不计入；臂展开高度 >1.8 m。"]:
    bd.text((x, y), txt, font=font(19), fill="#C2D0DA"); y += 30
y += 22

# gripper closeup inset card
inset = (px0+34, y, px1-34, py1-26)
bd.rounded_rectangle(inset, radius=20, fill="#15242C", outline="#3C5562", width=2)
ix, iy = inset[0]+22, inset[1]+18
bd.text((ix, iy), "夹爪放大：直指平行两指 + 橙色胶垫", font=font(25, True), fill="#FFFFFF")
# crop gripper from modified hi-res (original coords 300..590, 300..600) and fit left
crop = hi.crop((int(300*S), int(298*S), int(590*S), int(604*S)))
ch = 390
cw = int(crop.width * ch / crop.height)
crop = crop.resize((cw, ch), Image.LANCZOS)
imgx, imgy = ix, iy+46
board.paste(crop, (imgx, imgy))
bd = ImageDraw.Draw(board)
tx = imgx + cw + 28
ty = imgy + 12
for txt, col in [("① 直的，不再做弯钩", "#FFFFFF"), ("② 长指收尖，圆角指尖", "#FFFFFF"),
                 ("③ 内侧橙色胶垫，夹大货", "#FFFFFF"), ("④ 两指平行开合", "#FFFFFF"),
                 ("⑤ 相机头在上方，不遮挡", "#FFFFFF")]:
    bd.text((tx, ty), txt, font=font(21), fill=col); ty += 42
bd.text((tx, ty+18), "指长/开口/行程等你看完图后再定；", font=font(18), fill="#93A7B5")
bd.text((tx, ty+46), "确认方向后我再做SW建模，不再先花时间乱建。", font=font(18), fill="#93A7B5")

# camera-lock mini schematic cards inside the lower blank of the inset
sep_y = imgy + ch + 24
bd.line((ix, sep_y, inset[2] - 22, sep_y), fill="#304654", width=2)
bd.text((ix, sep_y + 14), "相机锁死 2 台（模块）｜腕部不动 + 车头前向改下视", font=font(23, True), fill="#FFFFFF")
card_top = sep_y + 52
card_bottom = inset[3] - 20
card_w = (inset[2] - 22 - ix - 18) // 2

# Card 1: wrist camera, schematic + short spec
c1x0, c1x1 = ix, ix + card_w
bd.rounded_rectangle((c1x0, card_top, c1x1, card_bottom), radius=14, fill="#111E26", outline="#314B59", width=2)
bd.text((c1x0 + 18, card_top + 12), "腕部相机头 WristCameraHead · 1个模块", font=font(19, True), fill="#FFD4A8")
arm_x = c1x0 + 62
bd.line((arm_x, card_top + 62, arm_x, card_top + 150), fill="#B7C5D1", width=16)
bd.rectangle((arm_x - 32, card_top + 138, arm_x + 50, card_top + 188), fill="#263640", outline="#D4DEE7", width=2)
bd.ellipse((arm_x + 30, card_top + 148, arm_x + 72, card_top + 190), fill="#173A55", outline="#D4DEE7", width=3)
# forward FOV wedge from wrist camera (nominal +X)
wedge = [(arm_x + 72, card_top + 169), (arm_x + 188, card_top + 106), (arm_x + 188, card_top + 232)]
bd.polygon(wedge, fill=None, outline="#58C7FF", width=2)
bd.line(wedge + [wedge[0]], fill="#58C7FF", width=2)
bd.text((arm_x + 82, card_top + 190), "随臂动 · 朝前", font=font(16), fill="#A8B8C4")
tx1 = c1x0 + 262
ty1 = card_top + 58
for txt, col in [("负责：AGV-BIN- 与 RACK-", "#FFFFFF"), ("光轴：工具朝下时水平朝前", "#FFFFFF"), ("俯角：相对水平 0°（基准）", "#FFFFFF"), ("HFOV 80° · 640×480", "#7FD3FF")]:
    bd.text((tx1, ty1), txt, font=font(16), fill=col); ty1 += 30
bd.text((c1x0 + 18, card_bottom - 52), "安装高随臂变化；基准展开位镜头高 2.105 m；", font=font(16), fill="#C2D0DA")
bd.text((c1x0 + 18, card_bottom - 28), "详见 JSON：fx=fy=381.3611 px，畸变设计零基线。", font=font(16), fill="#93A7B5")

# Card 2: new downward front camera, side schematic
c2x0, c2x1 = c1x1 + 18, ix + 2 * card_w + 18
bd.rounded_rectangle((c2x0, card_top, c2x1, card_bottom), radius=14, fill="#111E26", outline="#314B59", width=2)
bd.text((c2x0 + 18, card_top + 12), "车头下视相机 · 1个模块（原前向改下视）", font=font(19, True), fill="#8EDCFF")
ground_y = card_top + 180
chassis_y0, chassis_y1 = card_top + 75, card_top + 120
bd.line((c2x0 + 25, ground_y, c2x1 - 25, ground_y), fill="#9BAFBC", width=3)
bd.rounded_rectangle((c2x0 + 210, chassis_y0, c2x0 + 400, chassis_y1), radius=17, fill="#273944", outline="#D4DEE7", width=3)
bd.ellipse((c2x0 + 258, ground_y - 80, c2x0 + 348, ground_y), fill="#17242D", outline="#D4DEE7", width=8)
# camera pod under the front lip, centered z=0, optical axis straight down
cam_x, cam_y = c2x0 + 374, chassis_y1 + 2
bd.rounded_rectangle((cam_x - 22, cam_y, cam_x + 22, cam_y + 36), radius=7, fill="#182731", outline="#F28C28", width=3)
bd.ellipse((cam_x - 12, cam_y + 22, cam_x + 12, cam_y + 46), fill="#173A55", outline="#8EDCFF", width=2)
bd.line((cam_x, cam_y + 46, cam_x, ground_y), fill="#8EDCFF", width=2)
bd.polygon([(cam_x, cam_y + 46), (cam_x - 66, ground_y), (cam_x + 66, ground_y)], fill=None, outline="#58C7FF", width=2)
bd.line([(cam_x - 66, ground_y), (cam_x + 66, ground_y)], fill="#58C7FF", width=3)
bd.text((cam_x + 44, ground_y - 24), "LMK-", font=font(16, True), fill="#FFD4A8")
bd.text((c2x0 + 24, chassis_y0 + 60), "前", font=font(20, True), fill="#FFFFFF")
tx2 = c2x0 + 20
ty2 = card_top + 204
for txt, col in [("光轴垂直向下，镜头高 0.32 m（0.30–0.35）", "#FFFFFF"), ("允许前倾 ≤10°；z 居中；避开回转台和四轮", "#FFFFFF"), ("HFOV 70° · 640×480 · 读地面 LMK-", "#7FD3FF"), ("LiDAR 保留在车上，但不计入这 2 台相机", "#B8C7D2")]:
    bd.text((tx2, ty2), txt, font=font(15), fill=col); ty2 += 21

# footer
bd.text((70, BH-58), "方向确认：① 货放自己车上的货台  ② 夹爪改成直指平行两指  ③ 相机只算2台：腕部不动 + 车头前向改下视；LiDAR保留不计入。",
        font=font(22, True), fill="#E5EDF5")

out = OUTDIR / "A03R2_概念合成草稿.png"
board.save(out, optimize=True)
print(out, board.size)
