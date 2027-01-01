# -*- coding: utf-8 -*-
"""六层货架补充图示：平面位置（两排六组）+ 单组货架六层正视图。"""
from __future__ import annotations
from PIL import Image, ImageDraw, ImageFont

FONT = r"C:\Windows\Fonts\msyh.ttc"; FONTB = r"C:\Windows\Fonts\msyhbd.ttc"
PAGE="#EEF2F6"; INK="#132235"; MUTED="#607086"; BLUE="#1D5DA8"; ORANGE="#F28A25"


def F(s,b=False): return ImageFont.truetype(FONTB if b else FONT,s)


def _center(draw,box,text,font,fill):
    x0,y0,x1,y1=box; b=draw.textbbox((0,0),text,font=font); w,h=b[2]-b[0],b[3]-b[1]
    draw.text((x0+(x1-x0-w)/2-b[0],y0+(y1-y0-h)/2-b[1]),text,font=font,fill=fill)


def render_six_layer_shelves(params, path):
    W,H=2400,1420
    img=Image.new("RGB",(W,H),PAGE); d=ImageDraw.Draw(img)
    d.text((72,30),"项目B ｜ 成员A · 结构与机构",font=F(24,True),fill=BLUE)
    d.text((72,68),"六层货架系统｜两排六组 · 每组六层",font=F(58,True),fill=INK)
    ss=params["shelf_system"]
    clear_note = ss.get("layer_clear_height_note", "净层高 = 层距 − 板厚0.02 − 安全余量0.01")
    d.text((74,144),"六组六层（2排×3列）；竖向设 L1–L6，层板承载面距地 %s m，层距 %.2f m，%s。" % (" / ".join("%.2f"%v for v in ss["layer_levels_m"]),ss["layer_pitch_m"],clear_note),font=F(23),fill=MUTED)
    # 卡片
    d.rounded_rectangle((60,204,910,1174),radius=26,fill="#FFFFFF",outline="#D5DEE9",width=2)
    d.rounded_rectangle((940,204,2340,1174),radius=26,fill="#FFFFFF",outline="#D5DEE9",width=2)
    d.text((94,226),"① 货架平面布置 ｜ 两排共六组",font=F(28,True),fill=INK)
    # 平面
    m=params["map"]; cw=m["width"]; ch=m["height"]; cell=15; ox=100; oy=296
    grid=[[0]*cw for _ in range(ch)]
    for x in range(cw): grid[0][x]=grid[ch-1][x]=1
    for y in range(ch): grid[y][0]=grid[y][cw-1]=1
    for op in m.get("entrances",[]):
        for x in range(op["x0"],op["x1"]+1): grid[op["row"]][x]=0
    for ob in params["obstacles"]:
        for y in range(ob["y0"],ob["y1"]+1):
            for x in range(ob["x0"],ob["x1"]+1): grid[y][x]=1
    for y in range(ch):
        for x in range(cw):
            x0,y0=ox+x*cell,oy+y*cell; x1,y1=x0+cell,y0+cell
            if grid[y][x]: col="#263547" if (x==0 or y==0 or x==cw-1 or y==ch-1) else "#CBD5E1"
            else: col="#F8FAFC"
            d.rectangle((x0,y0,x1,y1),fill=col)
    # 六组货架高亮
    shelves=[o for o in params["obstacles"] if o.get("type")=="shelf"]
    for ob in shelves:
        x0=ox+ob["x0"]*cell; y0=oy+ob["y0"]*cell; x1=ox+(ob["x1"]+1)*cell; y1=oy+(ob["y1"]+1)*cell
        d.rectangle((x0,y0,x1,y1),fill=BLUE)
        label=ob["id"].split("_")[1]
        _center(d,(x0,y0,x1,y1),label,F(17,True),"white")
    # 其他设施淡色小标签（仅关键项）
    for ob in params["obstacles"]:
        if ob.get("type")=="shelf": continue
        x0=ox+ob["x0"]*cell; y0=oy+ob["y0"]*cell; x1=ox+(ob["x1"]+1)*cell; y1=oy+(ob["y1"]+1)*cell
        color={"locker":"#E39A45","counter":"#5E9B9C","staging":"#8DA477","charging":"#927DB8"}.get(ob.get("type"),"#CBD5E1")
        d.rectangle((x0,y0,x1,y1),fill=color)
        if ob.get("type") in ("stair",""): pass
    for ob in params["obstacles"]:
        if ob.get("type") in ("locker","counter","staging","charging"):
            x0=ox+ob["x0"]*cell; y0=oy+ob["y0"]*cell; x1=ox+(ob["x1"]+1)*cell; y1=oy+(ob["y1"]+1)*cell
            text={"locker":"自提柜","counter":"服务台","staging":"暂存区","charging":"充电"}.get(ob["type"],"")
            _center(d,(x0,y0,x1,y1),text,F(15,True),"white")
    # 起终点
    for key,col,letter in (("start","#14875A","S"),("goal","#2563C4","G")):
        x,y=params[key]; cx=ox+(x+0.5)*cell; cy=oy+(y+0.5)*cell; r=12
        d.ellipse((cx-r,cy-r,cx+r,cy+r),fill=col); _center(d,(cx-r,cy-r,cx+r,cy+r),letter,F(16,True),"white")
    d.text((ox,oy+ch*cell+20),"货架：2排 × 3列 = 6组（蓝色）；每组竖向6层，平面图为地面投影。",font=F(20),fill=INK)
    d.text((ox,oy+ch*cell+57),"六组按上、下两排布置；南侧中部保留作业与回转空间。",font=F(19),fill=MUTED)
    # 右侧：六层正视图
    d.text((980,226),"② 单组货架正视示意 ｜ 六层 L1–L6",font=F(28,True),fill=INK)
    rx0, rx1 = 1130, 1890
    base_y = 1058
    scale = 382.0  # px per m
    top_frame_y = base_y - ss["shelf_frame_height_m"]*scale
    # 背板浅色与地面线
    d.rectangle((rx0+12, top_frame_y-8, rx1-12, base_y+2),fill="#F3F7FB")
    d.line((rx0-80,base_y+8,rx1+80,base_y+8),fill="#9AA9BA",width=4)
    # 六层板与包裹
    shelf_colors=["#DCEBFA","#D8E8FA","#D4E5FA","#D0E2F9","#CCDFF9","#C8DCF8"]
    parcel_specs=[
        [(24,78,30),(135,62,26),(245,92,34),(375,70,28),(482,84,32),(602,66,26)],
        [(30,66,28),(120,90,34),(245,74,30),(350,62,26),(450,88,32),(575,70,28)],
        [(22,86,32),(140,68,26),(238,78,30),(345,92,34),(475,70,28),(582,80,30)],
    ]
    for i,h in enumerate(ss["layer_levels_m"]):
        yy=base_y-h*scale
        # 层板：厚20 mm，按382 px/m比例绘制（约8 px）
        board_px=max(1,round(0.02*scale))
        d.rectangle((rx0-10,yy-2,rx1+12,yy-2+board_px),fill="#E7A75A",outline="#A35A1D",width=2)
        d.rectangle((rx0-10,yy-2,rx1+12,yy),fill="#FFBE73")
        # 摆放包裹（不同层不同排列）
        specs=parcel_specs[i%len(parcel_specs)]
        for j,(dx,pw,ph) in enumerate(specs):
            px=rx0+dx; py=yy-2-ph
            if px+pw>rx1-10: continue
            d.rounded_rectangle((px,py,px+pw,yy-2),radius=3,fill="#B7865D",outline="#7D573D",width=2)
            d.rectangle((px+pw*0.38,py,px+pw*0.58,py+max(8,ph*0.18)),fill="#E9D6A7")
            d.line((px+pw*0.48,py,px+pw*0.48,py+ph*0.8),fill="#DDD0A5",width=2)
            # 简单条码标签
            d.rectangle((px+pw*0.62,py+ph*0.52,px+pw*0.84,py+ph*0.74),fill="#E8E1D3")
        # 层号与标高
        d.text((rx1+45,yy-18),"L%d"% (i+1),font=F(31,True),fill=ORANGE)
        d.text((rx1+112,yy-10),"%.2f m"%h,font=F(23),fill=INK)
    # 立柱（画在包裹之上作为前框）
    for xx in (rx0-22,rx1+2):
        d.rectangle((xx,top_frame_y,xx+20,base_y+4),fill="#2A5F96",outline="#163E69",width=2)
    d.rectangle((rx0-22,top_frame_y,rx1+22,top_frame_y+18),fill="#2A5F96",outline="#163E69",width=2)
    # 底部脚板
    for xx in (rx0-30,rx1-4): d.rectangle((xx,base_y-2,xx+36,base_y+13),fill="#163E69")
    # 右侧总高标注
    dimx=rx1+275
    d.line((dimx,top_frame_y,dimx,base_y),fill=INK,width=3)
    d.polygon([(dimx,top_frame_y),(dimx-9,top_frame_y+16),(dimx+9,top_frame_y+16)],fill=INK)
    d.polygon([(dimx,base_y),(dimx-9,base_y-16),(dimx+9,base_y-16)],fill=INK)
    d.text((dimx+18,(top_frame_y+base_y)//2-30),"架体高",font=F(22),fill=MUTED)
    d.text((dimx+18,(top_frame_y+base_y)//2+2),"%.2f m"%ss["shelf_frame_height_m"],font=F(25,True),fill=INK)
    d.text((rx0-30,base_y+22),"层距 0.30 m  ·  净层高 0.27 m（0.30−板厚0.02−安全余量0.01）  ·  最下层板距地 0.30 m  ·  最上层板距地 1.80 m",font=F(18),fill=MUTED)
    d.text((rx0-30,base_y+50),"注：每层放置的包裹为示意，非 A04 料箱（276(X)×210(Y)，宽184(Z)）；层板厚20 mm按比例绘制。",font=F(18),fill=MUTED)
    # 底部指标带
    d.rounded_rectangle((60,1204,2340,1324),radius=22,fill="#E3ECF7",outline="#D0DDEC",width=2)
    metrics=[("6 组","货架组数"),("2 排 × 3 列","平面布置"),("6 层 / 组","L1–L6"),("36 个","层位总数"),("0.30 m","层板间距")]
    for i,(val,txt) in enumerate(metrics):
        x=118+i*448
        d.text((x,1220),val,font=F(42,True),fill=BLUE if i!=2 else ORANGE)
        d.text((x,1284),txt,font=F(19),fill=MUTED)
    d.text((72,1360),"注：六层为货架高度方向的存储层位；二维导航栅格仍按地面投影建模。",font=F(21),fill=MUTED)
    img.save(path,optimize=True)
    return path
