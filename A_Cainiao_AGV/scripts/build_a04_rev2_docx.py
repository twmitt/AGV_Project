# -*- coding: utf-8 -*-
"""生成 AGV-A04-L Rev.2 的 A 侧改造方案 Word 文档。

使用 python-docx；图片来自 outputs/solidworks_tote_v2 的离线方案图。
运行：python scripts/build_a04_rev2_docx.py
"""
from __future__ import annotations

from pathlib import Path

from docx import Document
from docx.enum.table import WD_TABLE_ALIGNMENT, WD_ALIGN_VERTICAL
from docx.enum.text import WD_ALIGN_PARAGRAPH
from docx.oxml import OxmlElement
from docx.oxml.ns import qn
from docx.shared import Cm, Pt, RGBColor

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "outputs" / "solidworks_tote_v2"
DOC = ROOT / "docs" / "AGV-A04L_货架分层存取改造说明.docx"
EXTRA = Path(r"D:\新小车设计\A04_A侧改造方案_Rev2.docx")
NAVY = RGBColor(0x0D, 0x27, 0x42)
BLUE = RGBColor(0x15, 0x5E, 0x9E)
ORANGE = RGBColor(0xF2, 0x7A, 0x1A)
RED = RGBColor(0xB4, 0x3E, 0x33)
GREEN = RGBColor(0x0F, 0xA7, 0x7A)
MUTED = RGBColor(0x5D, 0x6C, 0x7D)
WHITE = RGBColor(0xFF, 0xFF, 0xFF)
INK = RGBColor(0x11, 0x1A, 0x23)


def set_font(run, name="Microsoft YaHei", size=10.5, bold=None, color=None, italic=None):
    run.font.name = name
    run._element.get_or_add_rPr().rFonts.set(qn("w:eastAsia"), name)
    run.font.size = Pt(size)
    if bold is not None:
        run.bold = bold
    if italic is not None:
        run.italic = italic
    if color is not None:
        run.font.color.rgb = color


def style_font(style, name="Microsoft YaHei", size=10.5, bold=None, color=None):
    style.font.name = name
    style.element.get_or_add_rPr().rFonts.set(qn("w:eastAsia"), name)
    style.font.size = Pt(size)
    if bold is not None:
        style.font.bold = bold
    if color is not None:
        style.font.color.rgb = color


def shade(cell, fill):
    tcPr = cell._tc.get_or_add_tcPr()
    shd = OxmlElement("w:shd")
    shd.set(qn("w:val"), "clear")
    shd.set(qn("w:color"), "auto")
    shd.set(qn("w:fill"), fill)
    tcPr.append(shd)


def set_cell_margins(cell, top=60, start=90, bottom=60, end=90):
    tcPr = cell._tc.get_or_add_tcPr()
    tcMar = tcPr.first_child_found_in("w:tcMar")
    if tcMar is None:
        tcMar = OxmlElement("w:tcMar")
        tcPr.append(tcMar)
    for tag, val in (("w:top", top), ("w:start", start), ("w:bottom", bottom), ("w:end", end)):
        node = tcMar.find(qn(tag))
        if node is None:
            node = OxmlElement(tag)
            tcMar.append(node)
        node.set(qn("w:w"), str(val))
        node.set(qn("w:type"), "dxa")


def add_page_number(par):
    run = par.add_run()
    fld1 = OxmlElement("w:fldChar"); fld1.set(qn("w:fldCharType"), "begin")
    instr = OxmlElement("w:instrText"); instr.set(qn("xml:space"), "preserve"); instr.text = " PAGE "
    fld2 = OxmlElement("w:fldChar"); fld2.set(qn("w:fldCharType"), "end")
    run._r.append(fld1); run._r.append(instr); run._r.append(fld2)
    set_font(run, size=8.5, color=MUTED)


def p(text="", size=10.5, bold=False, color=INK, align=None, space_after=5, italic=False):
    par = doc.add_paragraph()
    if align is not None:
        par.alignment = align
    par.paragraph_format.space_after = Pt(space_after)
    par.paragraph_format.line_spacing = 1.15
    if text:
        r = par.add_run(text)
        set_font(r, size=size, bold=bold, color=color, italic=italic)
    return par


def rich(parts, size=10.5, space_after=5, style=None):
    par = doc.add_paragraph(style=style) if style else doc.add_paragraph()
    par.paragraph_format.space_after = Pt(space_after)
    par.paragraph_format.line_spacing = 1.15
    for text, bold, color in parts:
        r = par.add_run(text)
        set_font(r, size=size, bold=bold, color=color)
    return par


def heading(text, level=1):
    par = doc.add_heading(level=level)
    par.paragraph_format.space_before = Pt(12 if level == 1 else 9)
    par.paragraph_format.space_after = Pt(5)
    r = par.add_run(text)
    set_font(r, size={1: 16, 2: 12.5, 3: 11}[level], bold=True,
             color=NAVY if level == 1 else BLUE)
    return par


def callout(title, body, fill="E8F2FC", accent=BLUE):
    table = doc.add_table(rows=1, cols=1)
    table.alignment = WD_TABLE_ALIGNMENT.CENTER
    table.autofit = False
    cell = table.cell(0, 0)
    cell.width = Cm(17.0)
    shade(cell, fill)
    set_cell_margins(cell, 120, 170, 120, 170)
    par = cell.paragraphs[0]
    par.paragraph_format.space_after = Pt(3)
    r = par.add_run(title)
    set_font(r, size=11, bold=True, color=accent)
    par2 = cell.add_paragraph()
    par2.paragraph_format.space_after = Pt(0)
    par2.paragraph_format.line_spacing = 1.15
    r2 = par2.add_run(body)
    set_font(r2, size=9.5, color=INK)
    p("", size=3, space_after=2)


def add_table(headers, rows, widths=None, size=8.5, header_fill="1E4F7A"):
    table = doc.add_table(rows=1, cols=len(headers))
    table.style = "Table Grid"
    table.alignment = WD_TABLE_ALIGNMENT.CENTER
    table.autofit = False
    hdr = table.rows[0]
    trPr = hdr._tr.get_or_add_trPr()
    tblHeader = OxmlElement("w:tblHeader"); tblHeader.set(qn("w:val"), "true"); trPr.append(tblHeader)
    for i, h in enumerate(headers):
        cell = hdr.cells[i]
        cell.width = Cm(widths[i]) if widths else Cm(17.0 / len(headers))
        shade(cell, header_fill)
        set_cell_margins(cell)
        par = cell.paragraphs[0]
        par.alignment = WD_ALIGN_PARAGRAPH.CENTER
        r = par.add_run(str(h))
        set_font(r, size=size, bold=True, color=WHITE)
    for ri, row in enumerate(rows):
        cells = table.add_row().cells
        if ri % 2 == 1:
            for cell in cells:
                shade(cell, "F2F6FA")
        for i, val in enumerate(row):
            cell = cells[i]
            cell.width = Cm(widths[i]) if widths else Cm(17.0 / len(headers))
            cell.vertical_alignment = WD_ALIGN_VERTICAL.CENTER
            set_cell_margins(cell)
            par = cell.paragraphs[0]
            par.paragraph_format.space_after = Pt(0)
            r = par.add_run(str(val))
            # 关键结论加粗
            is_key = any(k in str(val) for k in ("670", "500", "-190", "-204", "-210", "396", "27", "35", "34", "126", "未"))
            set_font(r, size=size, bold=is_key, color=RED if is_key else INK)
    for row in table.rows:
        trPr = row._tr.get_or_add_trPr()
        cant = OxmlElement("w:cantSplit")
        cant.set(qn("w:val"), "true")
        trPr.append(cant)
    p("", size=3, space_after=1)
    return table


def figure(name, caption, width=16.6):
    path = OUT / name
    par = doc.add_paragraph()
    par.alignment = WD_ALIGN_PARAGRAPH.CENTER
    par.paragraph_format.space_before = Pt(3); par.paragraph_format.space_after = Pt(2)
    par.add_run().add_picture(str(path), width=Cm(width))
    cap = doc.add_paragraph()
    cap.alignment = WD_ALIGN_PARAGRAPH.CENTER
    cap.paragraph_format.space_after = Pt(6)
    r = cap.add_run(caption)
    set_font(r, size=8.5, color=MUTED, italic=True)


def bullet(text, bold_prefix=None):
    par = doc.add_paragraph(style="List Bullet")
    par.paragraph_format.space_after = Pt(3)
    par.paragraph_format.line_spacing = 1.12
    if bold_prefix and text.startswith(bold_prefix):
        r = par.add_run(bold_prefix); set_font(r, size=10, bold=True, color=INK)
        r2 = par.add_run(text[len(bold_prefix):]); set_font(r2, size=10, color=INK)
    else:
        r = par.add_run(text); set_font(r, size=10, color=INK)


def setup_document():
    global doc
    doc = Document()
    sec = doc.sections[0]
    sec.page_width = Cm(21.0); sec.page_height = Cm(29.7)
    sec.left_margin = Cm(1.9); sec.right_margin = Cm(1.9)
    sec.top_margin = Cm(1.7); sec.bottom_margin = Cm(1.55)
    sec.header_distance = Cm(0.7); sec.footer_distance = Cm(0.75)
    style_font(doc.styles["Normal"], size=10.5)
    for name, size in (("Heading 1", 16), ("Heading 2", 12.5), ("Heading 3", 11), ("Title", 26)):
        if name in doc.styles:
            style_font(doc.styles[name], size=size, bold=True, color=NAVY)
    header = sec.header.paragraphs[0]
    header.alignment = WD_ALIGN_PARAGRAPH.RIGHT
    r = header.add_run("A_Cainiao_AGV  |  A04-L Rev.2  |  2026-12-31")
    set_font(r, size=8, color=MUTED)
    foot = sec.footer.paragraphs[0]
    foot.alignment = WD_ALIGN_PARAGRAPH.CENTER
    r = foot.add_run("成员A｜结构与机构   ·   SolidWorks 2022实机生成/求解   ·   ")
    set_font(r, size=8, color=MUTED)
    add_page_number(foot)
    return doc


def build():
    setup_document()
    # 封面页
    p("A 组｜结构与机构", size=10.5, bold=True, color=BLUE, space_after=16)
    title = doc.add_paragraph()
    title.paragraph_format.space_after = Pt(6)
    r = title.add_run("AGV-A04-L\n货架分层存取改造方案")
    set_font(r, name="Microsoft YaHei", size=29, bold=True, color=NAVY)
    p("两级伸缩货叉 + 解耦料箱 + 六层贯通槽货架", size=15, bold=True, color=BLUE, space_after=4)
    p("Rev.2 ｜ 2026-12-31 ｜ 按《A04货架分层存取_分工改动清单》修改 A 侧任务", size=10, color=MUTED, space_after=15)
    callout("本轮拍板 — 给 D 侧的一句话",
            "不采用 Fork_X=600 / 层板深400。采用 Fork_X=670 mm（一级390 + 二级280）、层板深500 mm、两条贯通槽全长500 mm；槽中心 z=±80 mm、槽宽34 mm。最终按±80 mm校核：后溜时后壁仍进层口22 mm；前冲时叉尖距后板30 mm、载货相机余13 mm。",
            "FFF4E8", ORANGE)
    callout("交付状态 — 先看边界",
            "2026-12-31已在SolidWorks 2022 SP05实机生成Rev.2的SLDASM、STEP和9类新/改零件，并实际求解L3 Motion：14.0 s、141帧，保存重开读到5个AEMLinearMotor。旧 outputs/solidworks_tote 下的CAD/STEP/GIF/报告仍是300 mm单级旧方案，不能当作Rev.2证据。",
            "E8F5EF", GREEN)
    p("新输出目录：A_Cainiao_AGV/outputs/solidworks_tote_v2/；旧300 mm目录与旧说明已在清理提交中删除。", size=9, color=MUTED, space_after=0)
    doc.add_page_break()

    heading("1. 结论、基线与不可改项", 1)
    p("本方案将 A04 从“托台高位可达 + 货叉前伸定位”推进到“料箱可留在层板、空叉可独立退出”的运动学闭环。它仍是缩比教学方案，不外推为实车性能或安全认证。", size=10)
    add_table(["项目", "Rev.2口径", "说明"], [
        ["车型", "AGV-A04-L：固定门架 + 升降托台 + 两级伸缩货叉", "无关节臂，沿A04高料箱路线"],
        ["地图", "50×40格、0.20 m/格、10×8 m；原点不改", "不扩到50×44"],
        ["膨胀", "各向同性圆形 R=2格（0.40 m）", "接口和口径不改"],
        ["原底盘", "640×418 mm", "含新增固定地面下视相机后外廓672×418 mm，半对角395.7 mm<400"],
        ["货架", "六组六层，L1–L6：300/600/900/1200/1500/1800 mm", "保持A包六层基线"],
        ["层板", "深500、宽340、厚20；槽贯穿500", "比旧400深板增加100 mm"],
    ], widths=[2.4, 8.2, 6.4])
    p("冻结接口未改：map_inflate、astar_plan、track_step、decode_qr、path.csv列名、mission.json字段。官方A_Cainiao_AGV/parameters.json和主线config/a03_map_raw.json的6组shelf障碍已同步Rev.2最终3格占位（A y=9..11、B y=19..21；原136+新增68=204格），R仍为2；contracts.py、main.py、README.md未改。", size=9.5, bold=True, color=RED)

    heading("2. 为什么否决 600/400", 1)
    p("Fork_X=600、层板前缘x=500、层板深400时，两端要求互相矛盾：", size=10)
    bullet("前冲80 mm：层板后缘在车体系内为x=820，原叉尖x=820，余量为0；横梁和载货相机还未计入。")
    bullet("后溜80 mm：层板前缘在x=580，原料箱后壁x=500，有80 mm在层板外，不能算完整落入层口。")
    bullet("若仅把料箱前移补足后溜，叉尖/横梁会同步前移；不改层板深度就会在前冲时撞后板或层板前缘。")
    p("因此必须同时改 Fork_X、层板深度与料箱相对货叉的位置，不能只用单一尺寸“凑”。", size=10.5, bold=True, color=NAVY)
    heading("2.1 最终几何", 2)
    add_table(["参数", "数值", "作用"], [
        ["Fork_X总行程", "670 mm", "一级相对托台+390；二级相对一级+280"],
        ["层板深度", "500 mm", "前缘x=500、后缘x=1000（名义停靠）"],
        ["叉槽", "贯通500 mm", "中心z=±80、宽34；不是360/400短槽"],
        ["料箱局部坐标", "x=-68..208 mm", "前壁x=208与叉唇内侧面接触，无锁止"],
        ["料箱全伸", "x=602..878 mm", "料箱长276；由叉齿顶面y=490支承"],
        ["叉尖全伸", "x=890 mm", "齿局部x=-310..220，+670"],
        ["横梁/载货相机全伸", "x=360..390 / 镜头407 mm", "在层板前缘外，前冲80仍有余量"],
    ], widths=[3.3, 4.5, 9.2])
    heading("2.2 ±80 mm 双端校核", 2)
    add_table(["工况", "层板范围", "后壁进层", "前端距后板", "叉尖距后板", "横梁/相机距层板前缘"], [
        ["名义", "500..1000", "102", "122", "110", "110 / 93"],
        ["后溜80", "580..1080", "22", "202", "190", "190 / 175"],
        ["前冲80", "420..920", "182", "42", "30", "30 / 13"],
    ], widths=[2.4, 3.5, 2.3, 2.6, 2.7, 3.5])
    p("单位：mm。全伸料箱和叉尖坐标不变；层板随车辆停靠误差在车体系内平移。以上为同一参数源计算的几何值，不是识别或结构试验结果。", size=8.5, color=MUTED)
    p("几何硬极限：纯层板承托/叉尖/横梁为后溜102 mm、前冲110 mm（按D/C里程符号可记作−102/+110）；工程门控取±80，保留22/30 mm余量。", size=9, bold=True, color=BLUE)
    figure("A04L_tolerance_envelope.png", "图2  ±80 mm 停靠误差裁决（红=叉尖、蓝=横梁、橙=载货相机）", 16.6)

    heading("2.3 槽与料箱底的真实支承", 2)
    p("槽中心z=±80、槽宽34，形成两条槽：z=-97..-63和z=63..97。叉齿z=±66..94（宽28），两侧各3 mm间隙。料箱底宽184（z=-92..+92），真正压在实体上的中间条为z=-63..+63，宽126 mm。旧验收文字中的116 mm是把两槽全宽68 mm都从184 mm中扣除；它偏保守，但不符合真实接触宽度。验收可保留“≥116 mm”作为底线，同时注明真实值126 mm。", size=10)
    heading("2.4 D侧必须复核的物理占位", 2)
    p("D 已按 Rev.2 最终地图完成回填。官方A_Cainiao_AGV/parameters.json与主线config/a03_map_raw.json的6组shelf障碍均已同步最终3格/600占位；层板实体深500 mm，比旧2格/400投影多100 mm，按0.2 m栅格向上取整多出的100 mm是保守占位。", size=10, bold=True, color=RED)
    p("官方/主线最终3格地图在R=2下到B1前对接位为27步（5.4 m）；货架总格204（原136+新增68）；四种3格扩展方向中南扩/center_out可达、北扩与A/B相向会盖住B1前对接位而不可达，最终取center_out。D的load_world_map_rev2实测幂等（新增0格），C/B的load_world_map直接得到3格图；D 已只保留指定前立面重枚举得 60 个对接格（13/11/6/13/11/6），30 单全部落在 60 格内并完成重映射，tools/run_a04_layer_delivery.py 放箱 30/30、取放往返 60/60、零碰撞。", size=9.5)
    p("对应数据：a04_geometry_checks.json → map_sensitivity。官方parameters.json与config/a03_map_raw.json均已写入最终3格占位，R仍为2；旧400只在内存重建用于追溯。", size=9, color=MUTED)
    heading("2.5 六组货架最终方向与坐标（D回填）", 2)
    p("方向选定center_out：A1–A3前立面朝南，B1–B3前立面朝北，全部面向中央1.40 m主通道；500 mm层板向背侧延伸，A障向北扩到图像y=9..11，B障向南扩到图像y=19..21。仅指定前立面是层口对接面；W/E端面和背面不是层口，不得混入对接格。", size=9.5, bold=True, color=RED)
    add_table(["货架", "图像格 x（闭）", "图像格 y（闭）", "世界矩形 m", "前立面/朝向", "接近theta"], [
        ["RACK_A1", "1..15", "9..11", "x0.2..3.2；y5.6..6.2", "南 / +Y(北)", "+π/2"],
        ["RACK_A2", "23..33", "9..11", "x4.6..6.8；y5.6..6.2", "南 / +Y(北)", "+π/2"],
        ["RACK_A3", "41..48", "9..11", "x8.2..9.8；y5.6..6.2", "南 / +Y(北)", "+π/2"],
        ["RACK_B1", "1..15", "19..21", "x0.2..3.2；y3.6..4.2", "北 / -Y(南)", "−π/2"],
        ["RACK_B2", "23..33", "19..21", "x4.6..6.8；y3.6..4.2", "北 / -Y(南)", "−π/2"],
        ["RACK_B3", "41..48", "19..21", "x8.2..9.8；y3.6..4.2", "北 / -Y(南)", "−π/2"],
    ], widths=[2.1, 2.6, 2.6, 4.4, 3.1, 2.2], size=8.2)
    p("坐标口径：图像格原点西北、y向下、闭区间；世界矩形按D的load_shelf_blocks口径 y翻转向上。A前立面在世界y=5.6 m，B前立面在y=4.2 m，两前立面间距1.40 m。A预检单前立面候选60格（13/11/6/13/11/6），D 在 3 格最终地图上重枚举结果与之一致。", size=8.8, color=MUTED)
    figure("A04L_overview.png", "图1  Rev.2 方案总览（二维方案图，不是SolidWorks截图）", 16.2)

    doc.add_page_break()
    heading("3. 机构组成与A1/A4/A5落地", 1)
    add_table(["零件", "顶层", "Rev.2作用"], [
        ["ToteFrame", "1", "蓝色底盘；新增固定地面下视相机安装位"],
        ["ToteWheel", "4", "麦克纳姆轮"],
        ["MastFrame", "1", "2136 mm后置双导柱门架"],
        ["LiftCarriage", "1", "升降托台；固定一级叉导轨；下层/顶部相机"],
        ["ForkStage1", "1", "新增一级伸缩叉；+390 mm；带二级叉固定导轨"],
        ["TransferFork", "1", "重建为二级空叉；+280 mm；只含叉件和朝内载货相机"],
        ["Tote", "1", "新增独立料箱；底y=490，前壁x=208；仅由叉齿/叉唇支承与前挡"],
        ["Parcel", "1", "新增独立包裹；Motion中Lock在Tote内"],
        ["ShelfModule", "1", "新增六层货架；层板500深、两槽贯通；层口码牌安装位"],
        ["复用A03四类", "4", "PowerPack、ComputeBoard、LiDAR、Accent仍为概念几何"],
    ], widths=[3.8, 1.3, 11.9], size=8.4)
    p("合计13类零件、16个顶层组件、9个配合（托台2 + 一级叉2 + 二级叉2 + Tote姿态2 + Parcel Lock 1）。上述计数已由实际保存的assembly_inventory.json与mate_summary.json复核。", size=9, color=MUTED)
    p("四个复用模块（PowerPack、ComputeBoard、LiDAR、Accent）另随A04保存在assets/a04_reused_modules/；远程主线清理旧A03目录后，生成器会自动回退到该种子，不依赖旧A03文件重建。", size=9, color=MUTED)
    heading("3.1 两级伸缩为什么必要", 2)
    bullet("一级叉ForkStage1相对托台+390，主滑套在托台固定导轨上（z=±112）。其二级导轨在y=463、z=±80，可进入层板贯通槽。")
    bullet("二级叉TransferFork相对一级+280，总行程670；二级滑套z=±80，也需通过贯通槽。")
    bullet("横梁与载货相机留在层板前缘之外；进入槽内的只有窄叉齿、导轨/滑套。这样多伸670 mm时，不会把横梁/相机带进层板前缘。")
    bullet("槽宽34中，二级右滑套r15在z=+80占z=65..95，仍在槽63..97内；左滑套r12占-92..-68，也在槽内。")
    p("边界：模型沿用同心圆柱+平行面的简化配合，滑套用实心圆柱表示，不是带内孔的轴承座；实际导轨支承长度、螺栓、间隙、拖链、线缆和结构变形未建模，不能把运动学模型当成可制造零件。", size=9, bold=True, color=RED)
    heading("3.2 相机安装位（交给B标定）", 2)
    add_table(["相机", "安装", "几何坐标（车体局部mm）", "朝向与用途"], [
        ["层口相机（朝前，非下视，随托台）", "LiftCarriage随托台", "(210, 486+lift, -147)", "+X；扫码位H+16，例如L6→1816"],
        ["顶部外露双目", "LiftCarriage随托台", "(210, 776+lift, -147)", "仍+X；对本层码需下压约48.6°，不能当本层识别证据"],
        ["载货识别", "TransferFork随二级叉", "中心(-280,537,0)；镜头(-263,537,0)", "+X看Tote后向贴码面；镜头距贴码面约195 mm，随叉保持固定"],
        ["地面下视", "ToteFrame固定车头", "中心(338,317,0)；镜头(338,300,0)", "-Y；h=0.30 m，地面覆盖0.420×0.315 m；遮挡边界x≈304按前保险杠下沿(318,125)视线极限"],
    ], widths=[2.5, 3.5, 5.4, 5.6], size=8.2)
    p("载货码贴Tote后壁y=537 mm确认：可以贴，且不被叉架遮挡。Tote后壁外表面x=-68 mm，可用平面y=500..700、z=±92；镜头(-263,537,0)朝+X，与码心同高，距后壁约195 mm。B货物码总边69.05 mm居中在(-69,537,0)时，y=502.5..571.5、z=±34.5，距后壁下缘2.5 mm，居中码高上限74 mm，满足。叉齿顶490、叉唇顶502、一级横梁顶477、二级滑套最高486，均在光轴和码面下方，无横梁穿过视线。最终FOV/像素/景深/识别率由B标定。", size=9, bold=True, color=BLUE)
    p("所示意块：B已定稿码心y=537；当前CAD白色ToteBinCodePatch仍是贴码占位示意，中心在y=600，待A在SolidWorks中下移到y≈502.5..571.5。它不位于镜头到后壁的视线上，不构成遮挡。", size=8.8, color=MUTED)
    p("层口码牌中心(480,H,-147)。层口相机（朝前、非下视、随托台）在扫码位对码面的水平距离270 mm、竖向高16 mm、轴线向下约3.39°、斜距约270.5 mm，落在0.15–0.5 m名义距离内。这是几何对轴，不是FOV/景深/识别率标定。A侧未实现识别算法、标定、decode_qr内容校验或限位开关硬件。", size=9)
    p("伸叉前仍须执行 qr_success && content == 目标格口码；错码、未识别、不在扫码位累计3次→SAFE_STOP。此要求由C/D完成，本包不改其代码。", size=9.5, bold=True, color=RED)

    heading("4. 逐层行程与顺序Motion", 1)
    heading("4.1 L1–L6行程", 2)
    p("公式：raise = H + 20 - 490；lower = H - 490；clear = H - 504（= lower - 14），单位mm。Lift机械范围-210..+1340 mm。", size=9.5)
    p("叉唇让位规则：叉齿底478、厚12 → 叉齿顶490（=料箱底初始高度）；叉唇490..502，叉唇顶比叉齿顶高12 mm。落箱位 lift=H-490 时料箱底=层板顶=H、叉齿顶=H，但叉唇顶=H+12 高于层板顶12 mm，空叉收回或伸入会钩撞层板上料箱。故增加叉唇让位位 lift_clear = lift_release - (12+2) = H-504：叉齿顶=H-14、叉唇顶=H-2（低于层板顶2 mm）。放箱 LOWER 落箱后、RETRACT 收叉前先降到让位位；取货 FORK 先由扫码位 H-470 降34 mm（14让位+20间隙）到让位位再伸叉，PICKUP 从让位位升34 mm（14让位间隙+20托起）回 H-470。", size=9, bold=True, color=RED)
    add_table(["层", "H", "RAISE", "LOWER", "CLEAR(让位)", "托举位料箱底(H+20)", "落箱后", "层口相机镜头高(H+16)", "范围"], [
        ["L1", "300", "-170", "-190", "-204", "320", "300", "316", "通过"],
        ["L2", "600", "+130", "+110", "+96", "620", "600", "616", "通过"],
        ["L3", "900", "+430", "+410", "+396", "920", "900", "916", "通过"],
        ["L4", "1200", "+730", "+710", "+696", "1220", "1200", "1216", "通过"],
        ["L5", "1500", "+1030", "+1010", "+996", "1520", "1500", "1516", "通过"],
        ["L6", "1800", "+1330", "+1310", "+1296", "1820", "1800", "1816", "通过"],
    ], widths=[1.0, 1.3, 1.65, 1.65, 2.15, 2.2, 1.7, 2.6, 1.15], size=8.5)
    p("A04清单A3/B5、Rev.2 JSON与代码的Lift下限已统一为-210 mm（旧-180、首版-200作废）：L1落箱需-190 mm、叉唇让位位需-204 mm，因此给下限6 mm余量。L6顶部相机最高约2116 mm，小于门架2136 mm。", size=9.5, bold=True, color=RED)
    heading("4.2 Rev.2 Motion时间轴", 2)
    add_table(["相位", "时间s", "动作", "关键位移"], [
        ["RAISE", "0.0–3.2", "托台到目标层扫码位，料箱Y随动", "0→raise"],
        ["IDENTIFY", "3.2–4.0", "保持；真实QR校验由C/D负责", "无"],
        ["FORK", "4.0–7.0", "两级同时前伸（非串行），料箱X随动", "3.0 s；一级+390、二级相对+280，合计+670"],
        ["LOWER", "7.0–7.6", "托台下降34：20 mm落箱（料箱底落到层板）+ 14 mm到叉唇让位位（叉唇顶低于层板顶2 mm）；料箱Y随动到+20后留层", "lift -34（→clear）"],
        ["RETRACT", "7.6–10.6", "托台保持让位位；空叉两级收回；料箱X/Y不随动", "fork→0"],
        ["RESET", "10.6–14.0", "托台回行驶位；料箱留在层板", "lift→0，Tote x/y保持"],
    ], widths=[2.0, 2.0, 7.2, 5.8], size=8.5)
    p("14.0 s、10 fps、141帧；保存重开后实读到5个AEMLinearMotor：Lift_Y、Stage1_X、Stage2_X、Tote_X、Tote_Y；Parcel通过Lock随Tote。", size=9.5)
    p("伸缩时序与限速：伸出4.0–7.0 s、收回7.6–10.6 s，均为3.0 s；一级与二级同时动作、同时停止，不是串行。采用smoothstep曲线，起止速度为0。一级峰值0.195 m/s、二级相对峰值0.140 m/s、叉尖合计峰值0.335 m/s；总行程平均0.2233 m/s。若C/B只下发一个Fork_X总位移，3.0 s平滑曲线峰值速度须≥335 mm/s。", size=9.2, bold=True, color=BLUE)
    figure("A04L_motion_sequence.png", "图3  14 s顺序运动学时间轴与L1–L6行程表（默认L3展示）", 16.6)
    p("SolidWorks实机结果（L3最终，单位mm；LOWER降34 = 20 mm落箱 + 14 mm叉唇让位，已重解）：", size=9.5, bold=True, color=BLUE)
    add_table(["时刻", "托台Y", "一级叉X", "二级叉绝对X", "Tote X/Y"], [
        ["0.0 s", "0", "0", "0", "0 / 0"],
        ["3.2 s 扫码位", "+430", "0", "0", "0 / +430"],
        ["7.0 s 伸叉到位", "+430", "+390", "+670", "+670 / +430"],
        ["7.6 s 降34让位", "+396", "+390", "+670", "+670 / +410"],
        ["10.6 s 空叉收回", "+396", "0", "0", "+670 / +410"],
        ["14.0 s 复位", "0", "0", "0", "+670 / +410"],
    ], widths=[3.6, 2.6, 3.0, 3.5, 4.3], size=8.6)
    p("让位修正后的实机结果（L3）：a04_layer_design.py:motion_keys('L3')['lift_y'] = [(0,0),(3.2,430),(7.0,430),(7.6,396),(10.6,396),(14,0)]（LOWER段0→-34，即20落箱+14让位），tote_y为(7.6,410)；a04_motion_schedule.csv、parameters_tote.json:motion与本次SolidWorks求解一致。motion_report.json、GIF和本页证据图均已按重解结果更新：托台在7.6 s到396，Tote到410后保持留层。", size=9, color=MUTED)
    figure("A04L_SW_evidence.png", "图4  SolidWorks实际重生成与L3 Motion结果（左：伸叉到位；右：空叉退出后料箱留在层板）", 16.6)
    p("Motion边界：脚本是运动学时间重放。Tote的X/Y使用独立位移曲线来表现“被叉带到位—落箱—空叉退后留在层板”，不是接触/重力/力控求解；没有QR算法；没有第二次独立复算。默认只求解一个层位（默认L3，可用--layer L1..L6切换）；逐层表不等于六个层位都已在SolidWorks验证。", size=9.5, bold=True, color=RED)

    doc.add_page_break()
    heading("5. 初步结构/稳定性校核（A7，未定型）", 1)
    p("质量预算为：底盘/电池/四轮/复用件55 kg、门架15 kg、托台8 kg、两级叉6 kg、料箱+包裹8 kg，合计92 kg。该预算不是称重或CAD质量属性，必须用后续SolidWorks质量属性替换。", size=9.5)
    add_table(["校核", "假定/模型", "结果", "结论"], [
        ["收拢运输倾覆", "CG(-19.7,445.7) mm；轮接地x=-190/+180、z=±175", "前/后/侧向临界加速度4.395/3.749/3.852 m/s²；对0.5 m/s²设计包络最小FS7.5", "预算通过"],
        ["L6全伸、下降前", "托台+1330、叉全伸+670", "CG(82.3,763.7)；前/后/侧向1.255/3.498/2.248 m/s²；最小FS2.51", "静止落箱须驻车；禁止带叉行驶"],
        ["门架导向柱屈曲", "左柱d24、L1884、钢E200GPa、K2.0；单柱承担全部22 kg载荷", "Euler Pcr≈2264 N；FS≈10.49", "初算通过；无FEA/缺陷/局部屈曲"],
        ["货叉挠度", "两齿12×28；最保守仅后横梁固定、单齿承担8kg、臂380mm", "单齿全载1.78mm/44.4MPa；双齿均载0.89mm/22.2MPa", "静态初算可；需按真实导轨重算"],
        ["防坠/互锁", "未设计", "要求失电制动/自锁、防坠棘爪、独立上下限位、超程停止、错码/未落稳禁止动作", "未完成"],
        ["模态", "无可用SolidWorks/FEA模型", "未计算", "未完成"],
    ], widths=[2.9, 5.0, 5.6, 3.5], size=8.0)
    p("本次初算采用0.5 m/s²设计加速度包络（C/D/B已按此对齐；仍属预算包络，不是实车标定或冻结值）。倾覆仅为静态质量点模型，未含轮地附着、悬架、制动冲击、风载、偏载和货架碰撞。防坠制动器、丝杠、限位开关、机械互锁均未选型。数据见a04_mechanical_prelim.json；只能作为下一步设计与验证输入，不能作为安全认证。", size=9, color=MUTED)

    heading("6. A1–A8任务对照", 1)
    add_table(["编号", "任务", "本次完成", "尚未完成"], [
        ["A1", "料箱与货叉解耦", "已实际生成独立Tote、Parcel、TransferFork；Tote由叉齿+叉唇支承/前挡，无锁止；L3 Motion中Tote有独立X/Y，保存后重开正常", "空叉退出时留箱为运动学重放，不是接触/重力求解；实心滑套为简化"],
        ["A2", "货架层板与叉槽", "已实际生成ShelfModule；六层；板深500、贯通槽500、中心±80、宽34；码牌安装位", "槽口/层板连接和支承成型待结构细化；D已完成3格/600占位、60个正面格枚举与30单回填"],
        ["A3", "Lift_Y行程", "源码范围-210..+1340；层位表含L1落箱-190、叉唇让位-204（clear=H-504）；清单下限统一-210", "实际限位/传动未设计"],
        ["A4", "Fork_X行程", "已生成并Motion验证两级390+280=670；料箱前移32到叉唇；±80校核", "600/400被否决；两级导轨/滑块强度未细化；旧300 mm目录已删除"],
        ["A5", "相机安装位与支架", "保留层口/顶部；新增随二级叉载货相机和固定地面下视相机位；总外廓−320..+352=672×418、半对角395.70 mm已重算", "B标称相机和y537贴码已定稿，实物FOV/景深/俯仰标定待B；总装后侧Accent及相机形成672 mm包络"],
        ["A6", "Motion重算", "已在SolidWorks实机重解L3（含14 mm让位）：14s顺序、141帧、5马达；托台+430→+396→0、Fork_X+670、空叉退后Tote保持+670/+410；报告、GIF和证据图已更新", "仅L3实际求解；L1/L2/L4–L6未逐层求解；Tote脱叉为运动学重放，无第二次独立复算"],
        ["A7", "力学与结构校核", "质量预算、倾覆、Euler屈曲、货叉挠度初算及边界", "非实测；无FEA/模态/防坠制动/限位/机械互锁设计或试验"],
        ["A8", "参数依据与文档", "parameters_tote.json、本说明、方案图、交接JSON、层位/时序CSV；旧300 mm说明已删除；官方A parameters与主线config/a03_map_raw的6组shelf障碍均已同步最终3格；已补SolidWorks实机证据图", "contracts.py/README/main等未改；D 已只保留前立面 60 格并完成 30 单重映射回填"],
    ], widths=[1.2, 3.0, 7.5, 5.3], size=7.9)

    heading("7. 给D/B/C的交接与复现", 1)
    heading("7.1 给D", 2)
    bullet("Fork_X=670 mm（一级390+二级280），不是600；层板前立面x=500 mm，层板深500 mm，叉槽贯通全长500 mm，槽中心z=±80、槽宽34。")
    bullet("停靠容差采用±80 mm（与C/D当前0.08 m门控一致，无需收紧）。料箱全伸x=602..878、叉尖x=890；±80下余量见2.2，最小为载货相机13 mm、叉尖30 mm。")
    bullet("最终方向：A1–A3前立面朝南、B1–B3前立面朝北，均面向中央1.40 m主通道；层板向背侧加厚（A北扩y9..11、B南扩y19..21）。精确6组坐标见a04_handoff.json→shelf.rack_layout。只允许指定前立面作为层口对接面，W/E端面不计入。")
    bullet("D 已完成回填：官方A地图与主线raw图均已同步3格/600，D的load_world_map_rev2幂等（新增0格）；D 已剔除背面/端面，只保留指定前立面重枚举得 60 个对接格（13/11/6/13/11/6）并完成 30 单重映射（放箱 30/30、取放往返 60/60）。原136是旧400投影全朝向数，已作废。")
    bullet("Lift范围-210..+1340；RAISE=H+20-490、LOWER=H-490、CLEAR=H-504（叉唇让位位，落箱位再降14=唇高12+余量2）；L1落箱-190、让位-204；清单A3/B5、JSON和代码已统一-210。放箱落箱后收叉前须到让位位；取货先由H-470降34到让位位再伸叉、PICKUP升34（14让位+20托起）。")
    bullet("A侧交接JSON：outputs/solidworks_tote_v2/a04_handoff.json；参数源：scripts/a04_layer_design.py。")
    heading("7.2 给B/C", 2)
    bullet("B：层口相机（朝前，非下视，随托台）扫码位y=H+16、标记x=210,z=-147；层口码面(480,H,-147)，水平270、下俯3.39°。载货相机在二级叉(-280,537,0)朝+X看Tote后向码面，镜头距贴码面约195 mm。地面下视相机中心(338,317,0)、镜头(338,300,0)、-Y、h=0.30 m、覆盖0.420×0.315 m、遮挡边界x≈304按前保险杠下沿(318,125)。")
    bullet("C：运行相位RAISE→IDENTIFY→ALIGN→FORK→LOWER→RETRACT→RESET（取货为RAISE→IDENTIFY→ALIGN→FORK→PICKUP→RETRACT→RESET）；ALIGN为C侧麦轮横移精对准（≤±3 mm），位于识码与伸叉之间。A的14 s Motion只重放六段机械动作：RAISE/IDENTIFY/FORK/LOWER/RETRACT/RESET，不含ALIGN横移；IDENTIFY在本Motion仅保持，真正内容校验由C/D状态机执行。只有目标码匹配且停稳才可伸叉；只有叉完全伸出、落箱并再降14 mm至叉唇让位位（H-504，叉唇顶低于层板顶2 mm）才可空叉收回；取货须先降到让位位再伸叉、升34再收回；错码/落箱失败/叉未复位不得行驶。")
    heading("7.3 复现命令（SolidWorks 2022机器）", 2)
    for command in (
        "cd <repo>\\A_Cainiao_AGV",
        "python scripts\\validate_a04_layer_access.py",
        "python scripts\\build_tote_figures.py",
        "python scripts\\build_tote_agv.py",
        "python scripts\\build_tote_motion.py --layer L3",
    ):
        par = doc.add_paragraph()
        par.paragraph_format.space_after = Pt(2)
        par.paragraph_format.left_indent = Cm(0.5)
        r = par.add_run(command)
        set_font(r, name="Consolas", size=9.5, color=BLUE)
    p("前两条本环境已跑过；后两条本次已在SolidWorks 2022实机运行（CAD生成、L3 Motion求解）。重跑会写入outputs/solidworks_tote_v2，先确保目录没有需要保留的Rev.2总装/运动特征。旧outputs/solidworks_tote与旧300 mm方案说明文档均已在清理提交中移除。", size=9)

    heading("8. 未完成与风险清单", 1)
    for i, s in enumerate([
        "本次只有L3层位在SolidWorks实际求解；L1/L2/L4–L6未逐层求解，也未做第二次独立复算。",
        "官方A地图已同步3格/600；D 已只保留指定前立面 60 格重枚举并完成 30 单重映射（放箱 30/30、取放往返 60/60）。若后续回退到旧400投影或全朝向144格，则 Rev.2 联调视为回归。",
        "两级叉的导轨/滑块真实支承、滑套内孔、销轴、螺栓、限位、拖链和线缆未建模；Motion用实心圆柱滑套作运动学简化，未做真实CAD干涉/FEA，不能当作可制造结构。",
        "质量/重心是预算；无FEA、模态、防坠、制动、限位开关可靠性、疲劳和样机试验。",
        "相机坐标已给，但FOV/景深/俯仰/识别率、载货相机贴码面可达性、地面相机视场和车头遮挡需B实测。",
        "Motion的Tote脱叉是独立位移曲线重放，不是接触/重力求解；不能据此宣称落箱动力学已证明。",
    ], 1):
        bullet("%d. %s" % (i, s))
    p("交付：A04L_overview.png、A04L_tolerance_envelope.png、A04L_motion_sequence.png、A04L_SW_evidence.png；AGV_Cainiao_Tote_A04L.SLDASM/.step；AGV_Tote_A04L_Motion_L3.gif；motion_report.json；141帧与实机预览。解析校核和交接文件均位于outputs/solidworks_tote_v2/。", size=9, color=MUTED)

    # 保存到仓库和用户新小车设计目录
    DOC.parent.mkdir(parents=True, exist_ok=True)
    doc.save(DOC)
    if EXTRA.parent.exists():
        doc.save(EXTRA)
    print("saved", DOC)
    if EXTRA.parent.exists():
        print("saved", EXTRA)


if __name__ == "__main__":
    build()
