# -*- coding: utf-8 -*-
"""把当前A03权威说明 docs/AGV-A03_伸缩夹爪抓取式说明.md 排成DOCX（python-docx）。"""
from __future__ import annotations
import re, sys
from pathlib import Path
from docx import Document
from docx.shared import Cm, Pt, RGBColor
from docx.enum.text import WD_ALIGN_PARAGRAPH, WD_BREAK
from docx.enum.table import WD_TABLE_ALIGNMENT, WD_ALIGN_VERTICAL
from docx.enum.section import WD_SECTION
from docx.oxml import OxmlElement
from docx.oxml.ns import qn

ROOT = Path(__file__).resolve().parents[1]
MD = ROOT / "docs" / "AGV-A03_伸缩夹爪抓取式说明.md"
OUT = ROOT / "docs" / "项目B_成员A_AGV-A03伸缩夹爪抓取式说明.docx"
INK = RGBColor(0x13, 0x22, 0x35); BLUE = RGBColor(0x1D, 0x5D, 0xA8); MUTED = RGBColor(0x60, 0x70, 0x86); ORANGE = RGBColor(0xC6, 0x6A, 0x12)


def set_cn_font(run, name="微软雅黑"):
    run.font.name = name
    rpr = run._element.get_or_add_rPr()
    rfonts = rpr.rFonts
    if rfonts is None:
        rfonts = OxmlElement("w:rFonts"); rpr.append(rfonts)
    rfonts.set(qn("w:eastAsia"), name)


def shade(cell, fill):
    tcPr = cell._tc.get_or_add_tcPr()
    shd = OxmlElement("w:shd"); shd.set(qn("w:val"), "clear"); shd.set(qn("w:color"), "auto"); shd.set(qn("w:fill"), fill); tcPr.append(shd)


def bottom_border(paragraph, color="D0D9E4", size="8"):
    pPr = paragraph._p.get_or_add_pPr()
    pbdr = OxmlElement("w:pBdr")
    bottom = OxmlElement("w:bottom"); bottom.set(qn("w:val"), "single"); bottom.set(qn("w:sz"), size); bottom.set(qn("w:space"), "3"); bottom.set(qn("w:color"), color)
    pbdr.append(bottom); pPr.append(pbdr)


def add_inline(paragraph, text, size=None, color=None, bold_all=False, italic=False):
    # 支持 **粗体**、`代码`
    pattern = re.compile(r"(\*\*.+?\*\*|`.+?`)")
    for token in pattern.split(text):
        if not token:
            continue
        if token.startswith("**") and token.endswith("**"):
            r = paragraph.add_run(token[2:-2]); r.bold = True
        elif token.startswith("`") and token.endswith("`"):
            r = paragraph.add_run(token[1:-1]); r.font.name = "Consolas"; r.font.size = Pt((size or 10.5) - 1); r.font.color.rgb = RGBColor(0x9A,0x3E,0x12)
            r._element.get_or_add_rPr().rFonts.set(qn("w:eastAsia"), "等线")
            continue
        else:
            r = paragraph.add_run(token); r.bold = bool(bold_all)
        r.italic = bool(italic)
        set_cn_font(r)
        if size: r.font.size = Pt(size)
        if color: r.font.color.rgb = color
    return paragraph


def footer_text(section, text):
    footer = section.footer
    p = footer.paragraphs[0]
    p.alignment = WD_ALIGN_PARAGRAPH.CENTER
    r = p.add_run(text); r.font.size = Pt(8); r.font.color.rgb = MUTED; set_cn_font(r)


def add_table(doc, rows):
    ncol = len(rows[0])
    t = doc.add_table(rows=len(rows), cols=ncol)
    t.style = "Table Grid"; t.alignment = WD_TABLE_ALIGNMENT.CENTER; t.autofit = True
    # 跨页长表重复表头，便于阅读残余风险矩阵。
    header_props = t.rows[0]._tr.get_or_add_trPr()
    repeat_header = OxmlElement("w:tblHeader"); repeat_header.set(qn("w:val"), "true")
    header_props.append(repeat_header)
    for ri, row in enumerate(rows):
        for ci, val in enumerate(row):
            cell = t.cell(ri, ci); cell.vertical_alignment = WD_ALIGN_VERTICAL.CENTER
            p = cell.paragraphs[0]; p.paragraph_format.space_after = Pt(0); p.paragraph_format.space_before = Pt(0)
            p.paragraph_format.line_spacing = 1.0
            txt = val.replace("<br>", "\n")
            fs = 8.2 if ncol >= 6 else 8.8
            add_inline(p, txt, size=fs, color=RGBColor(0xFF,0xFF,0xFF) if ri == 0 else INK, bold_all=(ri == 0))
            if ri == 0:
                shade(cell, "1D5DA8")
            elif ri % 2 == 0:
                shade(cell, "F2F6FA")
    doc.add_paragraph().paragraph_format.space_after = Pt(2)
    return t


def build():
    raw = MD.read_text(encoding="utf-8").splitlines()
    doc = Document()
    sec = doc.sections[0]
    sec.page_width = Cm(21.0); sec.page_height = Cm(29.7)
    sec.left_margin = sec.right_margin = Cm(2.0); sec.top_margin = Cm(1.8); sec.bottom_margin = Cm(1.7)
    footer_text(sec, "项目B · 成员A｜结构与机构 · AGV-A03 伸缩夹爪抓取式移动操作机器人")
    normal = doc.styles["Normal"]
    normal.font.name = "微软雅黑"; normal.font.size = Pt(10.5)
    normal._element.rPr.rFonts.set(qn("w:eastAsia"), "微软雅黑")
    normal.paragraph_format.space_after = Pt(6); normal.paragraph_format.line_spacing = 1.18
    for name, size, color in (("Heading 1", 16, BLUE), ("Heading 2", 12.5, INK), ("Heading 3", 11, ORANGE)):
        st = doc.styles[name]; st.font.name = "微软雅黑"; st.font.size = Pt(size); st.font.bold = True; st.font.color.rgb = color
        st._element.rPr.rFonts.set(qn("w:eastAsia"), "微软雅黑")
        st.paragraph_format.space_before = Pt(14 if name == "Heading 1" else 10); st.paragraph_format.space_after = Pt(6); st.paragraph_format.keep_with_next = True

    # 顶部标题区
    p = doc.add_paragraph(); p.alignment = WD_ALIGN_PARAGRAPH.LEFT
    r = p.add_run("项目B ｜ 成员A · 结构与机构"); r.font.size = Pt(12); r.bold = True; r.font.color.rgb = BLUE; set_cn_font(r)
    p.paragraph_format.space_after = Pt(2)
    p = doc.add_paragraph(); r = p.add_run("校园菜鸟驿站 · 伸缩夹爪抓取式机器人"); r.font.size = Pt(22); r.bold = True; r.font.color.rgb = INK; set_cn_font(r)
    p.paragraph_format.space_after = Pt(2)
    p = doc.add_paragraph(); r = p.add_run("AGV-A03 伸缩夹爪抓取式结构与机构说明｜三级升降 + 腕部两节伸缩 + 独立夹爪 + 腕部相机"); r.font.size = Pt(15); r.bold = True; r.font.color.rgb = ORANGE; set_cn_font(r)
    bottom_border(p, "F28A25", "14"); p.paragraph_format.space_after = Pt(10)

    i = 0
    skipped_title = 0
    in_code = False; code_lines = []
    while i < len(raw):
        line = raw[i].rstrip("\n")
        # 跳过源Markdown的前两级标题（已手动排版成封面标题）
        if line.startswith("# ") and skipped_title == 0:
            skipped_title = 1; i += 1; continue
        if line.startswith("## ") and skipped_title == 1:
            skipped_title = 2; i += 1; continue
        if line.lstrip().startswith("```"):
            in_code = not in_code
            if not in_code:
                p = doc.add_paragraph(); p.paragraph_format.left_indent = Cm(0.5); p.paragraph_format.space_after = Pt(6)
                r = p.add_run("\n".join(code_lines)); r.font.name = "Consolas"; r.font.size = Pt(9); set_cn_font(r, "Consolas"); code_lines = []
            i += 1; continue
        if in_code:
            code_lines.append(line.strip()); i += 1; continue
        if not line.strip():
            i += 1; continue
        if line.strip() == "---":
            p = doc.add_paragraph(); bottom_border(p, "D0D9E4", "6"); p.paragraph_format.space_after = Pt(2); i += 1; continue
        if line.startswith("### "):
            doc.add_heading(line[4:].strip(), level=2); i += 1; continue
        if line.startswith("## "):
            h = doc.add_heading(line[3:].strip(), level=1)
            i += 1; continue
        # 图片
        m = re.match(r"!\[(.*?)\]\((.*?)\)", line.strip())
        if m:
            alt, rel = m.group(1), m.group(2).strip().strip("<>"); imgp = (MD.parent / rel).resolve()
            if imgp.exists():
                p = doc.add_paragraph(); p.alignment = WD_ALIGN_PARAGRAPH.CENTER; p.paragraph_format.space_before = Pt(4); p.paragraph_format.space_after = Pt(1); p.paragraph_format.keep_with_next = True
                p.add_run().add_picture(str(imgp), width=Cm(16.6))
                cap = doc.add_paragraph(); cap.alignment = WD_ALIGN_PARAGRAPH.CENTER; cap.paragraph_format.space_after = Pt(10)
                rr = cap.add_run("图：" + alt); rr.font.size = Pt(8.5); rr.italic = True; rr.font.color.rgb = MUTED; set_cn_font(rr)
            i += 1; continue
        # 表格：当前行含｜管道且下一行是 |---|
        if line.lstrip().startswith("|") and i + 1 < len(raw) and re.match(r"^\s*\|[\s:|-]+\|\s*$", raw[i+1]):
            rows = []
            def cells(s): return [c.strip() for c in s.strip().strip("|").split("|")]
            rows.append(cells(line)); i += 2
            while i < len(raw) and raw[i].lstrip().startswith("|"):
                rows.append(cells(raw[i])); i += 1
            add_table(doc, rows); continue
        if line.startswith("> "):
            qlines = []
            while i < len(raw) and raw[i].startswith("> "):
                qlines.append(raw[i][2:]); i += 1
            p = doc.add_paragraph(); p.paragraph_format.left_indent = Cm(0.35); p.paragraph_format.right_indent = Cm(0.2)
            p.paragraph_format.space_before = Pt(3); p.paragraph_format.space_after = Pt(8)
            pPr = p._p.get_or_add_pPr(); shd = OxmlElement("w:shd"); shd.set(qn("w:val"), "clear"); shd.set(qn("w:fill"), "EAF2FB"); pPr.append(shd)
            add_inline(p, " ".join(qlines).strip(), size=9.5, color=RGBColor(0x27,0x42,0x62)); continue
        if line.startswith("- "):
            p = doc.add_paragraph(style="List Bullet"); p.paragraph_format.space_after = Pt(3); add_inline(p, line[2:].strip()); i += 1; continue
        m = re.match(r"^(\d+)\.\s+(.*)$", line)
        if m:
            # 显式写出Markdown原编号，避免Word把全文不同列表连续编号（如第6节从8开始）。
            p = doc.add_paragraph(); p.paragraph_format.space_after = Pt(3)
            p.paragraph_format.left_indent = Cm(0.72); p.paragraph_format.first_line_indent = Cm(-0.52)
            add_inline(p, m.group(1) + ". " + m.group(2)); i += 1; continue
        # 普通段落（合并连续普通行）
        buf = [line.strip()]
        i += 1
        while i < len(raw) and raw[i].strip() and not re.match(r"^(#|>|- |\d+\. |\||!\[|```|---)", raw[i]) and not raw[i].lstrip().startswith("|"):
            buf.append(raw[i].strip()); i += 1
        p = doc.add_paragraph(); p.paragraph_format.first_line_indent = Cm(0.0)
        add_inline(p, " ".join(buf))

    doc.core_properties.title = "项目B 成员A 结构与机构设计说明｜AGV-A03伸缩夹爪抓取式移动操作机器人"
    doc.core_properties.author = "成员A｜结构与机构"
    doc.core_properties.subject = "A部分：AGV-A03伸缩夹爪抓取式结构/载荷、相机安装、SolidWorks 10马达Motion与地图基线"
    OUT.parent.mkdir(parents=True, exist_ok=True)
    doc.save(OUT)
    print(OUT, OUT.stat().st_size)


if __name__ == "__main__":
    build()
