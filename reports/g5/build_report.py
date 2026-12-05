"""Build the editable G5 report from reviewed Markdown using python-docx.

Run with the document runtime's Python; render with render_docx.py afterwards.
"""
from pathlib import Path
import re

from docx import Document
from docx.enum.table import WD_TABLE_ALIGNMENT, WD_CELL_VERTICAL_ALIGNMENT
from docx.enum.text import WD_ALIGN_PARAGRAPH
from docx.oxml import OxmlElement
from docx.oxml.ns import qn
from docx.shared import Cm, Pt, RGBColor

HERE = Path(__file__).resolve().parent


def set_font(style, size, bold=False):
    style.font.name = "Liberation Serif"
    style.font.size = Pt(size)
    style.font.bold = bold
    style.font.color.rgb = RGBColor(0, 0, 0)
    fonts = style.element.get_or_add_rPr().get_or_add_rFonts()
    for key in list(fonts.attrib):
        if key.endswith("Theme"):
            del fonts.attrib[key]
    for script in ("ascii", "hAnsi", "eastAsia", "cs"):
        fonts.set(qn("w:" + script), "Liberation Serif")
    style.font.underline = False


def table(document, rows):
    columns = len(rows[0])
    t = document.add_table(rows=1, cols=columns)
    t.alignment = WD_TABLE_ALIGNMENT.CENTER
    t.autofit = False
    widths = {3: [4.1, 6.0, 6.4], 4: [6.0, 3.2, 2.2, 5.1],
              7: [4.2, 2.05, 2.05, 2.05, 2.05, 2.05, 2.05],
              2: [5.0, 11.5]}[columns]
    if rows[0][0] == "Seed":
        widths = [1.4, 4.0, 6.0, 5.1]
    elif columns == 4 and rows[0][1] == "EDD":
        widths = [5.0, 2.1, 2.1, 7.3]
    elif columns == 4 and rows[0][1] == "Итог":
        widths = [5.8, 4.0, 2.4, 4.3]
    # Match the actual writable page width (21 - 2.5 - 2.0 = 16.5 cm).
    widths = [w * 16.5 / sum(widths) for w in widths]
    for column, width in zip(t.columns, widths):
        column.width = Cm(width)
    props = t._tbl.tblPr
    borders = OxmlElement("w:tblBorders")
    for side in ("top", "left", "bottom", "right", "insideH", "insideV"):
        edge = OxmlElement("w:" + side)
        for key, value in (("val", "single"), ("sz", "4"), ("color", "D9D9D9")):
            edge.set(qn("w:" + key), value)
        borders.append(edge)
    props.append(borders)
    for i, row in enumerate(rows):
        cells = t.rows[0].cells if i == 0 else t.add_row().cells
        trpr = t.rows[i]._tr.get_or_add_trPr()
        trpr.append(OxmlElement("w:cantSplit"))
        if i == 0:
            trpr.append(OxmlElement("w:tblHeader"))
        for j, value in enumerate(row):
            cell = cells[j]
            cell.width = Cm(widths[j])
            cell.vertical_alignment = WD_CELL_VERTICAL_ALIGNMENT.CENTER
            margins = OxmlElement("w:tcMar")
            for side in ("top", "bottom", "left", "right"):
                el = OxmlElement("w:" + side)
                el.set(qn("w:w"), "75")
                el.set(qn("w:type"), "dxa")
                margins.append(el)
            cell._tc.get_or_add_tcPr().append(margins)
            if i == 0:
                shade = OxmlElement("w:shd")
                shade.set(qn("w:fill"), "E8EDF2")
                cell._tc.get_or_add_tcPr().append(shade)
            p = cell.paragraphs[0]
            p.paragraph_format.space_after = Pt(1)
            p.paragraph_format.space_before = Pt(1)
            p.paragraph_format.line_spacing = 1.0
            p.paragraph_format.keep_with_next = i == 0
            run = p.add_run(value)
            run.font.name = "Liberation Serif"
            run.font.size = Pt(10.5 if columns < 7 else 10)
            run.bold = i == 0
    document.add_paragraph().paragraph_format.space_after = Pt(2)


def main():
    doc = Document()
    for style in doc.styles:
        for border in list(style.element.iter(qn("w:pBdr"))):
            border.getparent().remove(border)
    sec = doc.sections[0]
    sec.page_width, sec.page_height = Cm(21), Cm(29.7)
    sec.top_margin, sec.bottom_margin = Cm(1.8), Cm(1.8)
    sec.left_margin, sec.right_margin = Cm(2.5), Cm(2)
    sec.header_distance, sec.footer_distance = Cm(.7), Cm(.8)
    sec.different_first_page_header_footer = True
    set_font(doc.styles["Normal"], 12)
    normal = doc.styles["Normal"].paragraph_format
    normal.line_spacing = 1.10
    normal.space_after = Pt(6)
    normal.widow_control = True
    for name in ("Heading 1", "Heading 2"):
        set_font(doc.styles[name], 14 if name == "Heading 1" else 12, True)
        doc.styles[name].paragraph_format.space_before = Pt(3)
        doc.styles[name].paragraph_format.space_after = Pt(9)
    set_font(doc.styles["Title"], 24, True)
    set_font(doc.styles["Caption"], 10.5)
    doc.styles["Caption"].font.italic = False
    doc.styles["Caption"].paragraph_format.space_after = Pt(7)
    header = sec.header.paragraphs[0]
    header.text = "G5   Диспетчеризация заявок складского робота"
    header.runs[0].font.size = Pt(9)
    footer = sec.footer.paragraphs[0]
    footer.alignment = WD_ALIGN_PARAGRAPH.CENTER
    field = OxmlElement("w:fldSimple")
    field.set(qn("w:instr"), "PAGE")
    footer._p.append(field)
    doc.core_properties.title = "Диспетчеризация заявок складского робота"
    doc.core_properties.subject = "G5 — сравнение EDD и DQN и физическая интеграция"
    doc.core_properties.author = ""
    doc.core_properties.keywords = "G5, EDD, DQN, ROS 2, CBS, Webots"
    text = (HERE / "report.md").read_text(encoding="utf-8")
    pages = text.split("<!-- pagebreak -->")
    for page_index, page in enumerate(pages):
        if page_index:
            doc.add_page_break()
        blocks = re.split(r"\n\s*\n", page.strip())
        for block in blocks:
            if block.startswith("# "):
                p = doc.add_paragraph(block[2:], "Title")
                p.paragraph_format.space_before = Pt(80)
                p.paragraph_format.space_after = Pt(25)
            elif block.startswith("## "):
                doc.add_paragraph(block[3:], "Heading 1")
            elif block.startswith("```"):
                content = "\n".join(block.splitlines()[1:-1])
                p = doc.add_paragraph()
                p.paragraph_format.line_spacing = 1.0
                p.paragraph_format.space_after = Pt(8)
                for i, line in enumerate(content.splitlines()):
                    r = p.add_run(("\n" if i else "") + line)
                    r.font.name = "Liberation Mono"
                    r.font.size = Pt(9)
            elif block.startswith("|"):
                rows = [[s.strip() for s in line.strip().strip("|").split("|")]
                        for line in block.splitlines() if not re.match(r"^\|[\s:|\-]+\|$", line)]
                table(doc, rows)
            elif block.startswith("!["):
                match = re.fullmatch(r"!\[(.*?)\]\((.*?)\)", block.strip())
                path = (HERE / match.group(2)).resolve()
                p = doc.add_paragraph()
                p.paragraph_format.keep_with_next = True
                p.alignment = WD_ALIGN_PARAGRAPH.CENTER
                p.add_run().add_picture(str(path), width=Cm(15.8))
                p = doc.add_paragraph(match.group(1), "Caption")
                p.alignment = WD_ALIGN_PARAGRAPH.CENTER
            else:
                content = block.replace("\n", " ")
                p = doc.add_paragraph()
                pieces = content.split("0,995^Δt")
                for i, piece in enumerate(pieces):
                    if i:
                        p.add_run("0,995")
                        p.add_run("Δt").font.superscript = True
                    p.add_run(piece)
                if page_index == 0:
                    p.paragraph_format.space_after = Pt(12)
                elif page_index == len(pages) - 1 and (block.startswith("[") or block.startswith("Данные проекта:")):
                    for run in p.runs:
                        run.font.size = Pt(10)
                    p.paragraph_format.line_spacing = 1.0
                    p.paragraph_format.space_after = Pt(5)
    destination = HERE / "G5_Report.docx"
    doc.save(destination)
    print(destination)


if __name__ == "__main__":
    main()
