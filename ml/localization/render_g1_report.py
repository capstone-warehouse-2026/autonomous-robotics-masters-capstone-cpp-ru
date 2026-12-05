"""Преобразовать локальный Markdown-отчёт G1 в PDF формата A4 и редактируемый DOCX.

Зависимости requirements-report.txt устанавливаются отдельно от зависимостей
робота. Во входе используются явные разделители <!-- pagebreak -->; каждая
логическая страница должна помещаться на одну страницу PDF. Изображения
должны быть локальными файлами внутри каталога исходника.
"""
import argparse
from dataclasses import dataclass, field, replace
import hashlib
import importlib.metadata
import json
import math
import os
from pathlib import Path, PureWindowsPath
import re
import tempfile
from xml.sax.saxutils import escape


@dataclass
class Block:
    kind: str
    text: str = ''
    level: int = 0
    rows: list = field(default_factory=list)
    path: Path | None = None


def local_image(root, value):
    path = Path(value)
    if (not value or '\\' in value or path.is_absolute()
            or PureWindowsPath(value).drive or re.match(r'^[a-zA-Z][\w+.-]*:', value)
            or '..' in path.parts):
        raise ValueError(f'Images must use a local relative path without escape: {value!r}')
    resolved = (root / path).resolve()
    if not resolved.is_relative_to(root.resolve()):
        raise ValueError(f'Image link escapes the source directory: {value}')
    if not resolved.is_file():
        raise ValueError(f'Missing local image: {value}')
    return resolved


def table_cells(line):
    return [cell.strip().replace('\\|', '|') for cell in re.split(r'(?<!\\)\|', line.strip().strip('|'))]


def parse_markdown(text, source_dir):
    """Разобрать ограниченную разметку отчёта, сохраняя явные границы страниц."""
    pages = []
    for page in re.split(r'^\s*<!--\s*pagebreak\s*-->\s*$', text, flags=re.MULTILINE):
        if not page.strip():
            raise ValueError('An explicit report page is empty')
        lines, blocks, index = page.splitlines(), [], 0
        while index < len(lines):
            line = lines[index].strip()
            if not line:
                index += 1
                continue
            fence = re.match(r'^(```|~~~)', line)
            if fence:
                marker = fence.group(1)
                code = []
                index += 1
                while index < len(lines) and not lines[index].strip().startswith(marker):
                    code.append(lines[index])
                    index += 1
                if index == len(lines):
                    raise ValueError('Unclosed fenced code block')
                blocks.append(Block('code', '\n'.join(code)))
            elif match := re.fullmatch(r'!\[([^\]]*)\]\(([^)]+)\)', line):
                blocks.append(Block('image', match.group(1), path=local_image(Path(source_dir), match.group(2))))
            elif match := re.match(r'^(#{1,6})\s+(.+)$', line):
                blocks.append(Block('heading', match.group(2), level=len(match.group(1))))
            elif (line.startswith('|') and index + 1 < len(lines)
                  and all(re.fullmatch(r':?-{3,}:?', cell) for cell in table_cells(lines[index + 1]))):
                rows = [table_cells(line)]
                index += 2
                while index < len(lines) and lines[index].strip().startswith('|'):
                    row = table_cells(lines[index])
                    if len(row) != len(rows[0]):
                        raise ValueError('Table rows must have equal column counts')
                    rows.append(row)
                    index += 1
                blocks.append(Block('table', rows=rows))
                continue
            elif match := re.match(r'^(?:[-*+]|\d+[.)])\s+(.+)$', line):
                blocks.append(Block('bullet', match.group(1)))
            else:
                paragraph = [line]
                index += 1
                while index < len(lines) and lines[index].strip():
                    candidate = lines[index].strip()
                    if re.match(r'^(?:#{1,6}\s|```|~~~|!\[|\||[-*+]\s|\d+[.)]\s)', candidate):
                        break
                    paragraph.append(candidate)
                    index += 1
                blocks.append(Block('paragraph', ' '.join(paragraph)))
                continue
            index += 1
        pages.append(blocks)
    return pages


def font_files(font_dir=None):
    candidates = []
    if font_dir:
        folder = Path(font_dir)
        candidates.extend([(folder / 'DejaVuSans.ttf', folder / 'DejaVuSans-Bold.ttf', 'DejaVu Sans'),
                           (folder / 'arial.ttf', folder / 'arialbd.ttf', 'Arial')])
    else:
        candidates.extend([(Path('/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf'),
                            Path('/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf'), 'DejaVu Sans'),
                           (Path('C:/Windows/Fonts/arial.ttf'), Path('C:/Windows/Fonts/arialbd.ttf'), 'Arial')])
    for regular, bold, name in candidates:
        if regular.is_file() and bold.is_file():
            return regular, bold, name
    raise ValueError('A Cyrillic TrueType font is required: use --font-dir with DejaVu Sans or Arial')


def inline_runs(text):
    """Выдать текст и выделения; для Markdown-ссылок показать их подписи."""
    pattern = r'(\*\*[^*]+\*\*|`[^`]+`|\[[^\]]+\]\([^)]+\)|\*[^*]+\*)'
    for part in re.split(pattern, text):
        if part.startswith('**') and part.endswith('**'):
            yield part[2:-2], 'bold'
        elif part.startswith('`') and part.endswith('`'):
            yield part[1:-1], 'code'
        elif re.fullmatch(r'\[[^\]]+\]\([^)]+\)', part):
            yield part[1:part.index(']')], ''
        elif part.startswith('*') and part.endswith('*') and len(part) > 2:
            yield part[1:-1], 'italic'
        elif part:
            yield part, ''


def pdf_markup(text):
    result = []
    for content, style in inline_runs(text):
        content = escape(content)
        result.append(f'<b>{content}</b>' if style == 'bold' else f'<i>{content}</i>' if style == 'italic' else content)
    return ''.join(result)


def render_pdf(pages, destination, fonts, author):
    from reportlab.lib import colors
    from reportlab.lib.pagesizes import A4
    from reportlab.lib.styles import ParagraphStyle
    from reportlab.pdfbase import pdfmetrics
    from reportlab.pdfbase.ttfonts import TTFont
    from reportlab.platypus import Image, PageBreak, Paragraph, SimpleDocTemplate, Spacer, Table, TableStyle

    regular, bold, _ = fonts
    family = 'G1Report' + hashlib.sha256(regular.read_bytes()).hexdigest()[:12]
    pdfmetrics.registerFont(TTFont(family, str(regular)))
    pdfmetrics.registerFont(TTFont(family + 'Bold', str(bold)))
    pdfmetrics.registerFontFamily(family, normal=family, bold=family + 'Bold', italic=family, boldItalic=family + 'Bold')
    body = ParagraphStyle('body', fontName=family, fontSize=9.3, leading=12.5,
                          spaceAfter=6, splitLongWords=True)
    cell = ParagraphStyle('cell', parent=body, fontSize=7.8, leading=10.0, spaceAfter=0)
    code = ParagraphStyle('code', parent=body, fontSize=8, leading=10.5, backColor=colors.HexColor('#f0f3f6'),
                          leftIndent=6, rightIndent=6, borderPadding=5)
    headings = {level: ParagraphStyle(f'h{level}', parent=body,
                fontName=family + 'Bold', fontSize=16 if level == 1 else 12.5 if level == 2 else 10.5,
                leading=20 if level == 1 else 16, spaceBefore=3, spaceAfter=9, keepWithNext=True)
                for level in range(1, 7)}
    width = A4[0] - 90
    story = []
    for page_index, page in enumerate(pages):
        if page_index:
            story.append(PageBreak())
        for block in page:
            if block.kind == 'heading':
                story.append(Paragraph(pdf_markup(block.text), headings[block.level]))
            elif block.kind == 'paragraph':
                story.append(Paragraph(pdf_markup(block.text), body))
            elif block.kind == 'bullet':
                story.append(Paragraph('• ' + pdf_markup(block.text), body))
            elif block.kind == 'code':
                story.append(Paragraph('<br/>'.join(escape(line).replace(' ', '&#160;') for line in block.text.splitlines()), code))
            elif block.kind == 'table':
                weights = [math.sqrt(max(12, sum(len(row[column]) for row in block.rows) / len(block.rows)))
                           for column in range(len(block.rows[0]))]
                table = Table([[Paragraph(pdf_markup(value), cell) for value in row] for row in block.rows],
                              colWidths=[width * weight / sum(weights) for weight in weights], repeatRows=1)
                table.setStyle(TableStyle([
                    ('BACKGROUND', (0, 0), (-1, 0), colors.HexColor('#e6edf4')),
                    ('VALIGN', (0, 0), (-1, -1), 'TOP'),
                    ('GRID', (0, 0), (-1, -1), .35, colors.HexColor('#b6c4d1')),
                    ('LEFTPADDING', (0, 0), (-1, -1), 5), ('RIGHTPADDING', (0, 0), (-1, -1), 5),
                    ('TOPPADDING', (0, 0), (-1, -1), 4), ('BOTTOMPADDING', (0, 0), (-1, -1), 4),
                ]))
                story.extend([table, Spacer(1, 8)])
            elif block.kind == 'image':
                picture = Image(str(block.path))
                scale = min(width / picture.imageWidth, 210 / picture.imageHeight)
                picture.drawWidth, picture.drawHeight = picture.imageWidth * scale, picture.imageHeight * scale
                story.extend([picture, Paragraph(pdf_markup(block.text), cell), Spacer(1, 7)])

    def footer(canvas, document):
        canvas.saveState()
        canvas.setFont(family, 8)
        canvas.setFillColor(colors.HexColor('#506070'))
        canvas.drawString(45, 25, f'G1 · {author}')
        canvas.drawRightString(A4[0] - 45, 25, f'{document.page} / {len(pages)}')
        canvas.restoreState()

    document = SimpleDocTemplate(str(destination), pagesize=A4, leftMargin=45, rightMargin=45,
                                 topMargin=38, bottomMargin=42, title='G1. Локализация TIAGo', author=author)
    document.build(story, onFirstPage=footer, onLaterPages=footer)


def render_docx(pages, destination, fonts, author):
    from docx import Document
    from docx.oxml import OxmlElement
    from docx.oxml.ns import qn
    from docx.shared import Mm, Pt
    from PIL import Image

    document = Document()
    section = document.sections[0]
    section.page_width, section.page_height = Mm(210), Mm(297)
    section.top_margin, section.bottom_margin = Mm(14), Mm(16)
    section.left_margin = section.right_margin = Mm(16)
    font = fonts[2]
    for name in ('Normal', 'Title', 'Heading 1', 'Heading 2', 'Heading 3', 'List Bullet'):
        style = document.styles[name]
        style.font.name = font
        style.element.rPr.rFonts.set(qn('w:eastAsia'), font)
        style.font.size = Pt(9.3)
        style.paragraph_format.space_after = Pt(5)
        style.paragraph_format.line_spacing = Pt(12.5)
    for level in range(1, 4):
        style = document.styles[f'Heading {level}']
        style.font.size = Pt(16 if level == 1 else 12.5 if level == 2 else 10.5)
        style.paragraph_format.line_spacing = Pt(20 if level == 1 else 16)
        style.paragraph_format.space_after = Pt(8)
    document.core_properties.author = author
    document.core_properties.last_modified_by = author
    document.core_properties.title = 'G1. Локализация TIAGo'

    def write(paragraph, text):
        for content, emphasis in inline_runs(text):
            run = paragraph.add_run(content)
            run.bold = emphasis == 'bold'
            run.italic = emphasis == 'italic'

    for page_index, page in enumerate(pages):
        if page_index:
            document.add_page_break()
        for block in page:
            if block.kind == 'heading':
                write(document.add_paragraph(style=f'Heading {min(block.level, 3)}'), block.text)
            elif block.kind in ('paragraph', 'bullet'):
                write(document.add_paragraph(style='List Bullet' if block.kind == 'bullet' else 'Normal'), block.text)
            elif block.kind == 'code':
                paragraph = document.add_paragraph()
                paragraph.paragraph_format.line_spacing = Pt(10.5)
                run = paragraph.add_run(block.text)
                run.font.size = Pt(8)
                shading = OxmlElement('w:shd')
                shading.set(qn('w:fill'), 'F0F3F6')
                paragraph._p.get_or_add_pPr().append(shading)
            elif block.kind == 'table':
                table = document.add_table(rows=len(block.rows), cols=len(block.rows[0]))
                table.style = 'Table Grid'
                for row_index, row in enumerate(block.rows):
                    for column, value in enumerate(row):
                        paragraph = table.cell(row_index, column).paragraphs[0]
                        paragraph.paragraph_format.space_after = Pt(2)
                        paragraph.paragraph_format.line_spacing = Pt(10)
                        write(paragraph, value)
                        for run in paragraph.runs:
                            run.font.size = Pt(7.8)
                            if row_index == 0:
                                run.bold = True
                repeated_header = OxmlElement('w:tblHeader')
                table.rows[0]._tr.get_or_add_trPr().append(repeated_header)
            elif block.kind == 'image':
                with Image.open(block.path) as image:
                    width, height = image.size
                scale = min(178 / width, 74 / height)
                document.add_picture(str(block.path), width=Mm(width * scale), height=Mm(height * scale))
                caption = document.add_paragraph(block.text)
                caption.paragraph_format.space_after = Pt(6)
                for run in caption.runs:
                    run.font.size = Pt(7.8)
    document.save(destination)


def render_report(source, output_dir, font_dir=None, author='DarkDoll'):
    source, output_dir = Path(source).resolve(), Path(output_dir).resolve()
    source_bytes = source.read_bytes()
    pages = parse_markdown(source_bytes.decode('utf-8'), source.parent)
    if not 8 <= len(pages) <= 12:
        raise ValueError(f'The report must contain 8–12 logical pages; got {len(pages)}')
    targets = ('G1_REPORT.pdf', 'G1_REPORT.docx', 'rendering-manifest.json')
    if any((output_dir / name).exists() for name in targets):
        raise ValueError('Output artifacts already exist; use a fresh --output-dir')
    try:
        from pypdf import PdfReader
        import reportlab
        import docx
        import PIL
    except ImportError as error:
        raise RuntimeError('Install ml/localization/requirements-report.txt before rendering') from error
    fonts = font_files(font_dir)
    from reportlab.pdfbase.ttfonts import TTFont
    characters = set(author + 'G1 · 0123456789 /•')
    for page in pages:
        for block in page:
            characters.update(block.text)
            for row in block.rows:
                for value in row:
                    characters.update(value)
    for path in fonts[:2]:
        available = TTFont('G1Coverage', str(path)).face.charToGlyph
        missing = sorted(character for character in characters
                         if not character.isspace() and ord(character) not in available)
        if missing:
            details = ', '.join(f'U+{ord(character):04X} {character}' for character in missing)
            raise ValueError(f'Font {path.name} lacks required glyphs: {details}; use a complete DejaVu Sans --font-dir')
    output_dir.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix='.g1-render-', dir=output_dir) as temporary:
        stage = Path(temporary)
        assets, snapshots = [], {}
        for page in pages:
            for block in page:
                if block.kind == 'image' and block.path not in snapshots:
                    data = block.path.read_bytes()
                    destination = stage / (hashlib.sha256(data).hexdigest() + block.path.suffix)
                    destination.write_bytes(data)
                    snapshots[block.path] = destination
                    assets.append({'path': block.path.relative_to(source.parent).as_posix(),
                                   'sha256': hashlib.sha256(data).hexdigest(), 'size_bytes': len(data)})
        pages = [[replace(block, path=snapshots[block.path]) if block.kind == 'image' else block
                  for block in page] for page in pages]
        render_pdf(pages, stage / targets[0], fonts, author)
        count = len(PdfReader(stage / targets[0]).pages)
        if not 8 <= count <= 12 or count != len(pages):
            raise ValueError(f'PDF page overflow: {len(pages)} logical pages became {count} physical pages; shorten the source')
        render_docx(pages, stage / targets[1], fonts, author)
        if source.read_bytes() != source_bytes:
            raise ValueError('Source changed while rendering; retry from a stable source')
        manifest = {
            'schema_version': 1, 'author': author,
            'source': {'path': str(source), 'sha256': hashlib.sha256(source_bytes).hexdigest()},
            'renderer_sha256': hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
            'logical_pages': len(pages), 'pdf_pages': count,
            'docx_logical_pages': len(pages), 'docx_physical_pages': None,
            'docx_pagination_note': 'Editable DOCX contains explicit page breaks; Word/LibreOffice pagination was not measured.',
            'docx_font_note': f'The editable document requests {fonts[2]}; install that font when opening it. Fonts are not embedded in DOCX.',
            'fonts': [{'path': str(path), 'sha256': hashlib.sha256(path.read_bytes()).hexdigest()}
                      for path in fonts[:2]],
            'dependencies': {name: importlib.metadata.version(name)
                             for name in ('reportlab', 'python-docx', 'pypdf', 'Pillow')},
            'images': assets,
            'artifacts': [{'path': name, 'sha256': hashlib.sha256((stage / name).read_bytes()).hexdigest(),
                           'size_bytes': (stage / name).stat().st_size} for name in targets[:2]],
        }
        (stage / targets[2]).write_text(json.dumps(manifest, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
        for name in targets:
            os.replace(stage / name, output_dir / name)
    return manifest


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source', type=Path, required=True)
    parser.add_argument('--output-dir', type=Path, required=True)
    parser.add_argument('--font-dir', type=Path)
    parser.add_argument('--author', default='DarkDoll')
    args = parser.parse_args()
    try:
        manifest = render_report(args.source, args.output_dir, args.font_dir, args.author)
    except (ValueError, RuntimeError, OSError) as error:
        parser.exit(2, f'Report rendering failed: {error}\n')
    print(json.dumps({'pdf_pages': manifest['pdf_pages'], 'output_dir': str(args.output_dir),
                      'source_sha256': manifest['source']['sha256']}, ensure_ascii=False))


if __name__ == '__main__':
    main()
