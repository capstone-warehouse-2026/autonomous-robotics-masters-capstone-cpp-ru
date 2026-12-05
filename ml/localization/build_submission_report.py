"""Проверить доказательства G1 и добавить две страницы к исходному отчёту.

Этот инструмент подготовки поставки не вычисляет метрики робота и не
устанавливает авторство. Все результаты берутся из явно заданного манифеста
доказательств. Большие выходные файлы хранятся вне Git, например в
.cache/g1-submission/release.
"""
import argparse
import hashlib
import io
import json
from pathlib import Path, PureWindowsPath
import re
from xml.sax.saxutils import escape


REQUIRED_CHECKS = ('clean_build', 'tests', 'replay', 'mapping', 'ros_timing')
SOURCE_RELEASE = 'https://github.com/maximiliankazakov/Mobile-robot/releases/tag/g1-hw1-webots-v1'


def artifact_path(root, value):
    """Разрешить переносимый относительный путь, не позволяя выйти за границы каталога."""
    if not isinstance(value, str) or not value or '\\' in value:
        raise ValueError(f'Use a nonempty relative POSIX artifact path: {value!r}')
    path = Path(value)
    if path.is_absolute() or PureWindowsPath(value).drive or '..' in path.parts:
        raise ValueError(f'Artifact path escapes the package: {value!r}')
    root = root.resolve()
    resolved = (root / path).resolve()
    if not resolved.is_relative_to(root):
        raise ValueError(f'Artifact link escapes the package: {value!r}')
    return resolved


def sha256(path):
    digest = hashlib.sha256()
    with path.open('rb') as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b''):
            digest.update(block)
    return digest.hexdigest()


def verify_manifest(manifest, root, allow_draft=False):
    """Проверить доказательства для отчёта, включая все заявленные контрольные суммы."""
    if manifest.get('schema_version') != 1:
        raise ValueError('Expected schema_version 1')
    status = manifest.get('status')
    if status not in ('draft', 'final'):
        raise ValueError('Manifest status must be draft or final')
    if status != 'final' and not allow_draft:
        raise ValueError('Draft evidence requires --allow-draft')
    code = manifest.get('code', {})
    for name in ('commit', 'source_commit'):
        if not re.fullmatch('[0-9a-f]{40}', code.get(name, '')):
            raise ValueError(f'code.{name} must be a full lowercase commit SHA')
    if not isinstance(code.get('dirty'), bool):
        raise ValueError('code.dirty must be an explicit boolean')
    if status == 'final' and code['dirty']:
        raise ValueError('A final report requires a clean code revision')
    if not isinstance(manifest.get('environment'), dict):
        raise ValueError('environment must describe the measured runtime')
    if not isinstance(manifest.get('limitations'), list):
        raise ValueError('limitations must be an explicit list')

    artifacts = {}
    artifact_roles = {}
    for item in manifest.get('artifacts', []):
        name = item.get('path')
        path = artifact_path(root, name)
        if name in artifacts:
            raise ValueError(f'Duplicate artifact: {name}')
        expected = item.get('sha256', '')
        if not re.fullmatch('[0-9a-f]{64}', expected):
            raise ValueError(f'Invalid artifact SHA-256: {name}')
        if not item.get('role') or not item.get('origin'):
            raise ValueError(f'Artifact role and origin are required: {name}')
        if not path.is_file():
            raise ValueError(f'Missing artifact: {name}')
        if 'size_bytes' in item and path.stat().st_size != item['size_bytes']:
            raise ValueError(f'Artifact size mismatch: {name}')
        if sha256(path) != expected:
            raise ValueError(f'Artifact SHA-256 mismatch: {name}')
        artifacts[name] = path
        artifact_roles[name] = item['role']

    checks = manifest.get('checks', {})
    for name in REQUIRED_CHECKS:
        value = checks.get(name, {})
        if value.get('status') not in ('pending', 'pass', 'fail'):
            raise ValueError(f'Missing or invalid check: {name}')
        if not isinstance(value.get('summary'), str) or not value['summary']:
            raise ValueError(f'Check summary is required: {name}')
        evidence = value.get('evidence')
        if not isinstance(evidence, list):
            raise ValueError(f'Check evidence must be a list: {name}')
        if status == 'final' and (value['status'] != 'pass' or not evidence):
            raise ValueError(f'Final report requires a passed check with evidence: {name}')
        for entry in evidence:
            if entry not in artifacts:
                raise ValueError(f'Check evidence is not a verified artifact: {name}: {entry}')
    if status == 'final':
        verify_clean_build(manifest, artifacts, artifact_roles)
    return artifacts


def verify_clean_build(manifest, artifacts, artifact_roles):
    """Связать чистую сборку с этой ревизией, а не с прежней изменённой рабочей копией."""
    evidence = manifest['checks']['clean_build']['evidence']
    proofs = [name for name in evidence
              if artifact_roles[name] == 'clean_build_provenance']
    if len(proofs) != 1:
        raise ValueError('Final report requires one clean_build_provenance artifact')
    proof = json.loads(artifacts[proofs[0]].read_text(encoding='utf-8'))
    code = proof.get('code', {})
    if (code.get('commit') != manifest['code']['commit']
            or code.get('dirty') is not False
            or not re.fullmatch('[0-9a-f]{40}', code.get('tree', ''))):
        raise ValueError('Clean build provenance must identify the same clean commit and tree')
    if manifest['code'].get('tree', code['tree']) != code['tree']:
        raise ValueError('Clean build tree differs from the manifest')
    if proof.get('isolated_checkout') is not True:
        raise ValueError('Clean build provenance requires an isolated checkout/export')
    commands = proof.get('commands')
    if not isinstance(commands, list) or not commands:
        raise ValueError('Clean build provenance requires commands and exit codes')
    for command in commands:
        if not command.get('command') or command.get('exit_code') != 0:
            raise ValueError('Clean build provenance contains a missing/failed command')
        if command.get('log') not in artifacts or command['log'] not in evidence:
            raise ValueError('Clean build command log must be verified clean_build evidence')


def find_fonts(font_dir=None):
    candidates = []
    if font_dir:
        folder = Path(font_dir)
        candidates += [(folder/'DejaVuSans.ttf', folder/'DejaVuSans-Bold.ttf'),
                       (folder/'arial.ttf', folder/'arialbd.ttf')]
    candidates += [(Path('/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf'),
                    Path('/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf')),
                   (Path('C:/Windows/Fonts/arial.ttf'), Path('C:/Windows/Fonts/arialbd.ttf'))]
    for regular, bold in candidates:
        if regular.is_file() and bold.is_file():
            return regular, bold
    raise ValueError('A Cyrillic TrueType font is required; pass --font-dir with DejaVu Sans or Arial')


def supplement(manifest, original_pages, font_dir=None):
    from reportlab.lib import colors
    from reportlab.lib.enums import TA_LEFT
    from reportlab.lib.pagesizes import A4
    from reportlab.lib.styles import ParagraphStyle
    from reportlab.pdfbase import pdfmetrics
    from reportlab.pdfbase.ttfonts import TTFont
    from reportlab.platypus import PageBreak, Paragraph, SimpleDocTemplate, Spacer, Table, TableStyle

    regular, bold = find_fonts(font_dir)
    pdfmetrics.registerFont(TTFont('G1Body', str(regular)))
    pdfmetrics.registerFont(TTFont('G1Bold', str(bold)))
    pdfmetrics.registerFontFamily('G1Body', normal='G1Body', bold='G1Bold')
    body = ParagraphStyle('body', fontName='G1Body', fontSize=9, leading=12,
                          alignment=TA_LEFT, spaceAfter=6)
    small = ParagraphStyle('small', parent=body, fontSize=7.5, leading=10)
    heading = ParagraphStyle('heading', parent=body, fontName='G1Bold', fontSize=16, leading=20,
                             textColor=colors.HexColor('#174b73'), spaceAfter=12)
    subheading = ParagraphStyle('subheading', parent=body, fontName='G1Bold', fontSize=11, leading=14,
                                spaceBefore=8, spaceAfter=6)

    def text(value, style=body):
        return Paragraph(escape(str(value)).replace('\n', '<br/>'), style)

    def table(rows, widths, header=True):
        result = Table([[text(cell, small) for cell in row] for row in rows], colWidths=widths,
                       repeatRows=1 if header else 0, hAlign='LEFT')
        commands = [('VALIGN', (0, 0), (-1, -1), 'TOP'),
                    ('GRID', (0, 0), (-1, -1), .35, colors.HexColor('#cbd4dc')),
                    ('LEFTPADDING', (0, 0), (-1, -1), 6),
                    ('RIGHTPADDING', (0, 0), (-1, -1), 6),
                    ('TOPPADDING', (0, 0), (-1, -1), 5),
                    ('BOTTOMPADDING', (0, 0), (-1, -1), 5)]
        if header:
            commands.append(('BACKGROUND', (0, 0), (-1, 0), colors.HexColor('#e8eef4')))
        result.setStyle(TableStyle(commands))
        return result

    stream = io.BytesIO()
    document = SimpleDocTemplate(stream, pagesize=A4, rightMargin=38, leftMargin=38,
                                 topMargin=36, bottomMargin=40, title='G1: проверка объединённой версии',
                                 author='Technical supplement; original authorship preserved')
    width = A4[0]-76
    story = [text('G1 — проверка объединённой версии', heading)]
    if manifest['status'] != 'final':
        story.append(text('ЧЕРНОВИК: неполные проверки не подтверждают готовность к сдаче.', subheading))
    story.append(text('Это дополнение относится к ревизии ниже. Первые страницы исходного отчёта '
                      'сохранены без изменений; его авторство и исторические результаты не переименованы.'))
    code = manifest['code']
    story.append(table([['Параметр', 'Зафиксированное значение'],
                        ['Коммит', code['commit']],
                        ['Исходная версия G1', code['source_commit']],
                        ['Рабочая копия', 'Чистая' if not code['dirty'] else 'Изменена'],
                        ['Дата manifest (UTC)', manifest.get('generated_at_utc', 'Не указана')]],
                       [120, width-120]))
    environment = manifest['environment']
    description = '; '.join(f'{name}: {value}' for name, value in environment.items()
                             if isinstance(value, (str, int, float)))
    story += [Spacer(1, 8), text('Окружение', subheading), text(description or 'Не указано', small),
              text('Проверки текущей версии', subheading)]
    labels = {'clean_build': 'Чистая сборка', 'tests': 'Тесты', 'replay': 'A/B и абляция',
              'mapping': 'Карта и петля SLAM', 'ros_timing': 'ROS и сроки обработки'}
    states = {'pass': 'PASS', 'pending': 'Не завершено', 'fail': 'FAIL'}
    rows = [['Проверка', 'Итог', 'Измеренный результат']]
    for name in REQUIRED_CHECKS:
        value = manifest['checks'][name]
        rows.append([labels[name], states[value['status']], value['summary']])
    story.append(table(rows, [102, 67, width-169]))
    story += [Spacer(1, 8), text('Область выводов', subheading),
              text('Одинаковая карта SLAM используется локализаторами A и B. A использует фиксированную '
                   'ковариацию, B — MLP с явным fallback. Живой тестовый проезд и построение карты не '
                   'заменяют парный эксперимент на замороженных входах или полную миссию G1–G5.', small)]
    story.append(PageBreak())
    story += [text('Доказательства и воспроизведение', heading)]
    rows = [['Проверка', 'Файлы в комплекте (SHA-256 проверены)']]
    for name in REQUIRED_CHECKS:
        evidence = manifest['checks'][name]['evidence']
        rows.append([labels[name], '\n'.join(evidence) if evidence else 'Нет подтверждённых файлов'])
    story.append(table(rows, [110, width-110]))
    story += [Spacer(1, 8), text('Происхождение данных и отчёта', subheading),
              text('Исходный комплект: '+SOURCE_RELEASE, small)]
    original = [item for item in manifest['artifacts'] if item['role'] == 'original_report']
    if original:
        story.append(text('SHA-256 исходного отчёта: '+original[0]['sha256'], small))
    story += [text('Инференс получает только сенсоры, карту и модель. Эталонные позы используются '
                   'для обучения и отдельного оценивания. Для каждого нового replay нужен отдельный '
                   'каталог результатов; seed и выбор модели фиксируются до test.', small),
              text('Команды и контроль комплекта', subheading),
              text('Из зафиксированной чистой копии: make test PKG=capstone_localization; '
                   'bash integration/g1_v1/course_smoke.sh real; '
                   'bash integration/g1_v1/evaluate_course.sh DATASET NEW_WORK_DIR --jobs 4. '
                   'Полные команды Windows/Linux, доступ к данным и контрольные суммы приведены '
                   'в docs/G1_METHOD_B.md и manifest.json.', small),
              text('Ограничения и личный вклад', subheading)]
    for item in manifest['limitations']:
        story.append(text('• '+str(item), small))
    people = manifest.get('contributors', [])
    if not people or any(not item.get('name') or not item.get('role') for item in people):
        story.append(text('ФИО, учебная группа и распределение работ указываются '
                          'по templates/CONTRIBUTION.md.', small))
    else:
        for person in people:
            story.append(text(f'{person["name"]}; {person.get("group") or "группа не указана"}; '
                              f'{person["role"]}', small))

    def footer(canvas, doc):
        canvas.setFont('G1Body', 7)
        canvas.setFillColor(colors.HexColor('#52606c'))
        canvas.drawString(38, 23, 'G1: техническое дополнение, '+manifest['status'])
        canvas.drawRightString(A4[0]-38, 23, str(original_pages+doc.page))

    document.build(story, onFirstPage=footer, onLaterPages=footer)
    return stream.getvalue()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--manifest', type=Path, required=True)
    parser.add_argument('--artifact-root', type=Path, required=True)
    parser.add_argument('--original-report', default='reports/G1_original.pdf',
                        help='Relative POSIX path under artifact-root')
    parser.add_argument('--output', type=Path)
    parser.add_argument('--font-dir', type=Path)
    parser.add_argument('--allow-draft', action='store_true')
    parser.add_argument('--validate-only', action='store_true')
    args = parser.parse_args()
    manifest = json.loads(args.manifest.read_text(encoding='utf-8'))
    verified = verify_manifest(manifest, args.artifact_root, args.allow_draft)
    if args.validate_only:
        print(f'Verified {len(verified)} artifacts; status={manifest["status"]}')
        return
    if args.output is None:
        parser.error('--output is required unless --validate-only is used')
    if args.original_report not in verified:
        raise ValueError('The original report must be a declared, verified artifact')
    from pypdf import PdfReader, PdfWriter
    original = PdfReader(str(verified[args.original_report]))
    if len(original.pages) != 10:
        raise ValueError('Expected the original ten-page report; inspect the supplied source PDF')
    extra = PdfReader(io.BytesIO(supplement(manifest, len(original.pages), args.font_dir)))
    if len(extra.pages) != 2:
        raise ValueError('Evidence text exceeds the two-page supplement; shorten check summaries or evidence paths')
    writer = PdfWriter()
    for page in original.pages:
        writer.add_page(page)
    for page in extra.pages:
        writer.add_page(page)
    writer.add_metadata({'/Title': 'G1: исходный отчёт и проверка объединённой версии',
                         '/Subject': 'Code commit '+manifest['code']['commit'],
                         '/Author': 'Original report authorship preserved; technical verification supplement'})
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open('wb') as stream:
        writer.write(stream)
    digest = sha256(args.output)
    args.output.with_suffix(args.output.suffix+'.sha256').write_text(
        f'{digest}  {args.output.name}\n', encoding='utf-8')
    print(f'Wrote {len(original.pages)+len(extra.pages)} pages: {args.output}; SHA-256 {digest}')


if __name__ == '__main__':
    main()
