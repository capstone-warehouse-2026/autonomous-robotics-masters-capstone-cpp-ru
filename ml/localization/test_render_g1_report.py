"""Проверки формирования отчёта; тесты разбора используют только стандартную библиотеку Python."""
import hashlib
import importlib.util
import json
from pathlib import Path
import struct
import tempfile
import unittest
import zlib

from render_g1_report import parse_markdown, render_report


def png(path):
    def chunk(kind, payload):
        return struct.pack('!I', len(payload)) + kind + payload + struct.pack('!I', zlib.crc32(kind + payload))
    path.write_bytes(b'\x89PNG\r\n\x1a\n' + chunk(b'IHDR', struct.pack('!2I5B', 2, 2, 8, 2, 0, 0, 0))
                     + chunk(b'IDAT', zlib.compress(b'\0' + b'\x30\x80\xc0' * 2 + b'\0' + b'\x30\x80\xc0' * 2))
                     + chunk(b'IEND', b''))


class MarkdownContracts(unittest.TestCase):
    def test_cyrillic_table_lists_code_image_and_pagebreak_are_preserved(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            png(root / 'plot.png')
            pages = parse_markdown('''# Отчёт G1

Штатное **движение** и `ICP`.

| Метод | Ошибка |
|---|---:|
| A | 1.2 |

- Прогноз
- Коррекция

```bash
echo "кириллица"
```

![Проверка](plot.png)

<!-- pagebreak -->

## Вывод
Проскальзывание колёс.
''', root)
            self.assertEqual(len(pages), 2)
            kinds = [block.kind for block in pages[0]]
            self.assertEqual(kinds, ['heading', 'paragraph', 'table', 'bullet', 'bullet', 'code', 'image'])
            table = next(block for block in pages[0] if block.kind == 'table')
            self.assertEqual(table.rows, [['Метод', 'Ошибка'], ['A', '1.2']])
            self.assertIn('Проскальзывание колёс.', pages[1][1].text)

    def test_remote_and_escaping_images_are_rejected_without_fetching(self):
        with tempfile.TemporaryDirectory() as directory:
            for image in ('https://example.invalid/image.png', '../secret.png', '/secret.png', 'C:/secret.png'):
                with self.subTest(image=image), self.assertRaisesRegex(ValueError, 'local|escape|relative'):
                    parse_markdown(f'![Недопустимо]({image})', Path(directory))

    def test_missing_image_unclosed_code_and_empty_pages_fail(self):
        with tempfile.TemporaryDirectory() as directory:
            for text in ('![Нет](missing.png)', '```cpp\nunclosed', '# A\n<!-- pagebreak -->\n'):
                with self.subTest(text=text), self.assertRaises(ValueError):
                    parse_markdown(text, Path(directory))

    def test_more_than_twelve_logical_pages_fails_before_loading_optional_libraries(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            source = root / 'report.md'
            source.write_text('\n<!-- pagebreak -->\n'.join('# Страница\nТекст.' for _ in range(13)), encoding='utf-8')
            with self.assertRaisesRegex(ValueError, '8.*12'):
                render_report(source, root / 'output', author='DarkDoll')
            self.assertFalse((root / 'output/rendering-manifest.json').exists())
            self.assertFalse((root / 'output/G1_REPORT.pdf').exists())


RENDERING_DEPS = all(importlib.util.find_spec(name) is not None for name in ('reportlab', 'docx', 'pypdf', 'PIL'))


@unittest.skipUnless(RENDERING_DEPS, 'install requirements-report.txt for PDF/DOCX integration checks')
class RenderedDocuments(unittest.TestCase):
    def test_missing_font_glyph_is_rejected_instead_of_publishing_blank_math(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            source = root / 'report.md'
            source.write_text('\n<!-- pagebreak -->\n'.join('# Страница\nСимвол: 🧭.' for _ in range(11)), encoding='utf-8')
            with self.assertRaisesRegex(ValueError, 'glyph|символ'):
                render_report(source, root / 'output', author='DarkDoll')
            self.assertFalse((root / 'output/G1_REPORT.pdf').exists())
            self.assertFalse((root / 'output/rendering-manifest.json').exists())

    def test_eleven_a4_pages_cyrillic_tables_images_author_and_hashes(self):
        from docx import Document
        from pypdf import PdfReader
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            png(root / 'plot.png')
            source = root / 'report.md'
            content = '\n\n'.join(['## Кириллица',
                                    'Штатное движение без дополнительных помех; проскальзывание колёс.',
                                    '| Метод | Результат |\n|---|---|\n| A | Проверен |',
                                    '- Прогноз\n- Коррекция', '```bash\necho ICP\n```',
                                    '![График](plot.png)'])
            source.write_text('\n<!-- pagebreak -->\n'.join(content for _ in range(11)), encoding='utf-8')
            manifest = render_report(source, root / 'output', author='DarkDoll')
            reader = PdfReader(root / 'output/G1_REPORT.pdf')
            self.assertEqual(len(reader.pages), 11)
            self.assertTrue(all(abs(float(page.mediabox.width) - 595.28) < 1 for page in reader.pages))
            text = '\n'.join(page.extract_text() for page in reader.pages)
            self.assertIn('проскальзывание колёс', text)
            self.assertIn('Проверен', text)
            doc = Document(root / 'output/G1_REPORT.docx')
            self.assertEqual(doc.core_properties.author, 'DarkDoll')
            self.assertEqual(len(doc.tables), 11)
            self.assertEqual(len(doc.inline_shapes), 11)
            self.assertIn('Штатное движение', '\n'.join(p.text for p in doc.paragraphs))
            self.assertEqual(manifest['pdf_pages'], 11)
            self.assertEqual(manifest['logical_pages'], 11)
            self.assertIsNone(manifest['docx_physical_pages'])
            self.assertEqual(manifest['source']['sha256'], hashlib.sha256(source.read_bytes()).hexdigest())
            for artifact in manifest['artifacts']:
                self.assertEqual(artifact['sha256'], hashlib.sha256((root / 'output' / artifact['path']).read_bytes()).hexdigest())
            self.assertEqual(json.loads((root / 'output/rendering-manifest.json').read_text())['author'], 'DarkDoll')

    def test_physical_page_overflow_is_rejected_without_publishing_artifacts(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            source = root / 'report.md'
            long_page = '# Слишком длинно\n\n' + ('Очень длинный текст. ' * 700)
            source.write_text('\n<!-- pagebreak -->\n'.join(long_page for _ in range(11)), encoding='utf-8')
            with self.assertRaisesRegex(ValueError, 'overflow|pages|страниц'):
                render_report(source, root / 'output', author='DarkDoll')
            self.assertFalse((root / 'output/G1_REPORT.pdf').exists())
            self.assertFalse((root / 'output/G1_REPORT.docx').exists())
            self.assertFalse((root / 'output/rendering-manifest.json').exists())


if __name__ == '__main__':
    unittest.main()
