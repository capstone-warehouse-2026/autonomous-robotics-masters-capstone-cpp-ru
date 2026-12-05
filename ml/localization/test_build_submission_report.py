"""Проверить происхождение поставки: отсутствие доказательств, подмену файлов и выход путей за границы каталога."""
import copy
import hashlib
import json
from pathlib import Path
import tempfile
import unittest

from build_submission_report import REQUIRED_CHECKS, artifact_path, verify_manifest


class SubmissionEvidenceTest(unittest.TestCase):
    def manifest(self, root):
        (root/'evidence.txt').write_text('observed result\n')
        (root/'build.json').write_text(json.dumps({
            'code': {'commit': 'a'*40, 'tree': 'c'*40, 'dirty': False},
            'isolated_checkout': True,
            'commands': [{'command': 'colcon build', 'exit_code': 0,
                          'log': 'evidence.txt'}],
        }))
        manifest = {
            'schema_version': 1, 'status': 'final',
            'code': {'commit': 'a'*40, 'source_commit': 'b'*40, 'dirty': False},
            'environment': {'target': 'Jazzy'}, 'limitations': [],
            'checks': {name: {'status': 'pass', 'summary': 'Measured result',
                               'evidence': ['evidence.txt']} for name in REQUIRED_CHECKS},
            'artifacts': [{'path': 'evidence.txt',
                           'sha256': hashlib.sha256((root/'evidence.txt').read_bytes()).hexdigest(),
                           'role': 'verification', 'origin': 'synthetic unit fixture'}],
        }
        manifest['checks']['clean_build']['evidence'].append('build.json')
        manifest['artifacts'].append({
            'path': 'build.json', 'sha256': hashlib.sha256((root/'build.json').read_bytes()).hexdigest(),
            'role': 'clean_build_provenance', 'origin': 'synthetic unit fixture',
        })
        return manifest

    def test_tampered_evidence_is_rejected(self):
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            manifest = self.manifest(root)
            verify_manifest(manifest, root)
            (root/'evidence.txt').write_text('changed after verification\n')
            with self.assertRaisesRegex(ValueError, 'SHA-256 mismatch'):
                verify_manifest(manifest, root)

    def test_final_report_cannot_hide_pending_check_or_dirty_code(self):
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            manifest = self.manifest(root)
            manifest['code']['dirty'] = True
            with self.assertRaisesRegex(ValueError, 'clean code'):
                verify_manifest(manifest, root)
            manifest['code']['dirty'] = False
            manifest['checks']['mapping']['status'] = 'pending'
            with self.assertRaisesRegex(ValueError, 'passed check'):
                verify_manifest(manifest, root)
            manifest['status'] = 'draft'
            with self.assertRaisesRegex(ValueError, 'allow-draft'):
                verify_manifest(manifest, root)
            verify_manifest(manifest, root, allow_draft=True)

    def test_artifact_paths_cannot_leave_package_on_windows_or_posix(self):
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            for value in ('../outside', '/absolute', 'C:/outside', 'C:outside',
                          '\\server\\share', 'nested\\file'):
                with self.subTest(value=value), self.assertRaises(ValueError):
                    artifact_path(root, value)

    def test_final_build_must_belong_to_the_reported_commit(self):
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            manifest = self.manifest(root)
            proof = json.loads((root/'build.json').read_text())
            proof['code']['commit'] = 'd'*40
            (root/'build.json').write_text(json.dumps(proof))
            manifest['artifacts'][-1]['sha256'] = hashlib.sha256((root/'build.json').read_bytes()).hexdigest()
            with self.assertRaisesRegex(ValueError, 'same clean commit'):
                verify_manifest(manifest, root)


if __name__ == '__main__':
    unittest.main()
