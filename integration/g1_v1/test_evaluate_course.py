"""Регрессионные проверки границ файловой системы скрипта оценки; только стандартная библиотека.

Подмена Docker наблюдает настоящие источники подключений и моделирует видимость
файлов; сам скрипт выполняется. Отдельная проверка по запросу использует настоящий Docker.
"""
import json
import os
from pathlib import Path
import shlex
import shutil
import subprocess
import sys
import tempfile
import unittest


HERE = Path(__file__).resolve().parent
ROOT = HERE.parent.parent
# Тесты должны работать и с экспортом исходников только для чтения. Доказательства Docker
# сохраняем лишь по явному запросу; тестовые каталоги по умолчанию создаём во временной папке.
OUTPUT = Path(os.environ['G1_TEST_EVIDENCE_DIR']) if os.environ.get('G1_TEST_EVIDENCE_DIR') else None

DOCKER_DOUBLE = r'''import json, os, pathlib, re, sys
def host_path(value):
    if os.name == 'nt' and re.match(r'^/[a-zA-Z]/', value):
        value = value[1].upper() + ':' + value[2:]
    return pathlib.Path(value).resolve()
args = sys.argv[1:]
if args[:2] == ['image', 'inspect']:
    print('sha256:' + '1' * 64)
    raise SystemExit(0)
if not args or args[0] != 'run':
    raise SystemExit('unexpected Docker command: ' + repr(args))
mounts = []
for i, arg in enumerate(args):
    if arg == '--mount':
        fields = dict(part.split('=', 1) if '=' in part else (part, True)
                      for part in args[i + 1].split(','))
        mounts.append({'source': str(host_path(fields['src'])),
                       'target': fields['dst'], 'readonly': bool(fields.get('readonly'))})
command = ' '.join(args)
phase = 'infer' if ' infer ' in command else 'score' if ' score ' in command else 'build'
secret = host_path(os.environ['G1_TEST_FORBIDDEN'])
visible = [m['target'] for m in mounts
           if secret == host_path(m['source']) or secret.is_relative_to(host_path(m['source']))]
row = {'phase': phase, 'mounts': mounts, 'gt_visible_via': visible,
       'network_none': '--network' in args and args[args.index('--network') + 1] == 'none',
       'image': args[args.index('-ec') - 1],
       'user': args[args.index('--user') + 1] if '--user' in args else None}
with open(os.environ['G1_TEST_DOCKER_LOG'], 'a', encoding='utf-8') as stream:
    stream.write(json.dumps(row) + '\n')
if phase == 'build':
    target = next(host_path(m['source']) for m in mounts if m['target'] in ('/build', '/work'))
    prefix = target / 'install'
    binary = prefix / 'capstone_localization/lib/capstone_localization'
    binary.mkdir(parents=True, exist_ok=True)
    for name in ('localization_replay', 'localization_metrics'):
        p = binary / name
        p.write_text('#!/bin/sh\nexit 0\n', encoding='utf-8')
        p.chmod(0o755)
    (prefix / 'local_setup.bash').write_text(':\n', encoding='utf-8')
'''

FILESYSTEM_PROBE = '''import json, os, pathlib, sys
mode = sys.argv[1]
def argument(name):
    return pathlib.Path(sys.argv[sys.argv.index(name) + 1])
assert os.access(argument('--executable'), os.X_OK), 'current executable missing'
if mode == 'infer':
    candidates = ('/workspace/.cache/nested-dataset/truth/SECRET_GT.txt',
                  '/truth/SECRET_GT.txt', '/raw/SECRET_RAW.txt')
    accessible = [name for name in candidates if pathlib.Path(name).exists()]
    assert not accessible, 'GT leaked through container filesystem: ' + repr(accessible)
    assert not pathlib.Path('/source').exists(), 'inference received build sources'
    assert not pathlib.Path('/build').exists(), 'inference received whole build directory'
    result = {'phase': mode, 'gt_accessible': accessible, 'executable_present': True}
    destination = argument('--predictions') / 'filesystem-probe.json'
else:
    assert (argument('--truth') / 'SECRET_GT.txt').read_text() == 'held-out ground truth\\n'
    assert (argument('--predictions') / 'filesystem-probe.json').exists()
    result = {'phase': mode, 'truth_score_only': True, 'executable_present': True}
    destination = argument('--results') / 'filesystem-probe.json'
destination.write_text(json.dumps(result) + '\\n')
print(json.dumps(result))
'''


def bash_executable():
    if os.environ.get('G1_TEST_BASH'):
        return os.environ['G1_TEST_BASH']
    if os.name == 'nt':
        git = shutil.which('git')
        if git:
            candidate = Path(git).parent.parent / 'bin/bash.exe'
            if candidate.exists():
                return str(candidate)
    bash = shutil.which('bash')
    if not bash:
        raise unittest.SkipTest('Bash is required')
    return bash


class EvaluationBoundaryTests(unittest.TestCase):
    def setUp(self):
        if OUTPUT is not None:
            OUTPUT.mkdir(parents=True, exist_ok=True)
        self.temp = tempfile.TemporaryDirectory(prefix='wrapper-', dir=OUTPUT)
        self.addCleanup(self.temp.cleanup)
        self.home = Path(self.temp.name)
        self.repo = self.home / 'checkout'
        self.wrapper = self.repo / 'integration/g1_v1/evaluate_course.sh'
        self.wrapper.parent.mkdir(parents=True)
        shutil.copyfile(HERE / 'evaluate_course.sh', self.wrapper)
        package = self.repo / 'ros2_ws/src/capstone_localization'
        for name in ('src', 'include', 'launch', 'maps', 'models'):
            (package / name).mkdir(parents=True)
        (package / 'CMakeLists.txt').write_text('cmake_minimum_required(VERSION 3.22)\n', encoding='utf-8')
        (package / 'package.xml').write_text('<package format="3"/>\n', encoding='utf-8')
        (package / 'src/current.cpp').write_text('// current source\n', encoding='utf-8')
        (package / 'models/covariance_mlp.txt').write_text('packaged model\n', encoding='utf-8')
        driver = self.repo / 'ml/localization/course_evaluate.py'
        driver.parent.mkdir(parents=True)
        driver.write_text('# driver snapshot\n', encoding='utf-8')
        self.dataset = self.repo / '.cache/nested-dataset'
        for name in ('inputs', 'models', 'truth', 'raw', 'archived-estimates'):
            (self.dataset / name).mkdir(parents=True)
        self.secret = self.dataset / 'truth/SECRET_GT.txt'
        self.secret.write_text('held-out ground truth\n', encoding='utf-8')
        (self.dataset / 'raw/SECRET_RAW.txt').write_text('raw truth\n', encoding='utf-8')
        self.work = self.repo / '.cache/work'
        self.log = self.home / 'docker.jsonl'
        self.bin = self.home / 'bin'
        self.bin.mkdir()
        double = self.home / 'docker_double.py'
        double.write_text(DOCKER_DOUBLE, encoding='utf-8')
        docker = self.bin / 'docker'
        docker.write_text('#!/usr/bin/env bash\nexec ' + shlex.quote(Path(sys.executable).as_posix())
                          + ' ' + shlex.quote(double.as_posix()) + ' "$@"\n', encoding='utf-8')
        docker.chmod(0o755)

    def run_wrapper(self, mode='replay'):
        env = os.environ.copy()
        env.update(PATH=str(self.bin) + os.pathsep + env['PATH'],
                   G1_TEST_DOCKER_LOG=str(self.log), G1_TEST_FORBIDDEN=str(self.secret),
                   G1_EVALUATION_MODE=mode)
        result = subprocess.run([bash_executable(), str(self.wrapper), str(self.dataset),
                                 str(self.work), '--case', 'example'], cwd=self.repo,
                                env=env, text=True, capture_output=True, timeout=60)
        rows = [json.loads(line) for line in self.log.read_text(encoding='utf-8').splitlines()] if self.log.exists() else []
        return result, rows

    def test_nested_dataset_truth_is_not_reachable_during_inference(self):
        result, rows = self.run_wrapper()
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        inference = [row for row in rows if row['phase'] == 'infer']
        self.assertEqual(len(inference), 1)
        self.assertEqual(inference[0]['gt_visible_via'], [],
                         'inference can read nested dataset/truth through a parent bind mount')

    def make_symlink(self, target, link):
        try:
            link.symlink_to(target, target_is_directory=target.is_dir())
        except OSError as error:
            self.skipTest(f'Symlink creation is unavailable: {error}')

    def test_inputs_symlink_to_dataset_is_rejected_before_build(self):
        (self.dataset / 'inputs').rmdir()
        self.make_symlink(self.dataset, self.dataset / 'inputs')
        result, rows = self.run_wrapper()
        self.assertNotEqual(result.returncode, 0, 'inputs symlink exposes the full dataset to inference')
        self.assertEqual(rows, [], 'reject the unsafe tree before creating containers')

    def test_models_symlink_to_dataset_is_rejected_before_build(self):
        (self.dataset / 'models').rmdir()
        self.make_symlink(self.dataset, self.dataset / 'models')
        result, rows = self.run_wrapper()
        self.assertNotEqual(result.returncode, 0, 'models symlink exposes the full dataset to inference')
        self.assertEqual(rows, [])

    def test_nested_public_symlink_to_truth_is_rejected_before_build(self):
        self.make_symlink(self.dataset / 'truth', self.dataset / 'inputs/leak')
        result, rows = self.run_wrapper()
        self.assertNotEqual(result.returncode, 0, 'input tree must not contain links into evaluator data')
        self.assertEqual(rows, [])

    def test_truth_canonical_path_inside_inputs_is_rejected(self):
        self.secret.unlink()
        (self.dataset / 'truth').rmdir()
        nested = self.dataset / 'inputs/truth'
        nested.mkdir()
        self.make_symlink(nested, self.dataset / 'truth')
        result, rows = self.run_wrapper()
        self.assertNotEqual(result.returncode, 0, 'inputs overlap the canonical truth directory')
        self.assertEqual(rows, [])

    def test_build_never_mounts_repository_or_dataset(self):
        result, rows = self.run_wrapper()
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        build = next(row for row in rows if row['phase'] == 'build')
        self.assertEqual(build['gt_visible_via'], [])
        for mount in build['mounts']:
            self.assertNotEqual(Path(mount['source']), self.repo)
            self.assertFalse(Path(mount['source']).is_relative_to(self.dataset))

    def test_inference_mounts_only_public_inputs_driver_install_and_predictions(self):
        result, rows = self.run_wrapper()
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        inference = next(row for row in rows if row['phase'] == 'infer')
        mounts = {mount['target']: mount for mount in inference['mounts']}
        self.assertEqual(set(mounts), {'/inputs', '/models', '/driver/course_evaluate.py', '/runtime', '/predictions'})
        self.assertEqual({target for target, mount in mounts.items() if not mount['readonly']}, {'/predictions'})
        self.assertTrue(all(row['network_none'] for row in rows))

    def test_existing_old_install_does_not_skip_current_build(self):
        binary = self.work / 'install/capstone_localization/lib/capstone_localization'
        binary.mkdir(parents=True)
        for name in ('localization_metrics', 'localization_replay'):
            p = binary / name
            p.write_text('#!/bin/sh\nexit 0\n', encoding='utf-8')
            p.chmod(0o755)
        result, rows = self.run_wrapper()
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        self.assertEqual(sum(row['phase'] == 'build' for row in rows), 1,
                         'existing install must not bypass a build of the current source/image')

    def test_build_export_excludes_nested_cache_and_git(self):
        source = self.repo / 'ros2_ws/src/capstone_localization/src'
        for directory in ('.cache', '.git'):
            (source / directory).mkdir()
            (source / directory / 'SECRET').write_text('not source\n', encoding='utf-8')
        result, rows = self.run_wrapper()
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        build = next(row for row in rows if row['phase'] == 'build')
        exported = next((Path(m['source']) for m in build['mounts'] if m['target'] == '/source'), None)
        self.assertIsNotNone(exported, 'build must receive a minimal source export')
        self.assertTrue((exported / 'capstone_localization/src/current.cpp').exists())
        self.assertEqual((exported / 'capstone_localization/models/covariance_mlp.txt').read_text(),
                         'packaged model\n')
        self.assertFalse(any(p.name in ('.git', '.cache') for p in exported.rglob('*')))

    def test_all_phases_use_the_inspected_immutable_image_id(self):
        result, rows = self.run_wrapper()
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        self.assertTrue(rows)
        self.assertEqual({row['image'] for row in rows}, {'sha256:' + '1' * 64})

    @unittest.skipIf(os.name == 'nt', 'Linux UID/GID ownership contract')
    def test_linux_containers_keep_the_owner_of_private_build_directories(self):
        result, rows = self.run_wrapper()
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        self.assertEqual({row['user'] for row in rows}, {f'{os.getuid()}:{os.getgid()}'})

    def test_archived_mode_exposes_truth_only_to_score(self):
        result, rows = self.run_wrapper('archived')
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        self.assertEqual([row['phase'] for row in rows], ['build', 'score'])
        self.assertEqual(rows[0]['gt_visible_via'], [])
        score = {mount['target']: mount for mount in rows[1]['mounts']}
        self.assertEqual(Path(score['/truth']['source']), self.dataset / 'truth')
        self.assertTrue(score['/truth']['readonly'])
        self.assertEqual(Path(score['/predictions']['source']), self.dataset / 'archived-estimates')
        self.assertTrue(score['/predictions']['readonly'])
        self.assertEqual({target for target, mount in score.items() if not mount['readonly']}, {'/results'})


@unittest.skipUnless(os.environ.get('G1_EVALUATE_DOCKER_TESTS') == '1',
                     'set G1_EVALUATE_DOCKER_TESTS=1 for the real Docker filesystem probe')
class DockerFilesystemProbeTests(unittest.TestCase):
    def setUp(self):
        self.fixture = EvaluationBoundaryTests('test_nested_dataset_truth_is_not_reachable_during_inference')
        self.fixture.setUp()
        self.addCleanup(self.fixture.doCleanups)
        self.package = self.fixture.repo / 'ros2_ws/src/capstone_localization'
        (self.package / 'package.xml').write_text('''<?xml version="1.0"?>
<package format="3"><name>capstone_localization</name><version>0.1.0</version>
<description>Synthetic Docker filesystem probe</description>
<maintainer email="test@example.invalid">Test fixture</maintainer><license>MIT</license>
<buildtool_depend>ament_cmake</buildtool_depend>
<export><build_type>ament_cmake</build_type></export></package>
''', encoding='utf-8')
        (self.fixture.repo / 'ml/localization/course_evaluate.py').write_text(FILESYSTEM_PROBE, encoding='utf-8')

    def run_real_wrapper(self, include_replay=True):
        install_replay = '''install(PROGRAMS "${CMAKE_CURRENT_BINARY_DIR}/tool"
  DESTINATION lib/${PROJECT_NAME} RENAME localization_replay)''' if include_replay else ''
        (self.package / 'CMakeLists.txt').write_text('''cmake_minimum_required(VERSION 3.22)
project(capstone_localization NONE)
find_package(ament_cmake REQUIRED)
file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/tool" "#!/bin/sh\\nexit 0\\n")
install(PROGRAMS "${CMAKE_CURRENT_BINARY_DIR}/tool"
  DESTINATION lib/${PROJECT_NAME} RENAME localization_metrics)
''' + install_replay + '\nament_package()\n', encoding='utf-8')
        env = os.environ.copy()
        # Намеренно удаляем унаследованные обходы: преобразованием путей MSYS управляет сам скрипт.
        env.pop('MSYS_NO_PATHCONV', None)
        env.pop('MSYS2_ARG_CONV_EXCL', None)
        env['G1_EVALUATION_MODE'] = 'replay'
        result = subprocess.run([bash_executable(), str(self.fixture.wrapper),
                                 str(self.fixture.dataset), str(self.fixture.work)],
                                cwd=self.fixture.repo, env=env, text=True,
                                capture_output=True, timeout=150)
        evidence = (OUTPUT or self.fixture.home) / (self.fixture.home.name + '-docker.log')
        evidence.write_text(result.stdout + result.stderr, encoding='utf-8')
        return result, evidence

    def test_real_container_cannot_read_nested_truth_but_score_can(self):
        result, evidence = self.run_real_wrapper()
        self.assertEqual(result.returncode, 0, str(evidence) + '\n' + result.stdout + result.stderr)
        inference = json.loads((self.fixture.work / 'predictions/filesystem-probe.json').read_text())
        score = json.loads((self.fixture.work / 'results/filesystem-probe.json').read_text())
        self.assertEqual(inference['gt_accessible'], [])
        self.assertTrue(score['truth_score_only'])
        ((OUTPUT or self.fixture.home) / (self.fixture.home.name + '-probe.json')).write_text(
            json.dumps({'inference': inference, 'score': score}, indent=2) + '\n', encoding='utf-8')

    def test_real_build_rejects_a_missing_replay_binary(self):
        result, evidence = self.run_real_wrapper(include_replay=False)
        self.assertNotEqual(result.returncode, 0, str(evidence))
        self.assertFalse((self.fixture.work / 'predictions').exists(),
                         'inference must not start with an incomplete install')


if __name__ == '__main__':
    unittest.main()
