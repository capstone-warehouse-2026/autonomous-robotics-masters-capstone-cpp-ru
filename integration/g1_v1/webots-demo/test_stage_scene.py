"""Проверяем калибровку замороженной сцены и отказы программы запуска без ROS и Docker."""
import hashlib
import importlib.util
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
SPEC = importlib.util.spec_from_file_location('stage_scene', HERE / 'stage-scene.py')
STAGE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(STAGE)
URDF = ROOT / 'ros2_ws/src/capstone_sim/resource/tiago_base.urdf'
PROTO = ROOT / 'simulation/webots_assets/projects/robots/pal_robotics/tiago_base/protos/TiagoBase.proto'
BASH = os.environ.get('G1_TEST_BASH') or shutil.which('bash')


class FrozenSceneTest(unittest.TestCase):
    def stage(self, directory, local_translation, classical_scale=0.5277975061):
        bundle = directory / 'bundle'
        observed = bundle / 'inputs' / STAGE.CASE / 'observed'
        provenance = bundle / 'provenance' / STAGE.CASE
        model = bundle / 'models/B'
        for path in (observed, provenance, model):
            path.mkdir(parents=True)
        world = ('WorldInfo {\n  basicTimeStep 4\n}\n'
                 'Viewpoint {\n  position 0 0 1\n}\n'
                 'TiagoBase {\n  lidarSlot [\n    Lidar {\n'
                 f'      translation {local_translation}\n'
                 '      name "capstone lidar"\n    }\n  ]\n}\n')
        world_blob = world.encode()
        (provenance / 'world.wbt').write_bytes(world_blob)
        params = dict(capture_id=STAGE.CASE,
                      world_sha256=hashlib.sha256(world_blob).hexdigest(),
                      reference_route_world_xy=[[0, 0], [1, 0], [1, 1]],
                      candidate_map_from_world_xy_yaw=[0, 0, 0])
        (provenance / 'route.json').write_text(json.dumps(params))
        map_blob, model_blob = b'1 1 0.05 0 0 0\n0\n', b'frozen-model\n'
        (observed / 'map.txt').write_bytes(map_blob)
        (model / 'model.txt').write_bytes(model_blob)
        index = {'classical_scale': classical_scale,
                 'model_hashes': {'B': hashlib.sha256(model_blob).hexdigest()},
                 'cases': [{'id': STAGE.CASE, 'variants': {'observed': {
                     'hashes': {'map.txt': hashlib.sha256(map_blob).hexdigest()}}}}]}
        (bundle / 'inputs/index.json').write_text(json.dumps(index))
        destination = directory / 'staged'
        STAGE.main(bundle, destination, URDF, PROTO)
        return destination, world

    def test_archived_and_current_mounts_match_their_own_world(self):
        original_urdf, original_proto = URDF.read_bytes(), PROTO.read_bytes()
        for local, expected in [('0 0 0.224', [0.202, 0, 0.22]),
                                ('0.198 0 0.059', [0.4, 0, 0.055])]:
            with self.subTest(local=local), tempfile.TemporaryDirectory() as temp:
                destination, _ = self.stage(Path(temp), local)
                robot = ET.parse(destination / 'tiago_base.urdf')
                transform = robot.find(".//plugin[@type='capstone_sim::LocalizationSensors']/lidarTranslation")
                self.assertEqual(list(map(float, transform.text.split())), expected)
                self.assertIsNone(robot.find(".//plugin[@type='capstone_sim_rgbd::RgbdCamera']"))
                self.assertIn(f'translation {local}', (destination / 'g1-demo.wbt').read_text())
                self.assertEqual(json.loads((destination / 'route.json').read_text())['classical_scale'],
                                 0.5277975061)
        self.assertEqual(URDF.read_bytes(), original_urdf)
        self.assertEqual(PROTO.read_bytes(), original_proto)

    def test_rotated_mount_is_rejected_instead_of_advertising_wrong_tf(self):
        world = 'lidarSlot [ Lidar {\n translation 0 0 0.224\n rotation 0 0 1 0.1\n name "capstone lidar"\n} ]'
        with self.assertRaisesRegex(ValueError, 'Unsupported rotated'):
            STAGE.lidar_translation(world, PROTO.read_text())

    def test_missing_sensor_is_rejected(self):
        with self.assertRaisesRegex(ValueError, 'Expected the capstone LiDAR'):
            STAGE.lidar_translation('TiagoBase {}', PROTO.read_text())

    def test_invalid_frozen_covariance_scale_is_rejected(self):
        for scale in (None, True, 0, -1, float('inf'), float('nan')):
            with self.subTest(scale=scale), tempfile.TemporaryDirectory() as temp:
                with self.assertRaisesRegex(ValueError, 'finite positive frozen classical_scale'):
                    self.stage(Path(temp), '0 0 0.224', scale)


@unittest.skipUnless(BASH, 'bash is required for launcher regression')
class LauncherTest(unittest.TestCase):
    def test_live_nodes_receive_the_same_frozen_covariance_scale(self):
        with tempfile.TemporaryDirectory() as temp:
            directory = Path(temp)
            setup = directory / 'setup.sh'
            setup.write_text('true\n', newline='\n')
            arguments = directory / 'arguments.txt'
            localizer = directory / 'localizer.sh'
            localizer.write_text('#!/usr/bin/env bash\nprintf "%s\\n" "$*" >> "$G1_ARGUMENTS_FILE"\n',
                                 newline='\n')
            localizer.chmod(0o755)
            safety = directory / 'safety.sh'
            safety.write_text('#!/usr/bin/env bash\nexit 0\n', newline='\n')
            safety.chmod(0o755)
            route = directory / 'route.json'
            route.write_text(json.dumps({'classical_scale': 0.5277975061}))
            driver = directory / 'driver.py'
            driver.write_text('import time\ntime.sleep(.2)\n')
            idle = directory / 'idle.py'
            idle.write_text('pass\n')
            launcher = (HERE / 'live.sh').read_text()
            for source, target in [('/opt/ros/jazzy/setup.bash', setup),
                                   ('/opt/g1/install/local_setup.bash', setup),
                                   ('/opt/g1/install/capstone_localization/lib/capstone_localization/localization_node', localizer),
                                   ('/opt/g1/install/capstone_safety/lib/capstone_safety/safety_monitor_node', safety),
                                   ('/opt/g1/data/route.json', route),
                                   ('/opt/g1/map.py', idle),
                                   ('/opt/g1/observe.py', idle),
                                   ('/opt/g1/drive.py', driver)]:
                launcher = launcher.replace(source, target.as_posix())
            launcher = launcher.replace('python3', '"' + Path(sys.executable).as_posix() + '"')
            script = directory / 'live.sh'
            script.write_text(launcher, newline='\n')
            environment = dict(os.environ, G1_RUN_DIR=directory.as_posix(),
                               G1_ARGUMENTS_FILE=arguments.as_posix())
            result = subprocess.run([BASH, str(script)], env=environment,
                                    capture_output=True, text=True, timeout=10)
            self.assertEqual(result.returncode, 0, result.stderr)
            calls = arguments.read_text().splitlines()
            self.assertEqual(len(calls), 2)
            self.assertTrue(any('method:=classical' in call for call in calls))
            self.assertTrue(any('method:=learned' in call for call in calls))
            self.assertTrue(all('covariance_scale:=0.5277975061' in call for call in calls))

    def test_clean_early_exit_without_route_completion_fails(self):
        with tempfile.TemporaryDirectory() as temp:
            directory = Path(temp)
            setup = directory / 'setup.sh'
            simulator = directory / 'simulator.sh'
            live = directory / 'live.sh'
            setup.write_text('true\n')
            simulator.write_text('exit 0\n')
            live.write_text('sleep 1\n')
            launcher = (HERE / 'start.sh').read_text()
            for source, target in [('/opt/ros/jazzy/setup.bash', setup),
                                   ('/opt/capstone/start_simulator.sh', simulator),
                                   ('/opt/g1/live.sh', live)]:
                launcher = launcher.replace(source, '"' + target.as_posix() + '"')
            script = directory / 'start.sh'
            script.write_text(launcher, newline='\n')
            environment = dict(os.environ, DISPLAY=':123', G1_OUTPUT_PARENT=directory.as_posix())
            result = subprocess.run([BASH, str(script)], env=environment,
                                    capture_output=True, text=True, timeout=10)
            self.assertEqual(result.returncode, 1, result.stderr)


if __name__ == '__main__':
    unittest.main()
