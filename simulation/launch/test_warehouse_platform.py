"""Проверка выбора контейнера или WSL без запуска Webots и без установленного ROS."""
from pathlib import Path
import runpy
import sys
import types
import unittest
from unittest.mock import patch


LAUNCH = Path(__file__).with_name('warehouse.launch.py')


class ContainerPlatformTest(unittest.TestCase):
    def load_launch(self, marker, wsl):
        utils = types.ModuleType('webots_ros2_driver.utils')
        original_detector = lambda: wsl
        utils.is_wsl = original_detector
        driver = types.ModuleType('webots_ros2_driver')
        driver.__path__ = []
        driver.utils = utils
        launcher = types.ModuleType('webots_ros2_driver.webots_launcher')
        launcher.WebotsLauncher = object
        controller = types.ModuleType('webots_ros2_driver.webots_controller')
        controller.WebotsController = object
        substitutions = types.ModuleType('launch.substitutions')
        substitutions.EnvironmentVariable = object
        packages = types.ModuleType('ament_index_python.packages')
        packages.get_package_share_directory = lambda _: '/unused'
        modules = {
            'launch': types.ModuleType('launch'),
            'launch.substitutions': substitutions,
            'ament_index_python': types.ModuleType('ament_index_python'),
            'ament_index_python.packages': packages,
            'webots_ros2_driver': driver,
            'webots_ros2_driver.utils': utils,
            'webots_ros2_driver.webots_launcher': launcher,
            'webots_ros2_driver.webots_controller': controller,
        }
        with patch.dict(sys.modules, modules), patch('os.path.isfile', lambda path: path == marker):
            runpy.run_path(str(LAUNCH))
        return utils, original_detector

    def test_wsl_container_uses_linux_routing(self):
        for marker in ('/.dockerenv', '/run/.containerenv'):
            with self.subTest(marker=marker):
                utils, _ = self.load_launch(marker, True)
                self.assertFalse(utils.is_wsl())

    def test_native_wsl_keeps_upstream_detector(self):
        utils, detector = self.load_launch(None, True)
        self.assertIs(utils.is_wsl, detector)
        self.assertTrue(utils.is_wsl())

    def test_native_linux_keeps_upstream_detector(self):
        utils, detector = self.load_launch(None, False)
        self.assertIs(utils.is_wsl, detector)
        self.assertFalse(utils.is_wsl())


if __name__ == '__main__':
    unittest.main()
