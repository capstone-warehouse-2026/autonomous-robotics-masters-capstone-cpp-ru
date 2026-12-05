"""Проверяем манифесты маршрута и ограничения без ROS и входов симулятора."""
import ast
import json
import math
from pathlib import Path
import tempfile
import types
import unittest

from drive_route import read_route, route_limits, validate_slam_publishers


def load_geometry(name):
    tree = ast.parse(Path(__file__).with_name('drive.py').read_text())
    function = next(item for item in tree.body if isinstance(item, ast.FunctionDef)
                    and item.name == name)
    module = types.ModuleType('geometry')
    module.math = math
    exec(compile(ast.Module(body=[function], type_ignores=[]), '<route geometry>', 'exec'), module.__dict__)
    return getattr(module, name)


class RouteTest(unittest.TestCase):
    def test_scan_guard_uses_robot_centre_for_the_recorded_stop_return(self):
        transform = load_geometry('transform_scan_guard')
        bearing, distance = transform([(math.pi/4, .447967)], .4, 0, 0)[0]
        self.assertAlmostEqual(distance, .7836343763817635, places=9)
        self.assertGreater(distance, .65)
        self.assertLess(abs(bearing), math.pi/4)

    def test_scan_guard_rotates_front_sector_and_preserves_real_close_obstacle(self):
        transform = load_geometry('transform_scan_guard')
        bearing, distance = transform([(0, .5)], 0, 0, math.pi/2)[0]
        self.assertAlmostEqual(bearing, math.pi/2)
        self.assertAlmostEqual(distance, .5)
        # Обратный луч датчика, установленного впереди, может оказаться близко к
        # роботу даже при большей исходной дальности; защита всё равно должна сработать.
        _, close = transform([(math.pi, .7)], .4, 0, 0)[0]
        self.assertAlmostEqual(close, .3)
        self.assertLess(close, .45)
        with self.assertRaises(ValueError):
            transform([(0, .5)], float('nan'), 0, 0)

    def test_mapping_pose_requires_single_slam_publisher(self):
        def endpoint(name, namespace='/'):
            return types.SimpleNamespace(node_name=name, node_namespace=namespace)
        validate_slam_publishers([endpoint('slam_toolbox')])
        for publishers in ([], [endpoint('ground_truth')], [endpoint('slam_toolbox'), endpoint('other')],
                           [endpoint('slam_toolbox', '/evaluation')]):
            with self.subTest(publishers=publishers), self.assertRaises(ValueError):
                validate_slam_publishers(publishers)

    def test_closed_map_route_is_valid_and_duplicates_are_removed(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)/'route.json'
            path.write_text(json.dumps({'frame': 'map', 'waypoints': [[0, 0], [1, 1], [1, 1], [0, 0]]}))
            route, yaw = read_route(path)
            self.assertEqual(route, [(0, 0), (1, 1), (0, 0)])
            self.assertEqual(yaw, 0)
            path.write_text(json.dumps({'frame': 'world', 'waypoints': [[0, 0], [1, 1]]}))
            with self.assertRaisesRegex(ValueError, 'map frame'):
                read_route(path)

    def test_long_route_gets_length_and_turn_budget(self):
        length, simulation, wall = route_limits([(0, 0), (10, 0), (10, 10), (0, 0)], .15)
        self.assertAlmostEqual(length, 20+math.sqrt(200))
        self.assertGreater(simulation, length/.15)
        self.assertGreater(wall, simulation)
        with self.assertRaises(ValueError):
            route_limits([(0, 0), (1, 0)], .3)

    def test_diagonal_corridor_uses_segment_distance_not_bounding_box(self):
        # Загружаем только эту чистую функцию: весь модуль контроллера требует ROS.
        distance = load_geometry('route_distance')
        self.assertAlmostEqual(distance(0, 1, [(0, 0), (1, 1)]), math.sqrt(.5))
        self.assertEqual(distance(.5, .5, [(0, 0), (1, 1)]), 0)
        self.assertAlmostEqual(distance(2, 2, [(0, 0), (1, 1)]), math.sqrt(2))


if __name__ == '__main__':
    unittest.main()
