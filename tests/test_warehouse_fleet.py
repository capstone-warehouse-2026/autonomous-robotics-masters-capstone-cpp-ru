"""Contracts for the three-TIAGo variant of the shared warehouse."""
from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from warehouse_fleet import prepare_warehouse, warehouse_display_stations, ROOT  # noqa: E402
import yaml  # noqa: E402


class WarehouseFleetTests(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        self.output = Path(self.directory.name)
        self.scenario = yaml.safe_load((ROOT / 'ros2_ws/src/capstone_fleet_runtime/scenarios/'
                                       'warehouse_three.yaml').read_text())

    def test_preserves_main_geometry_and_real_tiago_template(self):
        source = (ROOT / 'simulation/worlds/warehouse.wbt').read_text()
        world, _ = prepare_warehouse(self.output, self.scenario)
        text = world.read_text()
        static = text.split('\nTiagoBase {')[0].replace(
            str(ROOT / 'simulation/protos/WarehouseRack.proto'), '../protos/WarehouseRack.proto')
        self.assertEqual(static, source.split('\nTiagoBase {')[0])
        self.assertEqual(text.count('\nTiagoBase {'), 3)
        self.assertEqual(text.count('name "capstone lidar"'), 3)
        self.assertEqual(text.count('supervisor TRUE'), 3)
        for index in range(1, 4):
            self.assertIn(f'name "robot_{index}"', text)
        self.assertNotIn('name "tiago_base"', text)

    def test_six_numbered_targets_are_on_lattice_inside_real_floor_markers(self):
        stations = {s['id']: s for s in self.scenario['stations']}
        self.assertEqual(len(stations), 10)
        for marker in warehouse_display_stations():
            target = stations[marker['id']]
            for axis in ['x', 'y']:
                self.assertLessEqual(abs(marker[axis] - target[axis]), .6)
                self.assertEqual(target[axis], round(target[axis]))
        self.assertEqual(warehouse_display_stations(self.scenario['stations']), [])
        # A custom/old manifest without these targets still shows marker labels.
        self.assertEqual(len(warehouse_display_stations(self.scenario['stations'][:4])), 6)

    def test_shifts_map_origin_only_and_keeps_sensor_map_pixels(self):
        source = ROOT / 'ros2_ws/src/capstone_localization/maps/warehouse-map.yaml'
        old = yaml.safe_load(source.read_text())
        _, map_path = prepare_warehouse(self.output, self.scenario)
        new = yaml.safe_load(map_path.read_text())
        self.assertEqual(new['origin'], [old['origin'][0] - 8, *old['origin'][1:]])
        self.assertEqual(new['resolution'], old['resolution'])
        self.assertEqual((map_path.parent / new['image']).read_bytes(),
                         (source.parent / old['image']).read_bytes())

    def test_rejects_duplicate_names_and_wrong_robot_count(self):
        self.scenario['robots'][1]['id'] = 'robot_1'
        with self.assertRaises(ValueError):
            prepare_warehouse(self.output, self.scenario)
        self.scenario['robots'].pop()
        with self.assertRaises(ValueError):
            prepare_warehouse(self.output, self.scenario)

    def test_records_actual_g4_execution_profile(self):
        prepare_warehouse(self.output, self.scenario, controller='g4')
        contract = yaml.safe_load((self.output / 'inputs/world_contract.yaml').read_text())
        self.assertEqual(contract['controller'],
                         'G4 Pure Pursuit with independent safety monitor per robot')

    def test_gui_rate_limit_preserves_physics_sensors_and_static_geometry(self):
        source = (ROOT / 'simulation/worlds/warehouse.wbt').read_text()
        world, _ = prepare_warehouse(self.output, self.scenario, display_fps=20)
        text = world.read_text()
        self.assertIn('WorldInfo {\n  FPS 20\n', text)
        static = text.split('\nTiagoBase {')[0].replace('  FPS 20\n', '').replace(
            str(ROOT / 'simulation/protos/WarehouseRack.proto'), '../protos/WarehouseRack.proto')
        self.assertEqual(static, source.split('\nTiagoBase {')[0])
        self.assertIn('basicTimeStep 4', text)
        self.assertEqual(text.count('name "capstone lidar"'), 3)
        contract = yaml.safe_load((self.output / 'inputs/world_contract.yaml').read_text())
        self.assertEqual(contract['display_fps_limit'], 20)


if __name__ == '__main__':
    unittest.main()
