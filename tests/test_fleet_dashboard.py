"""Dashboard data contracts: time-correct replay, targets, map and stale telemetry.

All data here is a tiny synthetic fixture, not evidence of physical navigation.
"""
import csv
import json
import io
from pathlib import Path
import sys
import tempfile
import unittest

from PIL import Image
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from fleet_dashboard import FleetData, finite


class DashboardTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.run = Path(self.temp.name)
        for directory in ['inputs', 'runtime/plans', 'physical']:
            (self.run / directory).mkdir(parents=True)
        scenario = {'episode_id': 'synthetic-dashboard-contract',
                    'robots': [{'id': 'robot_1'}],
                    'stations': [{'id': 'west', 'x': -3, 'y': 1},
                                 {'id': 'east', 'x': 3, 'y': 1}],
                    'jobs': [{'id': 'job', 'pickup': 'west', 'dropoff': 'east'}]}
        (self.run / 'scenario.yaml').write_text(yaml.safe_dump(scenario))
        Image.new('L', (8, 6), 205).save(self.run / 'inputs/map.pgm')
        (self.run / 'inputs/warehouse-map.yaml').write_text(yaml.safe_dump(
            {'image': 'map.pgm', 'resolution': .05, 'origin': [-10, -10, 0]}))
        self.events = [
            [10, 'fleet_started', '', '', 'method=ecbs'],
            [11, 'assigned', 'job', 'robot_1', 'assignment=1;cost=0'],
            [12, 'planning_succeeded', '', '', 'plan=1;initial_conflicts=4'],
            [13, 'picked', 'job', 'robot_1', ''],
            [16, 'delivered', 'job', 'robot_1', ''],
            [16, 'fleet_completed', '', '', 'completed']]
        self.write_csv('runtime/events.csv',
                       ['sim_time', 'event', 'job_id', 'robot_id', 'detail'], self.events)
        self.write_csv('runtime/plans.csv', ['plan_id', 'variant', 'robot_id', 'step', 'x', 'y'],
                       [[1, 'resolved', 'robot_1', 0, -3, 1],
                        [1, 'resolved', 'robot_1', 1, -2, 1]])
        (self.run / 'runtime/plans/plan_1.yaml').write_text(yaml.safe_dump(
            {'plan_id': 1, 'initial_conflicts': 4, 'final_conflicts': 0}))
        self.write_csv('physical/trajectory.csv',
                       ['source', 'robot_id', 'sim_time', 'x', 'y', 'yaw'],
                       [['ground_truth', 'robot_1', t, t-13, 1, 0] for t in range(10, 18)])

    def write_csv(self, name, header, rows):
        with (self.run / name).open('w', newline='') as stream:
            writer = csv.writer(stream)
            writer.writerow(header)
            writer.writerows(rows)

    def test_seek_reconstructs_targets_without_future_plan_or_delivery(self):
        data = FleetData(self.run, 'replay')
        before = data.snapshot(1)
        self.assertEqual(before['robots'][0]['target'], 'west')
        self.assertEqual(before['robots'][0]['planned'], [])
        after = data.snapshot(3)
        self.assertEqual(after['robots'][0]['target'], 'east')
        self.assertEqual(after['robots'][0]['planned'], [[-3, 1], [-2, 1]])
        self.assertEqual(after['initial_conflicts'], 4)
        self.assertEqual(after['method'], 'ecbs')
        self.assertEqual(after['delivered'], 0)
        self.assertEqual(data.snapshot(7)['delivered'], 1)
        self.assertEqual(data.snapshot(7)['status'], 'completed')
        self.assertIsNone(data.snapshot(7)['robots'][0]['target'])
        self.assertEqual(data.snapshot(1)['robots'][0]['target'], 'west')

    def test_replay_dqn_policy_and_fallback_count_follow_time(self):
        (self.run / 'provenance.json').write_text(json.dumps({'dispatcher': 'dqn'}))
        self.events.append([14, 'dispatch_fallback', '', '', 'model unavailable'])
        self.write_csv('runtime/events.csv', ['sim_time', 'event', 'job_id', 'robot_id', 'detail'], self.events)
        data = FleetData(self.run, 'replay')
        self.assertEqual(data.snapshot(2)['dispatcher'], 'dqn')
        self.assertEqual(data.snapshot(2)['dispatch_fallbacks'], 0)
        self.assertEqual(data.snapshot(5)['dispatch_fallbacks'], 1)

    def test_replay_does_not_duplicate_numbered_navigation_stations(self):
        scenario = yaml.safe_load((self.run / 'scenario.yaml').read_text())
        scenario['stations'].append({'id': 'station_1', 'display_name': 'Станция 1', 'x': -9, 'y': 7})
        (self.run / 'scenario.yaml').write_text(yaml.safe_dump(scenario))
        (self.run / 'inputs/world_contract.yaml').write_text('{}')
        (self.run / 'inputs/warehouse-three-tiago.wbt').write_text(
            'DEF STATION_1 Solid { translation -8.8 7.5 0.002 }')
        data = FleetData(self.run, 'replay')
        targets = [s for s in data.stations if s['id'] == 'station_1']
        self.assertEqual(len(targets), 1)
        self.assertEqual(targets[0]['kind'], 'mission')
        self.assertEqual((targets[0]['x'], targets[0]['y']), (-9, 7))

    def test_map_pixels_and_world_origin_preserved(self):
        data = FleetData(self.run, 'replay')
        png = Image.open(io.BytesIO(data.map_png))
        self.assertEqual(png.size, (8, 6))
        self.assertEqual(png.getpixel((0, 0)), 205)
        self.assertEqual(data.info()['map']['origin'], [-10, -10, 0])
        self.assertEqual(data.snapshot(-10)['sim_time'], 10)
        self.assertEqual(data.snapshot(100)['sim_time'], 17)

    def test_navigation_goal_and_arrival_are_not_shown_as_cargo_service(self):
        scenario = yaml.safe_load((self.run / 'scenario.yaml').read_text())
        scenario['jobs'][0]['kind'] = 'navigate'
        (self.run / 'scenario.yaml').write_text(yaml.safe_dump(scenario))
        self.write_csv('runtime/events.csv', ['sim_time', 'event', 'job_id', 'robot_id', 'detail'],
                       [self.events[0], self.events[1], [16, 'arrived', 'job', 'robot_1', '']])
        data = FleetData(self.run, 'replay')
        self.assertEqual(data.snapshot(1)['robots'][0]['target'], 'east')
        self.assertEqual(data.snapshot(1)['robots'][0]['phase'], 'navigating')
        self.assertEqual(data.snapshot(6)['robots'][0]['phase'], 'arrived')
        self.assertEqual(data.snapshot(6)['delivered'], 1)


    def test_partial_file_keeps_last_complete_event_snapshot(self):
        data = FleetData(self.run, 'replay')
        with (self.run / 'runtime/events.csv').open('a') as stream:
            stream.write('17,assigned,')
        self.assertEqual(data.snapshot(7)['status'], 'completed')
        self.assertEqual(len(data.events), 6)


    def test_idle_localization_wait_and_recovery_are_visible(self):
        self.write_csv('runtime/events.csv', ['sim_time', 'event', 'job_id', 'robot_id', 'detail'],
                       [self.events[0], [11, 'waiting_inputs', '', 'robot_1', 'stale pose'],
                        [13, 'inputs_restored', '', '', '']])
        data = FleetData(self.run, 'replay')
        self.assertEqual(data.snapshot(1)['status'], 'waiting_inputs')
        self.assertEqual(data.snapshot(3)['status'], 'running')

    def test_recorded_job_definitions_reload_and_replay_stays_read_only(self):
        scenario = yaml.safe_load((self.run / 'scenario.yaml').read_text())
        scenario['interactive'] = True
        (self.run / 'scenario.yaml').write_text(yaml.safe_dump(scenario))
        replay = FleetData(self.run, 'replay')
        self.assertFalse(replay.info()['controls_enabled'])
        extra = {**scenario['jobs'][0], 'id': 'online_job'}
        (self.run / 'runtime/accepted_jobs.yaml').write_text(yaml.safe_dump(
            {'jobs': [*scenario['jobs'], extra]}))
        self.assertEqual(replay.snapshot()['total_jobs'], 2)
        self.assertEqual(replay.jobs['online_job']['dropoff'], 'east')



if __name__ == '__main__':
    unittest.main()
