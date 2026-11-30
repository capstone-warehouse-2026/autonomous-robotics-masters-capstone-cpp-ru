"""Dashboard data contracts: time-correct replay, targets, map and stale telemetry.

All data here is a tiny synthetic fixture, not evidence of physical navigation.
"""
import csv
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

    def test_live_missing_stale_and_reset_do_not_fabricate_motion(self):
        data = FleetData(self.run, 'live')
        self.assertIsNone(data.snapshot()['robots'][0]['pose'])
        self.assertFalse(data.snapshot()['clock_fresh'])
        data.set_clock(13)
        data.set_pose('robot_1', 13, -1, 1, 0)
        self.assertFalse(data.snapshot()['robots'][0]['stale'])
        data.set_clock(13.4)
        self.assertTrue(data.snapshot()['robots'][0]['stale'])
        data.set_clock(1)
        self.assertIsNone(data.snapshot()['robots'][0]['pose'])
        self.assertEqual(data.snapshot()['robots'][0]['trail'], [])

    def test_partial_file_keeps_last_complete_event_snapshot(self):
        data = FleetData(self.run, 'replay')
        with (self.run / 'runtime/events.csv').open('a') as stream:
            stream.write('17,assigned,')
        self.assertEqual(data.snapshot(7)['status'], 'completed')
        self.assertEqual(len(data.events), 6)

    def test_nonfinite_rejected(self):
        data = FleetData(self.run, 'live')
        for value in ['nan', 'inf', '-inf']:
            with self.assertRaises(ValueError):
                finite(value)
            with self.assertRaises(ValueError):
                data.set_pose('robot_1', 1, float(value), 0, 0)
        self.assertIsNone(data.snapshot()['robots'][0]['pose'])

    def test_idle_localization_wait_and_recovery_are_visible(self):
        self.write_csv('runtime/events.csv', ['sim_time', 'event', 'job_id', 'robot_id', 'detail'],
                       [self.events[0], [11, 'waiting_inputs', '', 'robot_1', 'stale pose'],
                        [13, 'inputs_restored', '', '', '']])
        data = FleetData(self.run, 'replay')
        self.assertEqual(data.snapshot(1)['status'], 'waiting_inputs')
        self.assertEqual(data.snapshot(3)['status'], 'running')

    def test_atomic_online_job_definitions_reload_and_replay_stays_read_only(self):
        scenario = yaml.safe_load((self.run / 'scenario.yaml').read_text())
        scenario['interactive'] = True
        (self.run / 'scenario.yaml').write_text(yaml.safe_dump(scenario))
        live = FleetData(self.run, 'live')
        replay = FleetData(self.run, 'replay')
        self.assertTrue(live.info()['controls_enabled'])
        self.assertFalse(replay.info()['controls_enabled'])
        extra = {**scenario['jobs'][0], 'id': 'online_job'}
        (self.run / 'runtime/accepted_jobs.yaml').write_text(yaml.safe_dump(
            {'jobs': [*scenario['jobs'], extra]}))
        self.assertEqual(live.snapshot()['total_jobs'], 2)
        self.assertEqual(live.jobs['online_job']['dropoff'], 'east')

    def test_acceptance_requires_fresh_coordinator_state(self):
        from types import SimpleNamespace
        scenario = yaml.safe_load((self.run / 'scenario.yaml').read_text())
        scenario['interactive'] = True
        (self.run / 'scenario.yaml').write_text(yaml.safe_dump(scenario))
        data = FleetData(self.run, 'live')
        self.assertFalse(data.snapshot()['accepting_jobs'])
        data.set_jobs(SimpleNamespace(accepting_jobs=True, mission_state='running', jobs=[]))
        self.assertTrue(data.snapshot()['accepting_jobs'])
        data.jobs_received -= 2
        self.assertFalse(data.snapshot()['accepting_jobs'])


if __name__ == '__main__':
    unittest.main()
