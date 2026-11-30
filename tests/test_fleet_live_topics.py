"""ROS-shaped telemetry contracts without fixtures/files or a running DDS graph."""
import io
from pathlib import Path
import sys
from types import SimpleNamespace as N
import unittest
from unittest.mock import patch

from PIL import Image

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from fleet_dashboard import FleetData


def header():
    return N(frame_id='map', stamp=N(sec=10, nanosec=0))


def state(status='running', plan_id=1):
    return N(header=header(), episode_id='ros_episode', interactive=True, mission_state=status,
             planner='cbs', dispatcher='hungarian', dispatch_fallbacks=0, plan_id=plan_id, step=2, reason='',
             robots=[N(robot_id='robot_1', job_id='job', phase='navigating', target_station='east')],
             stations=[N(id='east', display_name='Восточная', kind='mission', x=3., y=1.)])


def jobs(status='active'):
    return N(header=header(), accepting_jobs=True, mission_state='running', jobs=[
        N(id='job', pickup='', dropoff='east', robot_id='robot_1', state=status,
          kind='navigate', requested_robot='robot_1')])


def grid():
    return N(header=header(), info=N(width=2, height=2, resolution=.5,
        origin=N(position=N(x=-1., y=-2.), orientation=N(x=0., y=0., z=0., w=1.))), data=[0, 100, -1, 0])


def plan(plan_id=1, valid=True):
    path = N(header=header(), poses=[N(header=header(), pose=N(position=N(x=x, y=1.))) for x in [2., 3.]])
    return N(header=header(), plan_id=plan_id, valid=valid, initial_conflicts=4, final_conflicts=0,
             robots=[N(robot_id='robot_1', independent=path, resolved=path)])


class LiveTopicTests(unittest.TestCase):
    def setUp(self):
        self.data = FleetData(Path('/tmp/no-telemetry-files-needed'), 'live')

    def ready(self):
        self.data.set_map(grid())
        self.data.set_state(state())
        self.data.set_jobs(jobs())
        self.data.set_clock(10)

    def test_all_live_information_comes_from_topics_without_file_reads(self):
        with patch.object(Path, 'read_text', side_effect=AssertionError('file read in live mode')), \
                patch.object(Path, 'open', side_effect=AssertionError('file open in live mode')):
            data = FleetData(Path('/tmp/no-telemetry-files-needed'), 'live')
            self.assertFalse(data.info()['ready'])
            data.set_map(grid())
            data.set_state(state())
            data.set_jobs(jobs())
            data.set_plan(plan())
            data.set_clock(10)
            data.set_pose('robot_1', 10, 2., 1., 0.)
            data.set_event(N(header=header(), event='assigned', job_id='job', robot_id='robot_1', detail='ROS'))
            info, snapshot = data.info(), data.snapshot()
            self.assertTrue(info['ready'])
            self.assertEqual(info['stations'][0]['name'], 'Восточная')
            self.assertEqual(snapshot['robots'][0]['target'], 'east')
            self.assertEqual(snapshot['robots'][0]['planned'], [[2., 1.], [3., 1.]])
            self.assertEqual(snapshot['initial_conflicts'], 4)
            self.assertEqual(snapshot['events'][0]['detail'], 'ROS')
            self.assertEqual(snapshot['job_status'][0]['kind'], 'navigate')
            self.assertTrue(snapshot['accepting_jobs'])

    def test_occupancy_grid_orientation_origin_and_unknown_values(self):
        self.data.set_map(grid())
        raster = Image.open(io.BytesIO(self.data.map_png))
        self.assertEqual(list(raster.getdata()), [205, 255, 255, 0])
        self.assertEqual(self.data.map['origin'], [-1., -2., 0])
        self.assertEqual(self.data.map['resolution'], .5)
        invalid = grid()
        invalid.info.origin.orientation.z = .2
        with self.assertRaises(ValueError):
            self.data.set_map(invalid)

    def test_matching_plan_only_and_explicit_invalidation(self):
        self.ready()
        self.data.set_plan(plan(2))
        self.assertEqual(self.data.snapshot()['robots'][0]['planned'], [])
        self.data.set_state(state(plan_id=2))
        self.assertEqual(len(self.data.snapshot()['robots'][0]['planned']), 2)
        self.data.set_plan(plan(2, valid=False))
        self.assertEqual(self.data.snapshot()['robots'][0]['planned'], [])
        self.assertIsNone(self.data.snapshot()['initial_conflicts'])

    def test_pose_staleness_clock_reset_and_nonfinite_rejection(self):
        self.ready()
        self.assertIsNone(self.data.snapshot()['robots'][0]['pose'])
        self.data.set_pose('robot_1', 10, 2., 1., 0.)
        self.assertFalse(self.data.snapshot()['robots'][0]['stale'])
        self.data.set_clock(10.4)
        self.assertTrue(self.data.snapshot()['robots'][0]['stale'])
        for value in [float('nan'), float('inf')]:
            with self.assertRaises(ValueError):
                self.data.set_pose('robot_1', 10, value, 1., 0.)
        self.data.set_clock(1)
        self.assertIsNone(self.data.snapshot()['robots'][0]['pose'])
        self.assertFalse(self.data.snapshot()['accepting_jobs'])

    def test_both_state_and_jobs_must_be_fresh_and_running(self):
        self.ready()
        self.assertTrue(self.data.snapshot()['accepting_jobs'])
        self.data.set_state(state(status='waiting_inputs'))
        self.assertFalse(self.data.snapshot()['accepting_jobs'])
        self.data.set_state(state())
        self.data.jobs_received -= 2
        self.assertFalse(self.data.snapshot()['accepting_jobs'])
        self.data.set_jobs(jobs('arrived'))
        self.assertEqual(self.data.snapshot()['delivered'], 1)
        self.data.state_received -= 2
        self.assertFalse(self.data.snapshot()['coordinator_fresh'])


if __name__ == '__main__':
    unittest.main()
