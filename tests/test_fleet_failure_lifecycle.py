"""Fault handling must preserve feedback until stopping, never hide failed audits."""
import contextlib
import io
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from run_fleet_system import FleetRun


class FailureLifecycleTest(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.run = FleetRun.__new__(FleetRun)
        self.run.output = Path(self.temp.name)
        (self.run.output / 'runtime').mkdir()
        self.run.args = SimpleNamespace(interactive=True, dashboard=True, dashboard_exit_on_complete=False)
        self.run.processes = [(name, Mock(poll=Mock(return_value=None)), True) for name in ['webots', 'dashboard']]
        self.run.check_stack = Mock()

    def test_never_holds_without_confirmed_stop_or_in_automatic_mode(self):
        report = self.run.output / 'runtime/fleet_episode.yaml'
        for content in ['physical_stop_confirmed_by_odometry: false', 'physical_stop_confirmed_by_odometry: true']:
            report.write_text(content)
            self.run.args.dashboard_exit_on_complete = 'true' in content
            self.run.hold_failed_dashboard()
        self.run.check_stack.assert_not_called()

    def test_confirmed_fault_keeps_gui_alive_without_reclassifying_success(self):
        (self.run.output / 'runtime/fleet_episode.yaml').write_text('physical_stop_confirmed_by_odometry: true')
        output = io.StringIO()
        with contextlib.redirect_stdout(output), patch('run_fleet_system.time.sleep', side_effect=KeyboardInterrupt):
            with self.assertRaises(KeyboardInterrupt):
                self.run.hold_failed_dashboard()
        self.assertIn('FAILED', output.getvalue())
        self.run.check_stack.assert_called_once()
        for _, process, _ in self.run.processes:
            process.terminate.assert_not_called()

    def test_failed_audit_requests_cancel_and_waits_without_killing_feedback(self):
        coordinator = Mock(poll=Mock(side_effect=[None, None, 0]))
        self.run.capture_failure_processes = Mock()
        self.run.start = Mock(return_value=Mock(poll=Mock(return_value=0)))
        with patch('run_fleet_system.time.sleep'):
            self.run.stop_after_failed_audit(coordinator)
        self.assertIn('/fleet/cancel', self.run.start.call_args.args[1])
        for _, process, _ in self.run.processes:
            process.terminate.assert_not_called()
