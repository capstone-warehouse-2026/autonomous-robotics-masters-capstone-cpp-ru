"""Series runner budget: simulation time, with real time only for startup and stalls."""

from pathlib import Path
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))

import run_s1_series as series  # noqa: E402

HEADER = "sim_time,world_x,world_y,distance_m,collision_count\n"


class LatestSimTime(unittest.TestCase):
    def write(self, text):
        directory = Path(tempfile.mkdtemp())
        (directory / "physical.csv").write_text(text, encoding="utf-8")
        return directory

    def test_missing_file_and_header_only(self):
        self.assertIsNone(series.latest_sim_time(Path(tempfile.mkdtemp())))
        self.assertIsNone(series.latest_sim_time(self.write(HEADER)))

    def test_partial_last_line_is_skipped(self):
        directory = self.write(HEADER + "12.5,1,2,0.3,0\n12.52,1,2,0.31,0\n12.54,1,")
        self.assertEqual(series.latest_sim_time(directory), 12.52)

    def test_long_file_reads_only_the_tail(self):
        rows = "".join(f"{i / 100:.2f},0,0,0,0\n" for i in range(20000))
        self.assertEqual(series.latest_sim_time(self.write(HEADER + rows)), 199.99)


class Watch(unittest.TestCase):
    def test_slow_simulation_is_not_abandoned_by_real_time(self):
        watch = series.EpisodeWatch(0.0)
        # RTF 0.1: 300 s of simulation take 3000 s of real time.
        for wall in range(0, 3001, 10):
            self.assertIsNone(watch.check(float(wall), wall / 10, 300.0), wall)

    def test_startup_budget(self):
        watch = series.EpisodeWatch(0.0)
        self.assertIsNone(watch.check(series.STARTUP_WALL_S - 1, None, None))
        result = watch.check(series.STARTUP_WALL_S + 1, None, None)
        self.assertEqual(result["terminal"], "wall_timeout")

    def test_frozen_simulation(self):
        watch = series.EpisodeWatch(0.0)
        self.assertIsNone(watch.check(10.0, 5.0, 300.0))
        self.assertIsNone(watch.check(10.0 + series.STALL_WALL_S, 5.0, 300.0))
        result = watch.check(11.0 + series.STALL_WALL_S, 5.0, 300.0)
        self.assertEqual(result["terminal"], "wall_timeout")
        self.assertIn("stalled at 5.0", result["reason"])

    def test_no_terminal_event_after_horizon(self):
        watch = series.EpisodeWatch(0.0)
        limit = 300.0 + series.HORIZON_MARGIN_SIM_S
        self.assertIsNone(watch.check(1.0, limit, 300.0))
        self.assertEqual(watch.check(2.0, limit + 0.1, 300.0)["terminal"], "sim_timeout")


if __name__ == "__main__":
    unittest.main()
