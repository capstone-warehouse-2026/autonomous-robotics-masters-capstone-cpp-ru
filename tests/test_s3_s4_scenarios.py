"""Checks of the fixed S3/S4 test episodes (python3 -m unittest discover -s tests -p 'test_s3_s4*')."""

import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
SCENARIOS = ROOT / "ros2_ws/src/capstone_bringup/scenarios"
sys.path.insert(0, str(ROOT / "scripts"))

import prepare_s3_s4  # noqa: E402
from s1_s2_report import degradation_vs_s1, encounters, render  # noqa: E402
from s3_world import add_blockage  # noqa: E402


def episodes(family):
    catalog = json.loads((SCENARIOS / family / "catalog.json").read_text())
    return {layout: [json.loads((ROOT / row["path"]).read_text()) for row in rows]
            for layout, rows in catalog.items()}


class Reproducible(unittest.TestCase):
    def test_committed_files_match_generator(self):
        result = subprocess.run([sys.executable, str(ROOT / "scripts/prepare_s3_s4.py"), "--check"],
                                capture_output=True, text=True, check=False)
        self.assertEqual(result.returncode, 0, result.stderr)


class S3(unittest.TestCase):
    def test_twenty_episodes_on_two_layouts(self):
        family = episodes("s3")
        self.assertEqual(sorted(family), ["original", "test_0"])
        self.assertTrue(all(len(rows) == 10 for rows in family.values()))

    def test_first_delivery_crosses_the_closed_passage_after_departure(self):
        for layout, rows in episodes("s3").items():
            (x0, x1), _ = prepare_s3_s4.barrier_box(layout)
            for episode in rows:
                self.assertNotIn("crossing", episode)  # no moving objects in S3
                stations = {s["id"]: s["x"] for s in episode["stations"]}
                first = episode["jobs"][0]
                self.assertEqual(stations[first["pickup"]], 0.0)
                self.assertGreater(stations[first["dropoff"]], x1)
                self.assertGreater(episode["blockage"]["close_sim_s"], first["pickup_service"])
                self.assertEqual(episode["blockage"]["center_map_xy"], prepare_s3_s4.S3[layout]["center_map_xy"])
                self.assertTrue(all(x < x0 or x > x1 for x in stations.values()))

    def test_detour_exists_for_every_station_pair(self):
        verification = json.loads((SCENARIOS / "s3/verification.json").read_text())
        for layout in ("original", "test_0"):
            routes = verification[layout]["routes"]
            self.assertEqual(len(routes), 12)
            self.assertTrue(any(r["open_route_crosses_barrier"] for r in routes))
            for route in routes:
                self.assertGreaterEqual(route["closed_m"], route["open_m"])
            self.assertGreaterEqual(verification[layout]["worst_case_gap_at_closure_m"], 1.0)

    def test_world_gets_one_hidden_barrier(self):
        episode = episodes("s3")["test_0"][0]
        world = "WorldInfo {\n}\nTiagoBase {\n  name \"tiago_base\"\n}\n"
        text = add_blockage(world, episode, [-7.3, 1.2, 0.0])
        self.assertEqual(text.count("DEF S3_TIAGO TiagoBase"), 1)
        self.assertEqual(text.count('name "s3_blockage"'), 1)
        self.assertIn(" -3.0\n", text)  # waits below the floor until closure
        with self.assertRaises(ValueError):
            add_blockage(world + world, episode, [-7.3, 1.2, 0.0])


class S4(unittest.TestCase):
    def test_five_of_each_disturbance_per_layout_and_balanced_signs(self):
        signs = []
        for layout, rows in episodes("s4").items():
            kinds = [episode["disturbance"]["type"] for episode in rows]
            self.assertEqual(kinds, ["motion"] * 5 + ["depth"] * 5, layout)
            signs += [episode["disturbance"]["sign"] for episode in rows[:5]]
        self.assertEqual(sorted(signs), [-1] * 5 + [1] * 5)

    def test_each_episode_is_its_s1_twin_plus_one_disturbance(self):
        for rows in episodes("s4").values():
            for episode in rows:
                twin = json.loads((SCENARIOS / "s1" / f"{episode['paired_s1_episode']}.json").read_text())
                for key in ("seed", "stations", "jobs", "initial_station", "horizon", "layout_id"):
                    self.assertEqual(episode[key], twin[key], (episode["episode_id"], key))
                window = (episode["disturbance"]["start_sim_s"], episode["disturbance"]["end_sim_s"])
                self.assertEqual(window, tuple(prepare_s3_s4.S4_WINDOW_S))
                if episode["disturbance"]["type"] == "motion":
                    ratios = (episode["disturbance"]["left_ratio"], episode["disturbance"]["right_ratio"])
                    self.assertTrue(all(0.5 <= r <= 1.5 for r in ratios))
                    self.assertAlmostEqual(max(abs(r - 1) for r in ratios), prepare_s3_s4.S4_MOTION_DEVIATION)


class Report(unittest.TestCase):
    def test_s4_is_compared_with_its_s1_twin(self):
        run = {"terminal": "episode_completed", "delivered": 6, "collision_count": 0,
               "on_time": 6, "released": 6, "distance_m": 10.0}
        runs = {("s1-original-01", "C0"): run,
                ("s4-original-01", "C0"): dict(run, delivered=5, on_time=5, disturbance="motion")}
        spec = {"runs": [list(key) for key in runs], "dirty": False}
        lines = degradation_vs_s1(spec, runs)
        row = next(line for line in lines if line.startswith("| C0 | движение"))
        self.assertIn("| 1/1 | 0/1 |", row)
        self.assertIn("-100.0 п.п.", row)
        with tempfile.TemporaryDirectory() as directory:
            directory = Path(directory)
            (directory / "series.json").write_text(json.dumps(spec))
            for (episode, profile), outcome in runs.items():
                (directory / f"{episode}-{profile}.json").write_text(json.dumps(outcome))
            render(directory, directory / "report.md")
            text = (directory / "report.md").read_text()
            self.assertIn("## S4", text)
            self.assertIn("Падение качества S4 относительно S1", text)

    def test_s2_encounters_are_counted(self):
        runs = {("s2-original-01", "C4"): {"min_robot_obstacle_distance_m": 0.9},
                ("s2-original-02", "C4"): {"min_robot_obstacle_distance_m": 4.2}}
        lines = encounters({"runs": [list(key) for key in runs]}, runs)
        self.assertIn("| C4 | 2 | 1/2 | 0.90 |", "\n".join(lines))


if __name__ == "__main__":
    unittest.main()
