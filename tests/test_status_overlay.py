"""Status overlay text over the Webots view (simulation/controllers/status_overlay)."""

from pathlib import Path
import sys
from types import SimpleNamespace
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "simulation/controllers/status_overlay"))
sys.path.insert(0, str(ROOT / "scripts"))

import overlay_text as overlay  # noqa: E402
from overlay_world import add_overlay  # noqa: E402


def status(name, message="ok", level=b"\x00", **values):
    return SimpleNamespace(name=name, message=message, level=level,
                           values=[SimpleNamespace(key=k, value=str(v)) for k, v in values.items()])


def full_board(methods=("classical",) * 5, wall=100.0):
    board = overlay.Board()
    g1, g2, g3, g4, g5 = methods
    board.diagnostics([
        status("g1_localization", method=g1),
        status("perception", method=g2, frames=523, dropped_frames=3, processing_ms=12.4, fallbacks=0),
        status("planning", method=g3, requests=7, last_path_length_m=12.43, path_blocked_events=1,
               learned_fallbacks=0),
        status("capstone_control/control_node", "OK", method=g4, out_v=0.4234, out_w=-0.1, reason="OK"),
        status("capstone_safety/safety_monitor", "OK", reason="OK"),
    ], wall)
    board.diagnostics([status("capstone_mission/mission", "running", method=g5, job_id="job_3",
                              delivered=2, released=3, distance_to_goal=3.14,
                              episode_id="s3-test_0-01-0")], wall)
    covariance = [0.0] * 36
    covariance[0] = covariance[7] = 0.0064
    for i in range(11):
        board.pose(50.0 + i * 0.1, covariance, wall)
    return board


class Configuration(unittest.TestCase):
    def test_readme_table(self):
        self.assertEqual(overlay.configuration("AAAAA"), "C0")
        for i in range(5):
            letters = ["A"] * 5
            letters[i] = "B"
            self.assertEqual(overlay.configuration(letters), f"C{i + 1}")
        self.assertEqual(overlay.configuration("BBBBB"), "C6")
        self.assertEqual(overlay.configuration("BBAAA"), "смешанная")
        self.assertEqual(overlay.configuration("A?AAA"), "C?")

    def test_method_letter(self):
        self.assertEqual(overlay.method_letter("classical"), "A")
        self.assertEqual(overlay.method_letter("learned"), "B")
        self.assertEqual(overlay.method_letter(""), "?")


class Lines(unittest.TestCase):
    def test_all_groups_report(self):
        rows = overlay.lines(full_board(), 101.0, 123.4)
        self.assertEqual(len(rows), 6)
        header, g1, g2, g3, g4, g5 = (text for text, _ in rows)
        self.assertEqual(header, "s3-test_0-01-0 · C0 · время сима 123 с")
        self.assertIn("[A] поза 10 Гц", g1)
        self.assertIn("σ 0.08 м", g1)
        self.assertIn("кадров 523, отброшено 3, 12 мс", g2)
        self.assertIn("путь 12.4 м, запросов 7, перекрытий 1", g3)
        self.assertIn("v 0.42 м/с", g4)
        self.assertIn("safety: OK", g4)
        self.assertIn("running: заявка job_3, доставлено 2 из 3 выданных, до цели 3.1 м", g5)
        colours = [colour for _, colour in rows[1:]]
        self.assertEqual(colours, [colour for _, _, colour in overlay.GROUPS])

    def test_learned_component_gives_its_configuration(self):
        rows = overlay.lines(full_board(("classical", "classical", "learned", "classical", "classical")),
                             101.0, 0.0)
        self.assertIn("· C3 ·", rows[0][0])
        self.assertIn("G3 Планирование [B]", rows[3][0])

    def test_silent_group_turns_red(self):
        board = full_board(wall=100.0)
        board.diagnostics([status("planning", method="classical")], 104.0)
        rows = overlay.lines(board, 104.5, 0.0)
        self.assertIn("нет данных 4 с", rows[2][0])
        self.assertEqual(rows[2][1], overlay.SILENT)
        self.assertNotEqual(rows[3][1], overlay.SILENT)

    def test_error_level_turns_red_with_message(self):
        board = full_board()
        board.diagnostics([status("planning", "learned cost model unavailable: classical fallback",
                                  level=b"\x02", method="learned")], 100.0)
        text, colour = overlay.lines(board, 100.5, 0.0)[3]
        self.assertIn("learned cost model unavailable", text)
        self.assertEqual(colour, overlay.SILENT)

    def test_before_any_data(self):
        rows = overlay.lines(overlay.Board(), 0.0, 0.0)
        self.assertEqual(rows[0][0], "— · C? · время сима 0 с")
        self.assertTrue(all(text.endswith("ожидание данных") for text, _ in rows[1:]))

    def test_missing_values_do_not_break_lines(self):
        board = overlay.Board()
        board.diagnostics([status("perception", method="classical", frames="nan")], 1.0)
        self.assertIn("кадров —", overlay.lines(board, 1.5, 0.0)[2][0])

    def test_g1_method_survives_reports_without_it(self):
        board = full_board(("learned",) * 5)
        board.diagnostics([SimpleNamespace(name="g1_localization", message="ok", level=0, values=[])], 100.0)
        self.assertIn("G1 Локализация  [B]", overlay.lines(board, 100.5, 0.0)[1][0])


class World(unittest.TestCase):
    def test_adds_one_supervisor(self):
        world = "WorldInfo {\n}\nTiagoBase {\n}\n"
        once = add_overlay(world)
        self.assertEqual(once.count('name "status_overlay"'), 1)
        self.assertIn("supervisor TRUE", once)
        self.assertEqual(add_overlay(once), once)


if __name__ == "__main__":
    unittest.main()
