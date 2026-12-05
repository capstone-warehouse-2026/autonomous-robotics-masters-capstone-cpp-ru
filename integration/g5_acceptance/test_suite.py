import unittest

from suite import FAMILIES, METHODS, ROOT, validate, validate_rows


class SuiteTest(unittest.TestCase):
    def setUp(self):
        self.rows = [dict(episode_id=f"test_{f}_{s}", family=f, method=m, fallbacks="0",
                          released="5", delivered="2", on_time="1", unfinished="3",
                          elapsed_sim_s="300", on_time_fraction="0.2", distance_per_job_m="10")
                     for f in FAMILIES for s in range(2000, 2020) for m in METHODS]

    def test_frozen_input_hashes_and_split(self):
        self.assertEqual(validate(ROOT)["test_episodes"], 100)

    def test_complete_comparison_including_unfinished_jobs(self):
        self.assertEqual(validate_rows(self.rows), 700)

    def test_missing_failed_run_is_not_accepted(self):
        with self.assertRaisesRegex(ValueError, "incomplete"):
            validate_rows(self.rows[:-1])

    def test_duplicate_cannot_replace_missing_episode(self):
        self.rows[-1] = self.rows[0]
        with self.assertRaisesRegex(ValueError, "duplicate"):
            validate_rows(self.rows)

    def test_learned_fallback_not_silently_counted_as_model(self):
        self.rows[1]["fallbacks"] = "1"
        with self.assertRaisesRegex(ValueError, "fallback"):
            validate_rows(self.rows)

    def test_wrong_on_time_denominator(self):
        self.rows[0]["on_time_fraction"] = "0.5"
        with self.assertRaisesRegex(ValueError, "denominator"):
            validate_rows(self.rows)

    def test_undefined_distance_is_not_zero(self):
        self.rows[0].update(delivered="0", on_time="0", unfinished="5", on_time_fraction="0",
                            distance_per_job_m="0")
        with self.assertRaisesRegex(ValueError, "NA"):
            validate_rows(self.rows)
        self.rows[0]["distance_per_job_m"] = "NA"
        self.assertEqual(validate_rows(self.rows), 700)

    def test_nonfinite_metric_rejected(self):
        self.rows[0]["elapsed_sim_s"] = "nan"
        with self.assertRaisesRegex(ValueError, "invalid metric"):
            validate_rows(self.rows)


if __name__ == "__main__":
    unittest.main()
