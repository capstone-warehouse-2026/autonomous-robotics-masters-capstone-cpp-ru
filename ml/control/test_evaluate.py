"""evaluate.py metrics and the shield in the environment loop."""

import numpy as np

import env as E
import evaluate as V
import shield as sh


class Constant:
    """A policy that always asks for the same action (SB3-like predict)."""

    def __init__(self, a0, a1=0.0):
        self.action = np.array([a0, a1], dtype=np.float32)

    def predict(self, obs, deterministic=True):
        return self.action, None


def straight_scene(obstacle_x=None):
    """A straight 4 m path along x; optionally a wall of points across it at obstacle_x (a stopped obstacle the
    planner did not know about)."""
    xs = np.arange(0.0, 4.0 + 1e-9, 0.05)
    path = np.column_stack([xs, np.zeros_like(xs), np.zeros_like(xs)])
    wall = np.zeros((0, 2))
    if obstacle_x is not None:
        wall = np.array([[obstacle_x, 0.05 * i] for i in range(-10, 11)])
    return E.Scenario(path=path, obstacles=wall, start=(0.0, 0.0, 0.0))


def run(environment, policy, scenario):
    obs, _ = environment.reset(options={"scenario": scenario, "randomize": False})
    while True:
        obs, _, terminated, truncated, info = environment.step(policy.predict(obs)[0])
        if terminated or truncated:
            return info


def test_full_speed_into_a_wall_collides_without_the_shield_and_not_with_it():
    scene = straight_scene(obstacle_x=2.0)
    bare = run(E.WarehouseEnv("val", domain_randomization=False), Constant(1.0), scene)
    shielded = run(E.WarehouseEnv("train", domain_randomization=False, shield=sh.ShieldParams()),
                   Constant(1.0), scene)
    assert bare["collision"] and not bare["success"]
    assert not shielded["collision"] and shielded["interventions"] > 0
    assert shielded["clearance"] >= 0.25


def test_shield_is_silent_on_a_free_path():
    environment = E.WarehouseEnv("train", domain_randomization=False, shield=sh.ShieldParams())
    info = run(environment, Constant(0.0), straight_scene())  # a0 = 0: v = 0.25 m/s, no obstacle anywhere
    assert info["interventions"] == 0


def test_cross_track_p95_is_a_tail_of_the_absolute_value():
    # A robot that drifts to one side: with the signed value the 95th percentile can fall below the RMSE or
    # become negative; of |cross-track| it can not be smaller than the RMSE of a one-sided drift.
    environment = E.WarehouseEnv("val", domain_randomization=False)
    row = V.run_episode(Constant(0.2, -0.3), environment, 1000)
    assert row["cross_track_p95"] >= 0.0
    assert row["cross_track_p95"] >= 0.5 * row["cross_track_rmse"]


def test_conditions_are_applied_and_recorded():
    environment = E.WarehouseEnv("val", domain_randomization=False)
    row = V.run_episode(Constant(0.0), environment, 1000, mismatch=0.8, delay=3, odom_noise=0.05)
    assert (row["gain_v"], row["gain_w"], row["delay_steps"], row["odom_noise"]) == (0.8, 0.8, 3, 0.05)
    assert len(environment.pending) == 3


def test_row_has_every_field_and_one_terminal_reason():
    environment = E.WarehouseEnv("val", domain_randomization=False)
    row = V.run_episode(Constant(0.0), environment, 1000)
    row.update(model="m", train_seed=0, ablation=0, split="train", scene_seed=1000)
    assert set(row) == set(V.FIELDS)
    assert row["terminal"] in {"success", "collision", "lost", "timeout"}
    assert row["success"] + row["collision"] + row["lost"] + row["timeout"] == 1
    assert row["constraint_violations"] == 0


def test_hard_split_is_a_different_generator_and_old_splits_are_untouched():
    rng = lambda s: np.random.default_rng(s)  # noqa: E731
    easy = [len(E.generate_scenario(rng(s)).path) for s in E.SPLITS["test"]]
    hard = [len(E.generate_scenario(rng(s), hard=True).path) for s in E.SPLITS["hard"]]
    assert np.mean(hard) > 1.5 * np.mean(easy)  # longer paths
    two = sum(len(E.generate_scenario(rng(s), hard=True).dynamic_positions) == 2 for s in E.SPLITS["hard"])
    assert two > 0  # up to two dynamic obstacles
    assert max(len(E.generate_scenario(rng(s)).dynamic_positions) for s in E.SPLITS["test"]) <= 1
    assert not set(E.SPLITS["hard"]) & set(E.SPLITS["ood"])
