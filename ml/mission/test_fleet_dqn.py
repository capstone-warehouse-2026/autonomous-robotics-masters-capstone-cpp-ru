import itertools
import unittest
import numpy as np
from dqn import Network
from fleet_dqn import FleetEnvironment, JointReplay, matching, q_costs


class FleetDqnTest(unittest.TestCase):
    def test_matching_against_exhaustive_oracle_with_masks_and_wait(self):
        rng = np.random.default_rng(37)
        for count in range(1, 5):
            for _ in range(40):
                mask = rng.integers(-3, 8, size=(3, count))
                q = rng.normal(size=(3, 5)).astype(np.float32)
                costs = q_costs(mask, q)
                action = matching(costs)
                feasible = []
                for choices in itertools.product([*range(count), 4], repeat=3):
                    pairs = [(r, j) for r, j in enumerate(choices) if j != 4]
                    if len({j for _, j in pairs}) != len(pairs) or any(costs[r, j] < 0 for r, j in pairs):
                        continue
                    feasible.append((-len(pairs), sum(costs[r, j] for r, j in pairs)))
                pairs = [(r, j) for r, j in enumerate(action) if j != 4]
                self.assertEqual((-len(pairs), sum(costs[r, j] for r, j in pairs)), min(feasible))

    def test_future_arrivals_are_invisible_and_requested_robots_are_masked(self):
        env = FleetEnvironment('train', 27)
        self.assertTrue(all(j['release_time'] <= env.now for j in env.candidates))
        for j, job in enumerate(env.candidates):
            for r in range(3):
                self.assertEqual(env.pickup[r, j] >= 0, job['requested_robot'] in [-1, r])
        future = next(j for j in env.jobs if j['release_time'] > env.now)
        before = env.x.copy()
        future['due_time'] += 10000
        env.observe()
        np.testing.assert_array_equal(before, env.x)

    def test_splits_enforced_and_episode_completes_with_unique_ownership(self):
        with self.assertRaises(ValueError):
            FleetEnvironment('train', 2000)
        env = FleetEnvironment('validation', 1003)
        while not env.done:
            env.step(matching(env.pickup))
        self.assertEqual(env.completed + env.metrics()['unfinished'], len(env.jobs))

    def test_joint_replay_updates_finite_network_and_rejects_nan(self):
        rng = np.random.default_rng(3)
        network, target, replay = Network(rng), Network(rng), JointReplay(32)
        target.copy_from(network)
        env = FleetEnvironment('train', 9)
        while not env.done:
            x = env.x.copy()
            action = matching(env.pickup)
            next_x, mask, reward, done, duration = env.step(action)
            replay.append(x, action, next_x, mask, reward, done, duration)
        self.assertTrue(np.isfinite(replay.train(network, target, rng, 8)))
        with self.assertRaises(ValueError):
            q_costs(np.zeros((3, 4)), np.full((3, 5), np.nan))


if __name__ == '__main__':
    unittest.main()
