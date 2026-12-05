"""Three-agent shared DQN with value decomposition and joint masked matching.

Development training surrogate, NOT a Webots physics benchmark. C++ implements
the identical features and quantized assignment objective (g5-fleet-v1).
"""
import itertools
import numpy as np
from scipy.optimize import linear_sum_assignment

FEATURE_VERSION = 'g5-fleet-v1'
SECONDS_PER_EDGE = 8.0


def observations(jobs, pickup, delivery, positions, now):
    pickup = np.asarray(pickup)
    if not 1 <= len(pickup) <= 3 or len(jobs) > 4 or pickup.shape != (len(positions), len(jobs)):
        raise ValueError('unsupported fleet dimensions')
    result = np.zeros((len(pickup), 32), dtype=np.float32)
    for r, position in enumerate(positions):
        for j, job in enumerate(jobs):
            if job['release_time'] > now or delivery[j] < 0:
                raise ValueError('future/unreachable candidate')
            approach, trip = max(0, pickup[r, j]) * 8.0, delivery[j] * 8.0
            others = [pickup[k, j] * 8.0 for k in range(len(pickup)) if k != r and pickup[k, j] >= 0]
            result[r, j*7:j*7+7] = [approach / 120, trip / 120,
                (job['due_time'] - now - approach - trip - job['service_time']) / 300,
                (now - job['release_time']) / 300, min(others, default=0) / 120,
                float(pickup[r, j] >= 0), 1]
        result[r, 28:] = [position[0] / 20, position[1] / 20, len(pickup) / 3, now / 300]
    if not np.isfinite(result).all():
        raise ValueError('nonfinite fleet features')
    return result


def q_costs(pickup, q):
    pickup, q = np.asarray(pickup), np.asarray(q, dtype=np.float32)
    if q.shape != (len(pickup), 5) or not np.isfinite(q).all():
        raise ValueError('invalid fleet Q values')
    valid = pickup >= 0
    advantage = q[:, :pickup.shape[1]].astype(np.float64) - q[:, 4, None].astype(np.float64)
    costs = np.full(pickup.shape, -1, dtype=np.int64)
    if valid.any():
        scaled = (advantage[valid].max() - advantage[valid]) * 1000
        if (scaled > 100000000).any():
            raise ValueError('fleet Q cost out of range')
        costs[valid] = np.floor(scaled + 0.5).astype(np.int64)
    return costs


def matching(costs):
    """Same maximum-cardinality, then minimum-cost objective as C++ Hungarian."""
    costs = np.asarray(costs, dtype=np.int64)
    rows, columns = costs.shape
    idle = min(rows, columns) * max(0, int(costs.max(initial=0))) + 1
    augmented = np.full((rows, columns + rows), idle, dtype=np.int64)
    augmented[:, :columns] = np.where(costs >= 0, costs, (rows + 1) * idle)
    robots, jobs = linear_sum_assignment(augmented)
    actions = np.full(rows, 4, dtype=np.int64)
    for r, j in zip(robots, jobs):
        if j < columns:
            assert costs[r, j] >= 0
            actions[r] = j
    return actions


def joint_action(network, x, pickup):
    return matching(q_costs(pickup, network.predict(x)))


class FleetEnvironment:
    """Synchronous pickup/dropoff batches, station capacity and online arrivals.

    Train/validation/test have disjoint episode seeds and generated geometry.
    Distances are obstacle-free lattice Manhattan distances; no GT or Webots
    test trajectories enter training. Runtime uses actual map shortest paths.
    """
    def __init__(self, split, seed, family='mixed'):
        ranges = {'train': (0, 1000), 'validation': (1000, 1040), 'test': (2000, 2080)}
        if not ranges[split][0] <= seed < ranges[split][1]:
            raise ValueError('seed outside split')
        rng = np.random.default_rng(seed)
        span = rng.integers(3, 8, size=2)
        shift = rng.integers(-2, 3, size=2)
        self.stations = np.array([[-span[0], 0], [span[0], 0], [0, -span[1]], [0, span[1]]]) + shift
        self.positions = self.stations[rng.choice(4, 3, replace=False)].copy()
        self.now, self.done, self.reward_sum = 0.0, False, 0.0
        self.distance, self.tardiness, self.on_time, self.completed = 0, 0, 0, 0
        self.jobs = []
        count = 20 if family == 'busy' else 12
        for i in range(count):
            pickup, dropoff = rng.choice(4, 2, replace=False)
            navigate = rng.random() < 0.2
            if navigate:
                pickup = dropoff
            release = 0 if i < 4 else int(rng.integers(10, 200))
            deadline = int(rng.integers(40, 180) if family == 'urgent' else rng.integers(120, 450))
            self.jobs.append({'id': f'job_{i:03}', 'pickup': int(pickup), 'dropoff': int(dropoff),
                'release_time': release, 'due_time': release + deadline,
                'service_time': 0 if navigate else 2,
                'requested_robot': int(rng.integers(3)) if rng.random() < 0.15 else -1,
                'completed': False})
        self.observe()

    def observe(self):
        pending = [j for j in self.jobs if not j['completed']]
        if pending and not any(j['release_time'] <= self.now for j in pending):
            self.now = min(j['release_time'] for j in pending)
        picks, drops, requested = set(), set(), set()
        self.candidates = []
        for job in sorted(pending, key=lambda j: (j['release_time'], j['id'])):
            owner = job['requested_robot']
            if job['release_time'] > self.now or job['pickup'] in picks or job['dropoff'] in drops:
                continue
            if owner >= 0 and owner in requested:
                continue
            picks.add(job['pickup']); drops.add(job['dropoff']); requested.add(owner)
            self.candidates.append(job)
            if len(self.candidates) == 4:
                break
        self.pickup = np.full((3, 4), -1, dtype=np.int64)
        delivery = []
        for j, job in enumerate(self.candidates):
            p, d = self.stations[job['pickup']], self.stations[job['dropoff']]
            delivery.append(int(np.abs(p - d).sum()))
            for r in range(3):
                if job['requested_robot'] in [-1, r]:
                    self.pickup[r, j] = np.abs(self.positions[r] - p).sum()
        self.delivery = delivery
        self.x = observations(self.candidates, self.pickup[:, :len(self.candidates)], delivery,
                              self.positions, self.now)
        return self.x.copy(), self.pickup.copy()

    def step(self, actions):
        pairs = [(r, int(j)) for r, j in enumerate(actions) if j != 4]
        if not pairs or len({j for _, j in pairs}) != len(pairs):
            raise ValueError('empty or duplicate assignment')
        if any(self.pickup[r, j] < 0 for r, j in pairs):
            raise ValueError('forbidden assignment')
        duration = (max(self.pickup[r, j] for r, j in pairs) +
                    max(self.delivery[j] for _, j in pairs)) * 8.0
        duration += max(self.candidates[j]['service_time'] for _, j in pairs)
        duration = max(1.0, duration)
        distance, tardiness = 0, 0
        for r, j in pairs:
            job = self.candidates[j]
            distance += self.pickup[r, j] + self.delivery[j]
            late = max(0.0, self.now + duration - job['due_time'])
            tardiness += late
            self.on_time += late == 0
            self.positions[r] = self.stations[job['dropoff']]
            job['completed'] = True
        self.now += duration
        self.completed += len(pairs); self.distance += distance; self.tardiness += tardiness
        reward = 5 * len(pairs) - 0.1 * distance - 0.02 * duration - 0.03 * tardiness
        self.done = self.completed == len(self.jobs) or self.now >= 1200
        if self.done:
            reward -= 10 * (len(self.jobs) - self.completed)
        self.reward_sum += reward
        x, mask = self.observe()
        return x, mask, reward, self.done, duration

    def metrics(self):
        return {'return': self.reward_sum, 'completed': self.completed, 'total': len(self.jobs),
                'unfinished': len(self.jobs) - self.completed, 'on_time': int(self.on_time),
                'tardiness': self.tardiness, 'distance': int(self.distance), 'makespan': self.now,
                'throughput_per_hour': self.completed * 3600 / max(1, self.now)}


class JointReplay:
    def __init__(self, capacity=12000):
        self.x = np.zeros((capacity, 3, 32), dtype=np.float32)
        self.next_x = np.zeros_like(self.x)
        self.next_mask = np.zeros((capacity, 3, 4), dtype=np.int64)
        self.actions = np.zeros((capacity, 3), dtype=np.int64)
        self.reward = np.zeros(capacity, dtype=np.float32)
        self.discount = np.zeros(capacity, dtype=np.float32)
        self.size, self.cursor, self.capacity = 0, 0, capacity

    def append(self, x, actions, next_x, next_mask, reward, done, duration):
        i = self.cursor
        self.x[i], self.actions[i], self.next_x[i], self.next_mask[i] = x, actions, next_x, next_mask
        self.reward[i], self.discount[i] = reward, 0 if done else 0.995 ** duration
        self.cursor = (i + 1) % self.capacity
        self.size = min(self.capacity, self.size + 1)

    def train(self, network, target, rng, batch=64):
        indices = rng.integers(0, self.size, batch)
        x, next_x, actions = self.x[indices], self.next_x[indices], self.actions[indices]
        next_q = target.predict(next_x)
        next_actions = np.array([matching(q_costs(m, q)) for m, q in zip(self.next_mask[indices], next_q)])
        next_total = np.take_along_axis(next_q, next_actions[..., None], axis=2).sum(axis=(1, 2))
        chosen_q = np.take_along_axis(network.predict(x), actions[..., None], axis=2)[..., 0]
        # VDN Bellman error for Q_total = sum_r Q_shared(x_r, a_r).
        error = self.reward[indices] + self.discount[indices] * next_total - chosen_q.sum(axis=1)
        targets = chosen_q + error[:, None]
        return network.update(x.reshape(-1, 32), actions.ravel(), targets.ravel(), learning_rate=0.0005)
