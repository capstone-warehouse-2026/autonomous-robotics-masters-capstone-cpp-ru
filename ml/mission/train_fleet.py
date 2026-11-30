"""Train three seeds; freeze using validation, then evaluate untouched test episodes."""
import argparse
import csv
import hashlib
import json
from pathlib import Path
import shutil
import subprocess

import numpy as np
from dqn import Network
from fleet_dqn import FEATURE_VERSION, FleetEnvironment, JointReplay, joint_action, matching, q_costs

FAMILIES = ('mixed', 'busy', 'urgent')


def evaluate(network, split, seeds):
    rows = []
    for family in FAMILIES:
        for seed in seeds:
            env = FleetEnvironment(split, seed, family)
            while not env.done:
                actions = matching(env.pickup) if network is None else joint_action(network, env.x, env.pickup)
                env.step(actions)
            rows.append({'family': family, 'seed': seed, **env.metrics()})
    return rows


def export(network, path, metadata):
    network.export(path, metadata)
    data = json.loads(path.read_text())
    data['feature_version'] = FEATURE_VERSION
    path.write_text(json.dumps(data, separators=(',', ':'), allow_nan=False) + '\n')


def train(seed, episodes, output, source_hashes):
    rng = np.random.default_rng(seed)
    network, target = Network(rng), Network(rng)
    target.copy_from(network)
    replay = JointReplay()
    rows, best, steps = [], -float('inf'), 0
    model_path = output / f'fleet_dqn_seed_{seed}.json'
    for episode in range(episodes):
        env = FleetEnvironment('train', int(rng.integers(1000)), FAMILIES[episode % 3])
        epsilon = max(0.05, 1 - episode / (episodes * 0.8))
        losses = []
        while not env.done:
            x, mask = env.x.copy(), env.pickup.copy()
            q = rng.normal(size=(3, 5)) if rng.random() < epsilon else network.predict(x)
            actions = matching(q_costs(mask, q))
            next_x, next_mask, reward, done, duration = env.step(actions)
            replay.append(x, actions, next_x, next_mask, reward, done, duration)
            if replay.size >= 128:
                losses.append(replay.train(network, target, rng))
            steps += 1
            if steps % 200 == 0:
                target.copy_from(network)
        row = {'episode': episode + 1, 'epsilon': epsilon, 'return': env.reward_sum,
               'loss': float(np.mean(losses)) if losses else 0, 'validation_return': ''}
        if (episode + 1) % 100 == 0 or episode + 1 == episodes:
            score = float(np.mean([r['return'] for r in evaluate(network, 'validation', range(1000, 1040))]))
            row['validation_return'] = score
            if score > best:
                best = score
                export(network, model_path, {'training_seed': seed, 'episode': episode + 1,
                    'validation_return': score, 'algorithm': 'shared_VDN_DQN_joint_masked_Hungarian',
                    'seconds_per_edge': 8, 'reward': '5*completed-.1*distance-.02*duration-.03*tardiness-10*unfinished',
                    'train_seeds': [0, 999], 'validation_seeds': [1000, 1039], 'test_seeds': [2000, 2079],
                    'training_source_sha256': source_hashes, 'scope': 'synthetic_three_robot_dispatch_surrogate'})
            print(f'seed={seed} episode={episode+1}/{episodes} validation={score:.3f} best={best:.3f}', flush=True)
        rows.append(row)
    with (output / f'training_{seed}.csv').open('w') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader(); writer.writerows(rows)
    return best, model_path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--episodes', type=int, default=600)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--release', type=Path)
    args = parser.parse_args()
    if args.episodes < 100 or args.output.exists():
        parser.error('use >=100 episodes and a fresh output directory')
    args.output.mkdir(parents=True)
    sources = [Path(__file__), Path(__file__).with_name('fleet_dqn.py'),
               Path(__file__).with_name('dqn.py'), Path(__file__).with_name('spec.py')]
    source_hashes = {p.name: hashlib.sha256(p.read_bytes()).hexdigest() for p in sources}
    models = [train(seed, args.episodes, args.output, source_hashes) for seed in (0, 1, 2)]
    score, selected = max(models, key=lambda item: item[0])
    model = args.output / 'fleet_dqn.json'
    shutil.copyfile(selected, model)
    model_hash = hashlib.sha256(model.read_bytes()).hexdigest()
    # Selection is finalized above. No test metric influences checkpoint/seed selection.
    policies = {'hungarian': None, **{p.stem: Network.load(p) for _, p in models}}
    report = {'scope': 'offline_surrogate_not_physics', 'selected_model': selected.name,
              'selected_sha256': model_hash, 'selection_validation_return': score,
              'training_source_sha256': source_hashes, 'episodes_per_seed': args.episodes,
              'git_commit': subprocess.check_output(['git', 'rev-parse', 'HEAD'], text=True).strip(),
              'test': {}}
    for name, network in policies.items():
        rows = evaluate(network, 'test', range(2000, 2080))
        with (args.output / f'test_{name}.csv').open('w') as stream:
            writer = csv.DictWriter(stream, fieldnames=list(rows[0])); writer.writeheader(); writer.writerows(rows)
        report['test'][name] = {key: float(np.mean([r[key] for r in rows])) for key in rows[0]
                               if key not in ('family', 'seed')}
    (args.output / 'evaluation.json').write_text(json.dumps(report, indent=2) + '\n')
    network = Network.load(model)
    golden = []
    for seed in range(1000, 1008):
        env = FleetEnvironment('validation', seed)
        for _ in range(2):
            q = network.predict(env.x)
            actions = joint_action(network, env.x, env.pickup)
            golden.append({'observations': env.x.tolist(), 'q_values': q.tolist(),
                           'pickup': env.pickup.tolist(), 'actions': actions.tolist()})
            env.step(actions)
    (args.output / 'fleet_golden.json').write_text(json.dumps({'model_sha256': model_hash, 'cases': golden}) + '\n')
    if args.release:
        args.release.mkdir(parents=True, exist_ok=True)
        for path in [model, args.output / 'fleet_golden.json', args.output / 'evaluation.json']:
            shutil.copyfile(path, args.release / path.name)
        (args.release / 'SHA256SUMS').write_text(''.join(
            f'{hashlib.sha256((args.release / p).read_bytes()).hexdigest()}  {p}\n'
            for p in ('fleet_dqn.json', 'fleet_golden.json', 'evaluation.json')))
    print(json.dumps({'selected': selected.name, 'sha256': model_hash, 'test': report['test']}, indent=2))


if __name__ == '__main__':
    main()
