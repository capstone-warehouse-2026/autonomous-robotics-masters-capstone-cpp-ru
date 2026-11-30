#!/usr/bin/env python3
"""Animate measured Webots trajectories, with the coordinated plan as a reference."""
import argparse
import csv
from pathlib import Path

from matplotlib import animation, pyplot as plt
from matplotlib.patches import Circle
import numpy as np
from plot_fleet_results import COLORS, load_map, load_paths
import yaml


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    audit = yaml.safe_load((args.run / 'physical/audit.yaml').read_text())
    if not audit['success']:
        raise ValueError('Animation requires a successful physical audit')
    robots = audit['robots']
    samples = {name: [] for name in robots}
    with (args.run / 'physical/trajectory.csv').open() as stream:
        for row in csv.DictReader(stream):
            if row['source'] == 'ground_truth':
                samples[row['robot_id']].append(
                    [float(row[key]) for key in ['sim_time', 'x', 'y']])
    trajectories = {name: np.asarray(rows) for name, rows in samples.items()}
    if any(len(rows) < 2 for rows in trajectories.values()):
        raise ValueError('Missing physical trajectory')
    selected = max(audit['plans'], key=lambda plan: plan['initial_conflicts'])
    paths = load_paths(args.run)[str(selected['plan_id'])]['resolved']
    metadata = yaml.safe_load((args.run / 'runtime/plans' /
                               f'plan_{selected["plan_id"]}.yaml').read_text())
    pixels, extent = load_map(args.run / 'inputs/warehouse-map.yaml')
    figure, axis = plt.subplots(figsize=(8, 6), layout='constrained')
    axis.imshow(pixels, cmap='gray', vmin=0, vmax=255, extent=extent, origin='upper')
    all_xy = np.concatenate([rows[:, 1:] for rows in trajectories.values()])
    axis.set_xlim(all_xy[:, 0].min() - 1.2, all_xy[:, 0].max() + 1.2)
    axis.set_ylim(all_xy[:, 1].min() - 1.2, all_xy[:, 1].max() + 1.2)
    axis.set_aspect('equal')
    axis.set_xlabel('World x, m')
    axis.set_ylabel('World y, m')
    traces, bodies = {}, {}
    for index, name in enumerate(robots):
        color = COLORS[index]
        px, py = zip(*paths[name])
        axis.plot(px, py, '--', color=color, alpha=0.35, linewidth=1)
        axis.scatter(px[-1], py[-1], marker='X', s=70, color=color)
        traces[name], = axis.plot([], [], color=color, linewidth=2, label=name)
        bodies[name] = Circle((0, 0), radius=0.28, color=color, zorder=5)
        axis.add_patch(bodies[name])
    axis.legend(loc='upper right')
    start = max(rows[0, 0] for rows in trajectories.values())
    end = min(rows[-1, 0] for rows in trajectories.values())
    frames = np.linspace(start, end, min(240, max(2, int((end - start) * 2))))

    def update(stamp):
        for name, rows in trajectories.items():
            stop = np.searchsorted(rows[:, 0], stamp, side='right')
            traces[name].set_data(rows[:stop, 1], rows[:stop, 2])
            bodies[name].center = (np.interp(stamp, rows[:, 0], rows[:, 1]),
                                   np.interp(stamp, rows[:, 0], rows[:, 2]))
        axis.set_title(f'3 TIAGo in main warehouse | Hungarian + {metadata["method"].upper()}\n'
                       f'Measured Webots physics | t = {stamp - start:.1f} s\n'
                       f'{selected["initial_conflicts"]} initial conflicts → 0 | '
                       f'minimum separation {audit["minimum_robot_separation_m"]:.3f} m')
        return list(traces.values()) + list(bodies.values())

    movie = animation.FuncAnimation(figure, update, frames=frames, interval=1000 / 12, blit=False)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    movie.save(args.output, writer=animation.PillowWriter(fps=12), dpi=90)
    plt.close(figure)
    print(args.output)


if __name__ == '__main__':
    main()
