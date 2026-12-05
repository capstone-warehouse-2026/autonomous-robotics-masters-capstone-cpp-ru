from pathlib import Path
import argparse
import hashlib
import json
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

parser = argparse.ArgumentParser(description='Plot existing G1 C++ results and recorded learning curves; no metric calculation.')
parser.add_argument('--training-dir', type=Path, required=True)
parser.add_argument('--summary', type=Path, required=True)
parser.add_argument('--output-dir', type=Path, required=True)
args = parser.parse_args()
root = args.output_dir
root.mkdir(parents=True, exist_ok=True)
plt.rcParams.update({'font.family': 'DejaVu Sans', 'font.size': 10,
                     'axes.spines.top': False, 'axes.spines.right': False})
fig, axes = plt.subplots(1, 2, figsize=(10.5, 3.5), constrained_layout=True)
for ax, name in zip(axes, ('B', 'B-no-history')):
    info = json.loads((args.training_dir/name/'training.json').read_text())
    data = info['learning_history']
    for key, label, color in [('train_nll', 'Train', '#176b91'),
                               ('validation_nll', 'Validation', '#bc5b2d')]:
        ax.plot([r['epoch'] for r in data], [r[key] for r in data], label=label, color=color, lw=1.5)
    ax.axvline(info['selected_epoch'], color='#555555', ls='--', lw=1,
               label=f"Selected: {info['selected_epoch']}")
    ax.set(xlabel='Epoch', ylabel='Diagonal Gaussian NLL', title=name)
    ax.grid(axis='y', color='#e4e4e4', lw=.6)
    ax.legend(fontsize=8, frameon=False)
fig.suptitle('Train/validation-only reproduction: seed 7, budget 500 epochs', fontsize=11)
fig.savefig(root/'g1-learning-curves.png', dpi=140)
plt.close(fig)

summary_path = args.summary
summary = json.loads(summary_path.read_text())
order = ['nominal', 'slip', 'low_geometry', 'imu_dropout', 'lidar_dropout']
labels = ['Nominal', 'Physical wheel slip', 'Low geometry', 'IMU gap (3 s)', 'LiDAR gap (3 s)']
means = np.array([summary[k]['primary']['B_minus_A_m']*1000 for k in order])
limits = np.array([summary[k]['primary']['bootstrap_95_m'] for k in order])*1000
fig, ax = plt.subplots(figsize=(8, 3.5), constrained_layout=True)
positions = np.arange(len(order))
ax.errorbar(means, positions, xerr=np.row_stack([means-limits[:, 0], limits[:, 1]-means]),
            fmt='o', color='#176b91', capsize=4, markersize=5, lw=1.4)
ax.axvline(0, color='#555555', lw=1)
ax.set_yticks(positions, labels)
ax.invert_yaxis()
ax.set(xlabel='B minus A: episode ATE RMSE difference, mm',
       title='Historical frozen evaluation: paired 95% bootstrap CI, n = 20 per scenario')
ax.grid(axis='x', color='#e4e4e4', lw=.6)
fig.savefig(root/'g1-paired-ci.png', dpi=140)
plt.close(fig)

files = [args.training_dir/name/'learning_curves.csv' for name in ('B', 'B-no-history')]
files += [root/'g1-learning-curves.png', root/'g1-paired-ci.png', summary_path]
provenance = dict(schema=1, matplotlib=matplotlib.__version__, numpy=np.__version__,
    learning_curve_scope='Fresh train/validation-only seed7 reproduction; frozen weights unchanged',
    paired_ci_scope='Historical immutable five-scenario C++ results; not current-branch acceptance',
    files=[dict(path=str(p), bytes=p.stat().st_size,
                sha256=hashlib.sha256(p.read_bytes()).hexdigest()) for p in files])
(root/'figure-provenance.json').write_text(json.dumps(provenance, indent=2)+'\n')
print(json.dumps(provenance, indent=2))
