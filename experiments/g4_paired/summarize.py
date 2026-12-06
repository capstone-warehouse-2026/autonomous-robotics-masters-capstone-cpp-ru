"""Aggregate the paired series. Run from the root of the repository."""
import csv
from pathlib import Path
import numpy as np

base = Path("docs/g4_results/paired_bench")
with (base / "episodes.csv").open() as source:
    rows = list(csv.DictReader(source))
cases = ["straight", "curve", "crossing", "mismatch", "delay"]
methods = ["MPC", "PPO"]
index = {(r["case"], int(r["seed"]), r["method"]): r for r in rows}
expected = {(c, s, m) for c in cases for s in range(6000, 6020) for m in methods}
if len(rows) != len(expected) or set(index) != expected:
    raise ValueError("Expected 100 complete, unique pairs")
metrics = ["rmse_m", "p95_m", "mean_abs_yaw_rad", "sim_s", "command_variation",
           "intervention_rate", "constraint_ticks", "invalid_commands", "cycle_p95_ms",
           "cycle_p99_ms", "over_50ms"]
rng = np.random.default_rng(42)
with (base / "paired_summary.csv").open("w", newline="") as target:
    out = csv.writer(target)
    out.writerow(["case","metric","pairs","MPC_mean","PPO_mean","MPC_minus_PPO","CI95_low","CI95_high"])
    for case in cases:
        draws = rng.integers(0, 20, size=(10000, 20))
        for metric in metrics + (["min_clearance_m"] if case == "crossing" else []):
            a, b = [np.array([float(index[case, seed, method][metric]) for seed in range(6000, 6020)])
                    for method in methods]
            if not np.isfinite([a,b]).all():
                raise ValueError((case,metric))
            diff = a-b
            lo, hi = np.quantile(diff[draws].mean(axis=1), [.025,.975])
            out.writerow([case,metric,20,*[round(x,8) for x in (a.mean(),b.mean(),diff.mean(),lo,hi)]])
