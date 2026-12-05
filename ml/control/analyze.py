"""Tables of the PPO evaluation from the per-episode CSVs of evaluate.py / eval_matrix.sh (markdown on stdout).

    python3 analyze.py ../../data/g4/eval > ../../data/g4/eval/summary.md

Unit of analysis: the episode. Success / collision fractions come with Wilson 95 % intervals; paired differences
(same scene seeds) with a paired bootstrap over scene seeds, 10 000 resamples, fixed analysis seed
(docs/EXPERIMENTS.md). The three training seeds are shown separately and never pooled into one n = 60: they are
three runs on the same 20 scenes, not 60 independent episodes.
"""

import glob
import math
import pathlib
import sys

import numpy as np
import pandas as pd

ANALYSIS_SEED = 20260101
RESAMPLES = 10_000
DR_MODELS = ["seed_0", "seed_1", "seed_2"]


def wilson(k, n, z=1.96):
    if n == 0:
        return (float("nan"), float("nan"))
    p = k / n
    d = 1 + z * z / n
    c = p + z * z / (2 * n)
    a = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n))
    return (c - a) / d, (c + a) / d


def rate(series):
    k, n = int(series.sum()), len(series)
    lo, hi = wilson(k, n)
    return f"{k}/{n} = {k / n:.2f} [{lo:.2f}, {hi:.2f}]" if n else "-"


def paired_bootstrap(a, b, seed=ANALYSIS_SEED):
    """Mean of a - b over scenes and its 95 % bootstrap interval; a and b aligned by scene."""
    if not a.index.is_unique or not b.index.is_unique or not a.index.equals(b.index):
        raise ValueError("paired bootstrap requires identical, unique scene keys")
    diff = np.asarray(a, float) - np.asarray(b, float)
    rng = np.random.default_rng(seed)
    means = diff[rng.integers(0, len(diff), (RESAMPLES, len(diff)))].mean(axis=1)
    return diff.mean(), np.percentile(means, 2.5), np.percentile(means, 97.5)


def condition(row):
    if row["randomized"]:
        parts = ["dr"]
    else:
        parts = []
    if abs(row["gain_v"] - 1.0) > 1e-9 and not row["randomized"]:
        parts.append(f"gain {row['gain_v']:g}")
    if row["delay_steps"] > 0 and not row["randomized"]:
        parts.append(f"delay {int(row['delay_steps'])}")
    if row["odom_noise"] > 0 and not row["randomized"]:
        parts.append(f"odom {row['odom_noise']:g}")
    return " + ".join(parts) if parts else "nominal"


def load(directory):
    frames = [pd.read_csv(f) for f in sorted(glob.glob(str(pathlib.Path(directory) / "*.csv")))]
    df = pd.concat(frames, ignore_index=True)
    df["condition"] = df.apply(condition, axis=1)
    keys = ["model", "split", "condition", "shield", "scene_seed"]
    if df.duplicated(keys).any():
        raise ValueError("duplicate experiment keys: separate legacy CSVs from the matrix")
    df["mode"] = np.where(df["shield"] == 1, "with shield", "without shield")
    return df


def md(table):
    return table.to_markdown(index=False) if hasattr(table, "to_markdown") else table.to_string(index=False)


def main(directory):
    df = load(directory)
    dr = df[df.model.isin(DR_MODELS)]
    out = []

    out.append("## 1. Nominal robot, without shield: per training seed and scene family\n")
    rows = []
    for split in ["test", "ood", "hard"]:
        d = dr[(dr.split == split) & (dr.condition == "nominal") & (dr["shield"] == 0)]
        for family in ["all", "static", "dynamic"]:
            g = d if family == "all" else d[d.family == family]
            for model, gm in g.groupby("model"):
                rows.append({"split": split, "family": family, "model": model, "n": len(gm),
                             "success": rate(gm.success), "collision": rate(gm.collision),
                             "timeout": rate(gm.timeout)})
    out.append(md(pd.DataFrame(rows)))

    out.append("\n\n## 2. Conditions and shield, mean over the three training seeds (range in brackets)\n")
    rows = []
    for (split, cond, mode), g in dr.groupby(["split", "condition", "mode"]):
        per_seed = g.groupby("model")
        succ, coll = per_seed.success.mean(), per_seed.collision.mean()
        stat = g[g.family == "static"].groupby("model").collision.mean()
        dyn = g[g.family == "dynamic"].groupby("model").collision.mean()
        rows.append({
            "split": split, "condition": cond, "mode": mode,
            "success": f"{succ.mean():.2f} [{succ.min():.2f}-{succ.max():.2f}]",
            "collision": f"{coll.mean():.2f} [{coll.min():.2f}-{coll.max():.2f}]",
            "coll. static": f"{stat.mean():.2f}", "coll. dynamic": f"{dyn.mean():.2f}",
            "interv. rate": f"{g.intervention_rate.mean():.3f}" if mode == "with shield" else "-",
            "episodes with interv.": f"{(g.interventions > 0).mean():.2f}" if mode == "with shield" else "-",
        })
    out.append(md(pd.DataFrame(rows)))

    out.append("\n\n## 3. Tracking and effort, without shield, nominal robot (mean over episodes of the three seeds)\n")
    rows = []
    for split, g in dr[(dr.condition == "nominal") & (dr["shield"] == 0)].groupby("split"):
        for family, gf in list(g.groupby("family")) + [("all", g)]:
            rows.append({"split": split, "family": family, "n": len(gf),
                         "cross-track RMSE, m": f"{gf.cross_track_rmse.mean():.3f}",
                         "|cross-track| p95, m": f"{gf.cross_track_p95.mean():.3f}",
                         "yaw error to path, rad": f"{gf.yaw_err_path_mean_abs.mean():.3f}",
                         "min clearance, m": f"{gf.min_clearance.mean():.2f}",
                         "control variation": f"{gf.control_variation.mean():.2f}",
                         "time, s": f"{gf.time.mean():.1f}",
                         "limit violations": int(gf.constraint_violations.sum())})
    out.append(md(pd.DataFrame(rows)))

    out.append("\n\n## 4. Ablation: domain randomization (seed 0) vs none (seed_0_no_dr), paired by scene seed\n")
    rows = []
    for (split, cond, mode), g in df[df.model.isin(["seed_0", "seed_0_no_dr"])].groupby(["split", "condition", "mode"]):
        a = g[g.model == "seed_0"].set_index("scene_seed").sort_index()
        b = g[g.model == "seed_0_no_dr"].set_index("scene_seed").sort_index()
        mean, lo, hi = paired_bootstrap(a.success, b.success)
        rows.append({"split": split, "condition": cond, "mode": mode,
                     "DR success": f"{a.success.mean():.2f}", "no-DR success": f"{b.success.mean():.2f}",
                     "diff (DR - no DR) [95% CI]": f"{mean:+.2f} [{lo:+.2f}, {hi:+.2f}]",
                     "scenes where they differ": int((a.success != b.success).sum())})
    out.append(md(pd.DataFrame(rows)))

    out.append("\n\n## 5. What the shield changes, same models and scenes, paired by (model, scene seed)\n")
    rows = []
    for (split, cond), g in dr.groupby(["split", "condition"]):
        a = g[g["shield"] == 0].set_index(["model", "scene_seed"]).sort_index()
        b = g[g["shield"] == 1].set_index(["model", "scene_seed"]).sort_index()
        cm, clo, chi = paired_bootstrap(b.collision, a.collision)
        sm, slo, shi = paired_bootstrap(b.success, a.success)
        rows.append({"split": split, "condition": cond,
                     "collision change [95% CI]": f"{cm:+.2f} [{clo:+.2f}, {chi:+.2f}]",
                     "success change [95% CI]": f"{sm:+.2f} [{slo:+.2f}, {shi:+.2f}]"})
    out.append(md(pd.DataFrame(rows)))
    out.append("\n\n(The bootstrap resamples the 3 x 20 (model, scene) pairs; the three seeds share scenes, so the "
               "intervals are narrower than a bootstrap over independent runs would give.)")

    out.append("\n\n## 6. Terminal reasons, without shield, nominal robot, three seeds together\n")
    t = dr[(dr.condition == "nominal") & (dr["shield"] == 0)].groupby(["split", "family", "terminal"]).size()
    out.append(md(t.reset_index(name="episodes")))
    print("\n".join(out))


if __name__ == "__main__":
    main(sys.argv[1] if len(sys.argv) > 1 else "../../data/g4/eval")
