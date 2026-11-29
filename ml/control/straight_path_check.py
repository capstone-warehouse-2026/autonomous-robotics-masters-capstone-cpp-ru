"""Straight-path test of G4 (projects/04_control.md): an 8 m straight path without obstacles, 20 perturbed starts
per training seed. The scene generator has only paths with bends, so this scene is built by hand and given to the
environment through reset(options={"scenario": ...}). Nominal robot, no monitor, the three PPO training seeds.

    cd ml/control && python3 straight_path_check.py [--out ../../results/<tag>/g4_ppo/extra/straight_path.csv]

The start offsets (lateral +-0.3 m, heading +-0.3 rad) are drawn once with a fixed seed and are the same for every
model. One CSV row per episode; a summary per model is printed.
"""

import argparse
import csv

import numpy as np

import env as E
import numpy_policy as N
import spec

MODELS = ["seed_0", "seed_1", "seed_2"]


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--out", default=None)
    parser.add_argument("--models", default="../../data/g4/models")
    args = parser.parse_args()

    xs = np.arange(0.0, 8.0 + 1e-9, 0.05)
    path = np.column_stack([xs, np.zeros_like(xs), np.zeros_like(xs)])
    rng = np.random.default_rng(2026)
    starts = [(0.0, rng.uniform(-0.3, 0.3), rng.uniform(-0.3, 0.3)) for _ in range(20)]

    rows = []
    for model in MODELS:
        policy = N.load_policy(f"{args.models}/{model}/best_model.zip")
        for k, start in enumerate(starts):
            env = E.WarehouseEnv("val", domain_randomization=False)
            scenario = E.Scenario(path=path, obstacles=np.zeros((0, 2)), start=start)
            obs, _ = env.reset(options={"scenario": scenario, "randomize": False})
            cross_track = []
            while True:
                obs, _, terminated, truncated, info = env.step(policy.predict(obs)[0])
                cross_track.append(info["cross_track"])
                if terminated or truncated:
                    break
            rows.append({
                "model": model, "start_id": k, "start_y": start[1], "start_yaw": start[2],
                "success": int(info["success"]), "collision": int(info["collision"]),
                "timeout": int(truncated and not info["success"]),
                "cross_track_rmse": float(np.sqrt(np.mean(np.square(cross_track)))),
                "time": env.steps * spec.DT,
            })

    for model in MODELS:
        r = [x for x in rows if x["model"] == model]
        rmse = [x["cross_track_rmse"] for x in r]
        print(f"{model}: success {sum(x['success'] for x in r)}/{len(r)}, collisions {sum(x['collision'] for x in r)}, "
              f"timeouts {sum(x['timeout'] for x in r)}, cross-track RMSE mean {np.mean(rmse):.3f} m "
              f"(max {max(rmse):.3f}), time mean {np.mean([x['time'] for x in r]):.1f} s")
    if args.out:
        with open(args.out, "w", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=list(rows[0]))
            writer.writeheader()
            writer.writerows(rows)


if __name__ == "__main__":
    main()
