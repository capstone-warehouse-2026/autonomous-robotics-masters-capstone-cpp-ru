"""Isolated evaluation of trained policies on the test, ood and hard splits (docs/EXPERIMENTS.md, component level).

    python3 evaluate.py ../../data/g4/models/seed_0/best_model.zip ../../data/g4/models/seed_1/best_model.zip ...
    python3 evaluate.py --split hard ...                 # out-of-distribution scenes (env.HARD)
    python3 evaluate.py --mismatch 0.8 ...               # payload / model mismatch: both gains fixed to 0.8
    python3 evaluate.py --delay 4 --odom-noise 0.02 ...  # stress beyond the training randomization (delay 0..2)
    python3 evaluate.py --randomize ...                  # the training randomization itself, drawn per scene seed
    python3 evaluate.py --shield ...                     # safety monitor (shield.py) in the loop; default is without

Writes one CSV row per episode (episode is the unit of analysis): model, training seed, ablation, split, scene
seed, scene family (static / dynamic: a moving obstacle in the scene), the conditions, terminal reason, success,
collision, lost, timeout, time, path length driven, cross-track RMSE and p95 of |cross-track|, mean |yaw error|
to the path direction at the projection, |yaw error| to the goal pose at the end, min clearance, control variation
sum ||u[t] - u[t-1]|| of the command that reaches the robot, constraint violations (limited commands outside the
ADR 0004 boxes: must be 0, the limiter is in the loop), shield interventions and their rate.

Success is the ADR 0004 FollowPath success (info["success"]). Runs without --shield are "without shield" runs:
they say how good the controller alone is and must be marked as such (projects/04_control.md); runs with
--shield use the port of the monitor (shield.py) on noise-free points, which is optimistic compared with a
real LiDAR. Aggregates and confidence intervals are computed from the CSVs by analyze.py, not here. The MPC is
compared on the same scenes in Webots replay (capstone_benchmark); this script only covers the learned policy
in the training environment. The policy is evaluated with numpy_policy.py (no PyTorch), the same function as
the exported ONNX model.
"""

import argparse
import csv
import json
import pathlib

import numpy as np

import control_core as cc
import env as E
import numpy_policy
import spec

FIELDS = [
    "model", "train_seed", "ablation", "split", "scene_seed", "family",
    "shield", "randomized", "gain_v", "gain_w", "delay_steps", "odom_noise",
    "terminal", "success", "collision", "lost", "timeout", "time", "path_length",
    "cross_track_rmse", "cross_track_p95", "yaw_err_path_mean_abs", "yaw_err_goal_final",
    "min_clearance", "control_variation", "constraint_violations", "interventions", "intervention_rate",
]

TOL = 1e-6  # FP slack for the limiter checks; the limiter itself is exact but clip/rounding can wobble


def run_episode(policy, environment, seed, randomize=False, mismatch=None, delay=None, odom_noise=None):
    """One deterministic episode; returns the CSV row (without the model columns) as a dict.

    randomize: the domain randomization of training, drawn from the scene seed. mismatch, delay and odom_noise
    override the corresponding parameter after that (mismatch fixes both gains)."""
    obs, _ = environment.reset(seed=seed, options={"randomize": randomize})
    r = environment.randomization
    if mismatch is not None:
        r.gain_v = r.gain_w = float(mismatch)
    if delay is not None:
        r.delay_steps = int(delay)
        environment.pending = [np.zeros(2) for _ in range(r.delay_steps)]
    if odom_noise is not None:
        r.odom_noise = float(odom_noise)

    lim = environment.limits
    max_dw = lim.max_yaw_accel * spec.DT
    dv_accel = lim.max_accel * spec.DT
    dv_decel = lim.max_decel * spec.DT

    last_xy = environment.pose[:2].copy()
    prev_cmd = np.zeros(2)
    executed = []
    cross_track, yaw_err, clearance = [], [], []
    path_length = 0.0
    steps = 0
    violations = 0
    truncated = False

    while True:
        action, _ = policy.predict(obs, deterministic=True)
        obs, _reward, terminated, truncated, info = environment.step(action)
        steps += 1

        cmd = environment.command.copy()
        # ADR 0004 boxes: |v| <= V_MAX, |w| <= W_MAX, |dw| <= max_yaw_accel * DT,
        # |dv| bounded by max_accel when speeding up and max_decel when slowing down,
        # and reverse is bounded by max_reverse_speed.
        if abs(cmd[0]) > spec.V_MAX + TOL: violations += 1
        if cmd[0] < -lim.max_reverse_speed - TOL: violations += 1
        if abs(cmd[1]) > spec.W_MAX + TOL: violations += 1
        dv = cmd[0] - prev_cmd[0]
        if abs(dv) > (dv_accel if dv >= 0 else dv_decel) + TOL: violations += 1
        if abs(cmd[1] - prev_cmd[1]) > max_dw + TOL: violations += 1
        prev_cmd = cmd
        executed.append(np.zeros(2) if info["shielded"] else cmd)

        xy = environment.pose[:2]
        path_length += float(np.hypot(*(xy - last_xy)))
        last_xy = xy.copy()

        cross_track.append(float(info["cross_track"]))
        clearance.append(min(float(info["clearance"]), spec.RANGE_MAX))
        # Heading error to the direction of the path at the projection (the goal yaw once the path is used up).
        path_yaw = environment.tracker.point_ahead(0.0)[2]
        yaw_err.append(abs(float(cc.normalize_angle(path_yaw - environment.pose[2]))))

        if terminated or truncated:
            break

    goal = environment.tracker.goal()
    cmds = np.asarray(executed, dtype=np.float64)
    variation = float(np.sum(np.linalg.norm(np.diff(cmds, axis=0), axis=1))) if len(cmds) >= 2 else 0.0
    ct = np.asarray(cross_track, dtype=np.float64)
    success, collision, lost = bool(info["success"]), bool(info["collision"]), bool(info["lost"])
    terminal = "success" if success else "collision" if collision else "lost" if lost else "timeout"
    return {
        "family": "dynamic" if len(environment.scenario.dynamic_positions) else "static",
        "shield": int(environment.shield is not None),
        "randomized": int(randomize),
        "gain_v": r.gain_v, "gain_w": r.gain_w, "delay_steps": r.delay_steps, "odom_noise": r.odom_noise,
        "terminal": terminal,
        "success": int(success),
        "collision": int(collision),
        "lost": int(lost),
        "timeout": int(truncated and terminal == "timeout"),
        "time": float(steps * spec.DT),
        "path_length": float(path_length),
        "cross_track_rmse": float(np.sqrt(np.mean(ct ** 2))),
        "cross_track_p95": float(np.percentile(np.abs(ct), 95)),  # |cross-track|: the signed value hid the tail
        "yaw_err_path_mean_abs": float(np.mean(yaw_err)),
        "yaw_err_goal_final": abs(float(cc.normalize_angle(goal[2] - environment.pose[2]))),
        "min_clearance": float(np.min(clearance)),
        "control_variation": variation,
        "constraint_violations": int(violations),
        "interventions": int(info["interventions"]),
        "intervention_rate": float(info["interventions"] / steps),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("checkpoints", nargs="+")
    parser.add_argument("--split", default="test", choices=["test", "ood", "hard"])
    parser.add_argument("--mismatch", type=float, default=None, help="fix both actuation gains to this value")
    parser.add_argument("--delay", type=int, default=None, help="command delay in control periods of 50 ms")
    parser.add_argument("--odom-noise", type=float, default=None, help="odometry noise std, m/s and rad/s")
    parser.add_argument("--randomize", action="store_true", help="the training domain randomization, per scene seed")
    parser.add_argument("--shield", action="store_true", help="safety monitor (shield.py) in the loop")
    parser.add_argument("--out", default="../../data/g4/eval.csv")
    args = parser.parse_args()

    seeds = sorted(E.SPLITS[args.split])  # all of them, fixed before evaluation
    environment = E.WarehouseEnv(args.split, domain_randomization=False,
                                 shield=E.sh.ShieldParams() if args.shield else None)

    rows = []
    for ckpt_str in args.checkpoints:
        ckpt = pathlib.Path(ckpt_str).resolve()
        manifest = json.loads((ckpt.parent / "manifest.json").read_text())
        policy = numpy_policy.load_policy(ckpt)
        for scene_seed in seeds:
            row = run_episode(policy, environment, scene_seed, randomize=args.randomize,
                              mismatch=args.mismatch, delay=args.delay, odom_noise=args.odom_noise)
            row.update(
                model=manifest["name"],
                train_seed=int(manifest["arguments"]["seed"]),
                ablation=int(bool(manifest["arguments"]["no_randomization"])),
                split=args.split,
                scene_seed=scene_seed,
            )
            rows.append(row)

    out = pathlib.Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    with out.open("w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=FIELDS)
        w.writeheader()
        w.writerows(rows)


if __name__ == "__main__":
    main()
