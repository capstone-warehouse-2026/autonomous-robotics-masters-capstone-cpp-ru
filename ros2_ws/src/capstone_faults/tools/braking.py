"""Justification of a_brake and t_latency of the safety monitor."""

from dataclasses import dataclass
import math

import numpy as np


@dataclass(frozen=True)
class Braking:
    v0: float
    latency: float
    decel: float


@dataclass(frozen=True)
class Recommendation:
    a_brake: float
    t_latency: float


def estimate_braking(samples, t_cmd):
    """Estimate initial speed, command latency and braking deceleration."""
    if not samples:
        raise ValueError("No odometry samples")

    try:
        ordered = sorted(
            ((float(t), float(v)) for t, v in samples),
            key=lambda item: item[0],
        )
    except (TypeError, ValueError) as exc:
        raise ValueError("Invalid odometry samples") from exc

    if not all(np.isfinite(t) and np.isfinite(v) for t, v in ordered):
        raise ValueError("Odometry samples must be finite")

    t_cmd = float(t_cmd)
    if not np.isfinite(t_cmd):
        raise ValueError("Command time must be finite")

    # Mean speed during the 0.5 seconds immediately before the command.
    before = [
        v for t, v in ordered
        if t_cmd - 0.5 <= t < t_cmd
    ]
    if not before:
        raise ValueError("No samples in the 0.5 s before the command")

    v0 = float(np.mean(before))
    if v0 < 0.05:
        raise ValueError("Robot was not moving at a sufficient speed")

    # The robot must eventually stop in the recorded interval.
    after = [(t, v) for t, v in ordered if t >= t_cmd]
    if not after:
        raise ValueError("No samples at or after the command")

    if abs(after[-1][1]) > 0.1 * v0:
        raise ValueError("Robot did not stop in the recorded interval")

    # Fit only the central braking segment, excluding rounded start/end.
    braking = [
        (t, v) for t, v in after
        if 0.1 * v0 <= v <= 0.9 * v0
    ]
    if len(braking) < 3:
        raise ValueError("At least 3 samples are required in the braking segment")

    times = np.asarray([t for t, _ in braking], dtype=float)
    speeds = np.asarray([v for _, v in braking], dtype=float)

    slope, intercept = np.polyfit(times, speeds, 1)

    if not np.isfinite(slope) or slope >= 0:
        raise ValueError("Could not estimate a valid braking deceleration")

    decel = float(-slope)
    latency = float((v0 - intercept) / slope - t_cmd)

    if not np.isfinite(latency) or latency < 0:
        raise ValueError("Estimated braking latency is invalid")

    return Braking(
        v0=v0,
        latency=latency,
        decel=decel,
    )


def recommend(runs, monitor_period=0.05, scan_period=0.1, safety_factor=0.8):
    """Calculate conservative safety monitor parameters from measured runs."""
    if not runs:
        raise ValueError("At least one braking run is required")

    if not math.isfinite(safety_factor) or not 0 < safety_factor <= 1:
        raise ValueError("safety_factor must be finite and in (0, 1]")

    if (not math.isfinite(monitor_period) or not math.isfinite(scan_period)
            or monitor_period < 0 or scan_period < 0):
        raise ValueError("Periods must be finite and non-negative")

    if any(not math.isfinite(run.decel) or not math.isfinite(run.latency)
           or run.decel <= 0 or run.latency < 0 for run in runs):
        raise ValueError("Runs must contain finite positive deceleration and finite non-negative latency")

    a_brake = min(run.decel for run in runs) * safety_factor
    t_latency = (
        max(run.latency for run in runs)
        + monitor_period
        + scan_period
    )

    return Recommendation(
        a_brake=float(a_brake),
        t_latency=float(t_latency),
    )


def main():
    """Estimate conservative safety.yaml values from a CSV with columns ``t,v``."""
    import argparse
    import csv

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv", help="CSV containing steady-time seconds and forward odometry speed (m/s)")
    parser.add_argument("--command-time", type=float, required=True,
                        help="steady-clock time when the zero command was issued")
    parser.add_argument("--monitor-period", type=float, default=0.05)
    parser.add_argument("--scan-period", type=float, default=0.1)
    parser.add_argument("--safety-factor", type=float, default=0.8)
    args = parser.parse_args()

    with open(args.csv, newline="", encoding="utf-8") as file:
        reader = csv.DictReader(file)
        if reader.fieldnames is None or not {"t", "v"}.issubset(reader.fieldnames):
            parser.error("CSV must contain columns named t and v")
        samples = [(row["t"], row["v"]) for row in reader]

    run = estimate_braking(samples, args.command_time)
    recommendation = recommend([run], args.monitor_period, args.scan_period, args.safety_factor)
    print(f"v0={run.v0:.4f} m/s")
    print(f"measured_latency={run.latency:.4f} s")
    print(f"measured_deceleration={run.decel:.4f} m/s^2")
    print(f"recommended a_brake={recommendation.a_brake:.4f} m/s^2")
    print(f"recommended t_latency={recommendation.t_latency:.4f} s")


if __name__ == "__main__":
    main()
