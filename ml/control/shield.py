"""Python port of the collision-risk check of the safety monitor (capstone_safety, safety_core.cpp).

The monitor of the node is the only publisher of /cmd_vel: when an obstacle point comes inside the stopping
envelope of the commanded arc it publishes v = w = 0 (reason COLLISION_RISK). Training and evaluation run in
a Python environment without the node, so this file repeats exactly the geometry of
SafetyCore::stopping_distance and SafetyCore::collision_risk, with the same default parameters
(Params in safety_core.hpp; safety.yaml of the node overrides only v_max / w_max, which the limiter keeps
satisfied anyway). The timing checks of the monitor (stale input, time jump, ...) have nothing to act on in a
simulation without faults and are not ported: the fault suite is tested on the C++ side.

If safety_core.cpp changes, this file and test_shield.py change in the same PR (as control_core.py).
"""

from dataclasses import dataclass

import numpy as np


@dataclass
class ShieldParams:
    """safety_core.hpp Params, the part that decides COLLISION_RISK."""

    a_brake: float = 0.5  # m/s^2
    t_latency: float = 0.15  # s
    robot_radius: float = 0.25  # m
    margin: float = 0.10  # m
    path_step: float = 0.02  # m
    v_eps: float = 1e-3  # m/s


def stopping_distance(v, p=ShieldParams()):
    """SafetyCore::stopping_distance: v * t_latency + v^2 / (2 a_brake), 0 for v <= 0."""
    if v <= 0.0:
        return 0.0
    return v * p.t_latency + v * v / (2.0 * p.a_brake)


def collision_risk(v, w, points, p=ShieldParams()):
    """SafetyCore::collision_risk. points: (K, 2) in base_link (x forward, y left); non-finite rows are ignored."""
    pts = np.asarray(points, dtype=float).reshape(-1, 2)
    pts = pts[np.isfinite(pts).all(axis=1)]
    if len(pts) == 0:
        return False
    d0 = np.hypot(pts[:, 0], pts[:, 1])
    # A point inside the robot disc is a contact whatever the command.
    if np.any(d0 < p.robot_radius):
        return True
    # Standing or turning in place: a disc does not move towards any point.
    if v <= p.v_eps:
        return False

    clearance = p.robot_radius + p.margin
    length = stopping_distance(v, p)
    k = w / v
    # Samples path_step, 2 path_step, ... < length, and exactly length as the last one.
    s = np.append(np.arange(p.path_step, length, p.path_step), length)
    if abs(k) < 1e-9:
        x, y = s, np.zeros_like(s)
    else:
        x, y = np.sin(k * s) / k, (1.0 - np.cos(k * s)) / k
    d = np.hypot(pts[None, :, 0] - x[:, None], pts[None, :, 1] - y[:, None])  # (samples, points)
    # Risk only if the point enters the clearance while the robot approaches it.
    return bool(np.any((d < clearance) & (d < d0[None, :] - 1e-6)))


def intervenes(command, measured_v, points, p=ShieldParams()):
    """True if the monitor would publish zero instead of `command` (v, w): the envelope uses the larger of the
    commanded and the measured speed, as SafetyCore::step."""
    v_eff = max(command[0], measured_v, 0.0)
    return collision_risk(v_eff, command[1], points, p)
