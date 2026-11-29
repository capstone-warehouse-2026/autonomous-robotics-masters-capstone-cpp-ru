"""The same cases as the geometry tests of test_safety_core.cpp (StoppingDistance, CollisionRisk)."""

import numpy as np
import pytest

import shield as S


def wall_ahead(x):
    return np.array([[x, 0.05 * i] for i in range(-20, 21)])


def wall_left(y):
    return np.array([[0.05 * i, y] for i in range(-20, 41)])


def test_stopping_distance_matches_formula():
    assert S.stopping_distance(0.6) == pytest.approx(0.6 * 0.15 + 0.36 / 1.0)
    assert S.stopping_distance(0.2) == pytest.approx(0.2 * 0.15 + 0.04 / 1.0)


def test_stopping_distance_zero_for_non_positive_speed():
    assert S.stopping_distance(0.0) == 0.0
    assert S.stopping_distance(-0.3) == 0.0


def test_empty_scan_is_safe():
    assert not S.collision_risk(0.6, 0.0, np.zeros((0, 2)))


def test_wall_ahead_depends_on_speed():
    assert S.collision_risk(0.5, 0.0, wall_ahead(0.6))
    assert not S.collision_risk(0.05, 0.0, wall_ahead(0.6))


def test_far_wall_is_safe_at_full_speed():
    assert not S.collision_risk(0.6, 0.0, wall_ahead(1.0))


def test_obstacle_behind_does_not_block_forward():
    assert not S.collision_risk(0.5, 0.0, [[-0.30, 0.0]])


def test_side_wall_blocks_turn_towards_it():
    wall = wall_left(0.45)
    assert not S.collision_risk(0.5, 0.0, wall)
    assert S.collision_risk(0.5, 1.2, wall)
    assert not S.collision_risk(0.5, -1.2, wall)


def test_rotation_in_place_near_wall_allowed():
    assert not S.collision_risk(0.0, 1.0, wall_ahead(0.30))


def test_contact_is_always_risk():
    assert S.collision_risk(0.0, 1.0, [[0.20, 0.0]])


def test_ignores_non_finite_points():
    assert not S.collision_risk(0.6, 0.0, [[np.nan, 0.0], [0.3, np.inf]])


def test_envelope_uses_the_larger_of_commanded_and_measured_speed():
    wall = wall_ahead(0.6)
    assert not S.intervenes((0.05, 0.0), 0.0, wall)
    assert S.intervenes((0.05, 0.0), 0.5, wall)  # the robot still moves fast
