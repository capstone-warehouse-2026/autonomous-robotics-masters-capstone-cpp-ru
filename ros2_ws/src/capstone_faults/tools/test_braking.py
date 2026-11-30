"""Specification tests of the braking measurement (braking.py): the justification of a_brake and t_latency."""

import pytest

import braking as B


def stop_trace(v0=0.5, latency=0.2, decel=0.8, t_cmd=5.0, dt=0.02, noise=0.0):
    """Odometry speed: v0 until t_cmd + latency, then linear braking to 0."""
    samples = []
    for i in range(int(10.0 / dt)):
        t = i * dt
        if t < t_cmd + latency:
            v = v0
        else:
            v = max(0.0, v0 - decel * (t - t_cmd - latency))
        samples.append((t, v + (noise if i % 2 else -noise)))
    return samples


def test_latency_and_deceleration_of_a_clean_stop():
    m = B.estimate_braking(stop_trace(), t_cmd=5.0)
    assert m.v0 == pytest.approx(0.5, abs=1e-3)
    assert m.latency == pytest.approx(0.2, abs=0.04)
    assert m.decel == pytest.approx(0.8, rel=0.05)


def test_noise_does_not_move_the_estimate_much():
    m = B.estimate_braking(stop_trace(noise=0.004), t_cmd=5.0)
    assert m.latency == pytest.approx(0.2, abs=0.06)
    assert m.decel == pytest.approx(0.8, rel=0.15)


def test_slower_braking_gives_smaller_deceleration():
    assert B.estimate_braking(stop_trace(decel=0.4), 5.0).decel < B.estimate_braking(stop_trace(decel=0.8), 5.0).decel


def test_a_robot_that_never_stops_is_rejected():
    with pytest.raises(ValueError):
        B.estimate_braking([(i * 0.02, 0.5) for i in range(500)], t_cmd=5.0)


def test_a_robot_that_was_not_moving_is_rejected():
    with pytest.raises(ValueError):
        B.estimate_braking([(i * 0.02, 0.0) for i in range(500)], t_cmd=5.0)


def test_recommendation_is_conservative():
    runs = [B.Braking(v0=0.5, latency=0.18, decel=0.9), B.Braking(v0=0.5, latency=0.25, decel=0.7),
            B.Braking(v0=0.5, latency=0.2, decel=0.8)]
    rec = B.recommend(runs, monitor_period=0.05, scan_period=0.1, safety_factor=0.8)
    assert rec.a_brake == pytest.approx(0.7 * 0.8)  # the worst run, with a margin
    assert rec.t_latency == pytest.approx(0.25 + 0.05 + 0.1)  # the worst run plus the monitor tick and the scan age


def test_recommendation_needs_runs():
    with pytest.raises(ValueError):
        B.recommend([])


def test_non_conservative_or_nonfinite_recommendation_is_rejected():
    runs = [B.Braking(v0=0.5, latency=0.2, decel=0.8)]
    with pytest.raises(ValueError):
        B.recommend(runs, safety_factor=1.1)
    with pytest.raises(ValueError):
        B.recommend(runs, monitor_period=float("nan"))
    with pytest.raises(ValueError):
        B.recommend([B.Braking(v0=0.5, latency=float("inf"), decel=0.8)])


def test_cli_reads_steady_time_csv_and_prints_recommendation(tmp_path, monkeypatch, capsys):
    import sys

    path = tmp_path / "braking.csv"
    rows = stop_trace()
    path.write_text("t,v\n" + "".join(f"{t},{v}\n" for t, v in rows), encoding="utf-8")
    monkeypatch.setattr(sys, "argv", ["braking.py", str(path), "--command-time", "5.0"])
    B.main()
    output = capsys.readouterr().out
    assert "recommended a_brake=" in output
    assert "recommended t_latency=" in output
