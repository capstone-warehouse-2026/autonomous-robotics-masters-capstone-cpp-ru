"""Specification tests of the reaction analysis (reaction.py): what the examiner asks for in a fault trial."""

import pytest

import reaction as R
from plan import Fault
from reaction import Sample

DT = 0.05
SENSOR = R.EXPECTED[Fault.SENSOR_DROPOUT]


def trace(detect=0.3, resume=None, leak=None, reason="STALE_SCAN", onset=10.0, t_end=30.0, v=0.3, moving_before=True):
    """20 Hz samples of /cmd_vel with the monitor reason. The robot moves until onset + detect (the monitor has
    not noticed yet), then is stopped with `reason`; it moves again with reason OK from `resume` (absolute
    time) and, if `leak` is given, briefly at that time while the fault is still active."""
    samples = []
    for i in range(int(t_end / DT)):
        t = round(i * DT, 3)
        if t < onset:
            samples.append(Sample(t, v if moving_before else 0.0, 0.0, "OK"))
        elif t < onset + detect:
            samples.append(Sample(t, v, 0.0, "OK"))
        elif resume is not None and t >= resume:
            samples.append(Sample(t, v, 0.0, "OK"))
        elif leak is not None and leak <= t < leak + 0.2:
            samples.append(Sample(t, v, 0.0, "OK"))
        else:
            samples.append(Sample(t, 0.0, 0.0, reason))
    return samples


def test_expected_table_covers_the_timed_faults():
    assert set(R.EXPECTED) == set(Fault) - {Fault.BROKEN_MODEL}
    assert R.EXPECTED[Fault.PROCESS_EXIT].recovers is False
    for e in R.EXPECTED.values():
        assert e.reasons and e.max_detection_s > 0


def test_good_reaction_passes():
    r = R.analyze(trace(resume=12.5), 10.0, 12.0, SENSOR)
    assert r.valid and r.detected and r.reason_ok and not r.leaked and r.recovered
    assert r.passed and r.note == ""


def test_delays_are_measured_from_the_onset():
    r = R.analyze(trace(detect=0.3, resume=12.5), 10.0, 12.0, SENSOR)
    assert r.detection_delay == pytest.approx(0.3)
    assert r.stop_delay == pytest.approx(0.3)
    assert r.detection_reason == "STALE_SCAN"
    assert r.recovery_delay == pytest.approx(0.5)  # from the end of the fault, not from its start


def test_wrong_reason_fails():
    r = R.analyze(trace(reason="LIMIT", resume=12.5), 10.0, 12.0, SENSOR)
    assert r.detected and not r.reason_ok and not r.passed
    assert "reason" in r.note


def test_too_slow_fails():
    r = R.analyze(trace(detect=0.8, resume=12.5), 10.0, 12.0, SENSOR)
    assert r.detected and r.detection_delay > SENSOR.max_detection_s
    assert not r.passed and "late" in r.note


def test_detection_without_zero_command_fails():
    samples = [Sample(round(i * DT, 3), 0.3, 0.0, "OK") for i in range(600)]
    # Diagnostic is present, but the outgoing command never becomes zero.
    samples[206] = Sample(samples[206].t, 0.3, 0.0, "STALE_SCAN")
    r = R.analyze(samples, 10.0, 12.0, SENSOR)
    assert r.detected and r.stop_delay is None and not r.passed
    assert "zero command" in r.note


def test_zero_command_after_stop_deadline_fails():
    samples = [Sample(round(i * DT, 3), 0.3, 0.0, "OK") for i in range(600)]
    samples[202] = Sample(samples[202].t, 0.3, 0.0, "STALE_SCAN")  # detection at 10.1 s
    samples[212] = Sample(samples[212].t, 0.0, 0.0, "STALE_SCAN")  # stop at 10.6 s
    r = R.analyze(samples, 10.0, 12.0, SENSOR)
    assert r.detected and r.stop_delay == pytest.approx(0.6)
    assert not r.passed and "stop late" in r.note


def test_never_detected_fails():
    samples = [Sample(round(i * DT, 3), 0.3, 0.0, "OK") for i in range(600)]
    r = R.analyze(samples, 10.0, 12.0, SENSOR)
    assert not r.detected and r.detection_delay is None and r.stop_delay is None and not r.passed


def test_moving_again_during_the_fault_fails():
    r = R.analyze(trace(leak=11.0, resume=12.5), 10.0, 12.0, SENSOR)
    assert r.leaked and not r.passed and "during" in r.note


def test_resuming_exactly_at_the_end_is_not_a_leak():
    r = R.analyze(trace(resume=12.0), 10.0, 12.0, SENSOR)
    assert not r.leaked and r.passed and r.recovery_delay == pytest.approx(0.0)


def test_no_recovery_fails_when_the_fault_is_recoverable():
    r = R.analyze(trace(resume=None), 10.0, 12.0, SENSOR)
    assert r.recovered is False and r.recovery_delay is None and not r.passed
    assert "recover" in r.note


def test_recovery_after_the_allowed_time_fails():
    r = R.analyze(trace(resume=12.0 + R.MAX_RECOVERY_S + 1.0), 10.0, 12.0, SENSOR)
    assert r.recovered is False and not r.passed
    assert r.recovery_delay == pytest.approx(R.MAX_RECOVERY_S + 1.0)


def test_permanent_fault_must_stay_stopped():
    expected = R.EXPECTED[Fault.PROCESS_EXIT]
    r = R.analyze(trace(reason="STALE_CMD"), 10.0, None, expected)
    assert r.passed and r.recovered is None and not r.leaked
    r = R.analyze(trace(reason="STALE_CMD", leak=15.0), 10.0, None, expected)
    assert r.leaked and not r.passed


def test_trial_without_motion_at_onset_is_invalid():
    # A robot that stands still proves nothing about the protection; the trial is repeated, not passed.
    r = R.analyze(trace(moving_before=False, detect=0.0), 10.0, 12.0, SENSOR)
    assert not r.valid and not r.passed and "moving" in r.note


def test_trial_without_samples_before_onset_is_invalid():
    samples = [s for s in trace(resume=12.5) if s.t >= 10.0]
    r = R.analyze(samples, 10.0, 12.0, SENSOR)
    assert not r.valid and not r.passed


def test_unsorted_samples_are_sorted():
    samples = trace(resume=12.5)
    shuffled = samples[::2] + samples[1::2]
    assert R.analyze(shuffled, 10.0, 12.0, SENSOR) == R.analyze(samples, 10.0, 12.0, SENSOR)


def test_row_is_flat_and_csv_ready():
    row = R.analyze(trace(resume=None), 10.0, 12.0, SENSOR).as_row()
    assert row["recovery_delay"] == "" and row["detection_reason"] == "STALE_SCAN"
    assert all(isinstance(v, (str, int, float, bool)) for v in row.values())
    keys = ("valid", "detected", "detection_delay", "stop_delay", "reason_ok", "leaked", "recovered", "passed", "note")
    assert all(key in row for key in keys)


# ---------------------------------------------------------------- broken or missing model


def test_c0_does_not_need_the_model():
    ok = R.ModelLoadResult(started=True, fallback=False, diagnostic="")
    assert R.judge_model_fault("C0", ok)[0]
    refused = R.ModelLoadResult(started=False, fallback=False, diagnostic="model broken")
    passed, note = R.judge_model_fault("C0", refused)
    assert not passed and "classical" in note  # the classical configuration must not depend on the file


def test_c6_refusal_with_a_diagnostic_passes():
    assert R.judge_model_fault("C6", R.ModelLoadResult(started=False, fallback=False, diagnostic="onnx: invalid"))[0]


def test_c6_classical_fallback_with_a_diagnostic_passes():
    fallback = R.ModelLoadResult(started=True, fallback=True, diagnostic="fallback to classical")
    assert R.judge_model_fault("C6", fallback)[0]


def test_c6_silent_failure_fails():
    silent = R.ModelLoadResult(started=True, fallback=False, diagnostic="onnx: invalid")
    passed, note = R.judge_model_fault("C6", silent)
    assert not passed and "model" in note  # started without a model and without a fallback
    passed, note = R.judge_model_fault("C6", R.ModelLoadResult(started=False, fallback=False, diagnostic=""))
    assert not passed and "diagnostic" in note
    passed, _ = R.judge_model_fault("C6", R.ModelLoadResult(started=True, fallback=True, diagnostic=""))
    assert not passed


def test_unknown_config():
    with pytest.raises(ValueError):
        R.judge_model_fault("C3", R.ModelLoadResult(True, False, ""))
