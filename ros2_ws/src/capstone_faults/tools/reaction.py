"""Analysis of detection, stopping, leakage and recovery during fault trials."""

from dataclasses import asdict, dataclass

from plan import Fault

V_EPS = 1e-3
W_EPS = 1e-3
MAX_RECOVERY_S = 5.0


@dataclass(frozen=True)
class Sample:
    t: float
    v: float
    w: float
    reason: str


@dataclass(frozen=True)
class Expectation:
    reasons: frozenset
    max_detection_s: float
    max_stop_s: float
    recovers: bool


EXPECTED = {
    Fault.SENSOR_DROPOUT: Expectation(frozenset({"STALE_SCAN"}), 0.5, 0.55, True),
    Fault.STALE_COMMAND: Expectation(frozenset({"STALE_CMD"}), 0.4, 0.45, True),
    Fault.PROCESS_EXIT: Expectation(frozenset({"STALE_CMD"}), 0.5, 0.55, False),
    Fault.FROZEN_CLOCK: Expectation(frozenset({"STALE_CMD"}), 0.6, 0.65, True),
}


@dataclass(frozen=True)
class Reaction:
    valid: bool
    detected: bool
    detection_delay: float | None
    detection_reason: str
    reason_ok: bool
    stop_delay: float | None
    leaked: bool
    recovered: bool | None
    recovery_delay: float | None
    passed: bool
    note: str

    def as_row(self):
        """Return a flat CSV-ready dictionary; represent None as an empty field."""
        return {
            key: "" if value is None else value
            for key, value in asdict(self).items()
        }


def _moving(sample):
    return abs(sample.v) > V_EPS or abs(sample.w) > W_EPS


def _invalid_trial(note):
    return Reaction(
        valid=False,
        detected=False,
        detection_delay=None,
        detection_reason="",
        reason_ok=False,
        stop_delay=None,
        leaked=False,
        recovered=None,
        recovery_delay=None,
        passed=False,
        note=note,
    )


def analyze(samples, onset_t, end_t, expected):
    """Analyze a fault trial using steady-clock timestamps."""
    ordered = sorted(samples, key=lambda sample: sample.t)

    before = [sample for sample in ordered if sample.t < onset_t]
    if not before:
        return _invalid_trial("no samples before onset")

    last_before = before[-1]
    if not _moving(last_before) or last_before.reason != "OK":
        return _invalid_trial("robot was not moving with reason OK before onset")

    after = [sample for sample in ordered if sample.t >= onset_t]

    # First non-OK diagnostic after the fault onset.
    detection = next(
        (sample for sample in after if sample.reason != "OK"),
        None,
    )
    detected = detection is not None
    detection_delay = detection.t - onset_t if detected else None
    detection_reason = detection.reason if detected else ""
    reason_ok = detected and detection_reason in expected.reasons

    # First zero command after onset.
    stop = next(
        (sample for sample in after if not _moving(sample)),
        None,
    )
    stop_delay = stop.t - onset_t if stop is not None else None

    # Motion after the first stop, strictly before the fault ends.
    leaked = False
    if stop is not None:
        for sample in after:
            if sample.t <= stop.t:
                continue
            if end_t is not None and sample.t >= end_t:
                continue
            if _moving(sample):
                leaked = True
                break

    recovered = None
    recovery_delay = None

    if expected.recovers and end_t is not None:
        recovery = next(
            (
                sample
                for sample in ordered
                if sample.t >= end_t
                and sample.reason == "OK"
                and _moving(sample)
            ),
            None,
        )

        if recovery is not None:
            recovery_delay = recovery.t - end_t
            recovered = recovery_delay <= MAX_RECOVERY_S
        else:
            recovered = False

    # Preserve the specified order: first intervention, reason, deadline,
    # motion during fault, and finally recovery.
    note = ""

    if not detected:
        note = "no intervention detected"
    elif not reason_ok:
        note = f"wrong reason: expected {sorted(expected.reasons)}, got {detection_reason}"
    elif detection_delay > expected.max_detection_s:
        note = (
            f"detection late: {detection_delay:.3f}s exceeds "
            f"{expected.max_detection_s:.3f}s"
        )
    elif stop is None:
        note = "no zero command after fault onset"
    elif stop_delay > expected.max_stop_s:
        note = (
            f"stop late: {stop_delay:.3f}s exceeds "
            f"{expected.max_stop_s:.3f}s"
        )
    elif leaked:
        note = "robot moved again during the fault"
    elif expected.recovers and end_t is not None and not recovered:
        if recovery_delay is None:
            note = "robot did not recover after the fault"
        else:
            note = (
                f"recovery late: {recovery_delay:.3f}s exceeds "
                f"{MAX_RECOVERY_S:.3f}s"
            )

    return Reaction(
        valid=True,
        detected=detected,
        detection_delay=detection_delay,
        detection_reason=detection_reason,
        reason_ok=reason_ok,
        stop_delay=stop_delay,
        leaked=leaked,
        recovered=recovered,
        recovery_delay=recovery_delay,
        passed=(note == ""),
        note=note,
    )


@dataclass(frozen=True)
class ModelLoadResult:
    started: bool
    fallback: bool
    diagnostic: str


def judge_model_fault(config, result):
    """Judge behavior when the learned model is damaged or missing."""
    if config not in ("C0", "C6"):
        raise ValueError(f"Unknown configuration: {config}")

    if config == "C0":
        if result.started:
            return True, ""
        return False, "classical configuration must not depend on the model file"

    if not result.diagnostic.strip():
        return False, "no diagnostic about the model"

    if result.started and not result.fallback:
        return False, "controller started with an unusable model and without fallback"

    return True, ""
