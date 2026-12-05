"""Plan of the G4 fault suite: 5 faults x 5 repeats x 2 configurations."""

import csv
import hashlib
import io
import random
import sys
from dataclasses import dataclass, fields
from enum import Enum


class Fault(str, Enum):
    SENSOR_DROPOUT = "sensor_dropout"
    STALE_COMMAND = "stale_command"
    BROKEN_MODEL = "broken_model"
    PROCESS_EXIT = "process_exit"
    FROZEN_CLOCK = "frozen_clock"


CONFIGS = ("C0", "C6")
REPEATS = 5
SUITE_SEED = 7
SCENARIO_SEED_BASE = 7000
ONSET_WINDOW = (5.0, 25.0)

DURATION = {
    Fault.SENSOR_DROPOUT: 2.0,
    Fault.STALE_COMMAND: 2.0,
    Fault.BROKEN_MODEL: None,
    Fault.PROCESS_EXIT: None,
    Fault.FROZEN_CLOCK: 3.0,
}


@dataclass(frozen=True)
class Trial:
    trial_id: str
    config: str
    fault: Fault
    repeat: int
    scenario_seed: int
    onset_s: float
    duration_s: float | None
    variant: str


COLUMNS = [f.name for f in fields(Trial)]


def draw_onset(suite_seed, fault, repeat):
    """Deterministic onset in ONSET_WINDOW, rounded to 0.1 s."""
    if fault == Fault.BROKEN_MODEL:
        return 0.0

    rng = random.Random(f"{suite_seed}/{fault.value}/{repeat}")
    return round(rng.uniform(*ONSET_WINDOW), 1)


def variant_of(fault, repeat):
    """Only STALE_COMMAND has drop/replay variants."""
    if fault == Fault.STALE_COMMAND:
        return "drop" if repeat % 2 == 0 else "replay"
    if fault == Fault.BROKEN_MODEL:
        return "truncate" if repeat % 2 == 0 else "remove"
    return ""


def make_plan(suite_seed=SUITE_SEED, repeats=REPEATS):
    """Build all trials, interleaved by repeat, fault and configuration."""
    if repeats < 1:
        raise ValueError("repeats must be at least 1")

    trials = []

    for repeat in range(repeats):
        for fault in Fault:
            onset_s = draw_onset(suite_seed, fault, repeat)
            duration_s = DURATION[fault]
            variant = variant_of(fault, repeat)
            scenario_seed = SCENARIO_SEED_BASE + repeat

            for config in CONFIGS:
                trials.append(
                    Trial(
                        trial_id=f"{config}-{fault.value}-{repeat}",
                        config=config,
                        fault=fault,
                        repeat=repeat,
                        scenario_seed=scenario_seed,
                        onset_s=onset_s,
                        duration_s=duration_s,
                        variant=variant,
                    )
                )

    return trials


def manifest_text(trials):
    """Serialize trials as deterministic CSV text."""
    stream = io.StringIO(newline="")
    writer = csv.writer(stream, lineterminator="\n")
    writer.writerow(COLUMNS)

    for trial in trials:
        row = []
        for column in COLUMNS:
            value = getattr(trial, column)
            if isinstance(value, Fault):
                value = value.value
            elif value is None:
                value = ""
            row.append(value)

        writer.writerow(row)

    return stream.getvalue()


def manifest_digest(trials):
    """Return SHA-256 hex digest of the exact manifest CSV text."""
    return hashlib.sha256(manifest_text(trials).encode("utf-8")).hexdigest()


def write_manifest(trials, path):
    with open(path, "w", newline="", encoding="utf-8") as file:
        file.write(manifest_text(trials))


def read_manifest(path):
    """Read CSV manifest and restore Trial objects with correct field types."""
    trials = []

    with open(path, "r", newline="", encoding="utf-8") as file:
        reader = csv.DictReader(file)

        if reader.fieldnames != COLUMNS:
            raise ValueError(
                f"Invalid manifest columns: expected {COLUMNS}, "
                f"got {reader.fieldnames}"
            )

        for row in reader:
            duration = row["duration_s"]

            trials.append(
                Trial(
                    trial_id=row["trial_id"],
                    config=row["config"],
                    fault=Fault(row["fault"]),
                    repeat=int(row["repeat"]),
                    scenario_seed=int(row["scenario_seed"]),
                    onset_s=float(row["onset_s"]),
                    duration_s=float(duration) if duration else None,
                    variant=row["variant"],
                )
            )

    return trials


if __name__ == "__main__":
    plan = make_plan()
    output_path = sys.argv[1] if len(sys.argv) > 1 else "faults_manifest.csv"
    write_manifest(plan, output_path)
    print(f"{len(plan)} trials, sha256 {manifest_digest(plan)}")
