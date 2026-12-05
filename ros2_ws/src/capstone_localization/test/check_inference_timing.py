"""Измерять только выполненные вызовы MLP; отдельно проверять режимы без вызова модели."""
import csv
import math
import os
from pathlib import Path
import subprocess
import sys
import tempfile


def check(executable):
    with tempfile.TemporaryDirectory(prefix="g1-inference-") as directory:
        root = Path(directory)
        cells = [100 if x in (0, 29) or y in (0, 19) else 0
                 for y in range(20) for x in range(30)]
        (root / "map.txt").write_text("30 20 0.1 0 0 0\n" + " ".join(map(str, cells)))
        points = []
        for i in range(360):
            angle = i * 2 * math.pi / 360
            c, s = math.cos(angle), math.sin(angle)
            distance = min(1.4 / abs(c) if abs(c) > 1e-8 else 1e9,
                           .9 / abs(s) if abs(s) > 1e-8 else 1e9)
            points.extend((distance * c, distance * s))
        (root / "events.txt").write_text("W 0 0 0 0 0\nS 0 360 " + " ".join(map(str, points)) + "\n")
        (root / "valid.model").write_text("G1_MLP_V1\n" + "0\n" * 91)
        overflow = [0.0] * 91
        for i in range(8):
            overflow[i * 8 + 7] = 1.0
        for output in range(3):
            for hidden in range(8):
                overflow[64 + output * 9 + hidden] = 1e308
        (root / "overflow.model").write_text("G1_MLP_V1\n" + "\n".join(map(str, overflow)))

        for label, method, model, attempted, fallback in (
                ("fixed", "classical", "missing.model", False, False),
                ("valid", "learned", "valid.model", True, False),
                ("overflow", "learned", "overflow.model", True, True),
                ("missing", "learned", "missing.model", False, True)):
            timing = root / (label + "-inference.csv")
            output = root / (label + ".csv")
            result = subprocess.run([executable, str(root / "map.txt"), str(root / "events.txt"),
                                     str(output), method, str(root / model), "1.54", "1.03", ".02", "1"],
                                    env={**os.environ, "G1_INFERENCE_TIMING_OUTPUT": str(timing)},
                                    capture_output=True, text=True)
            assert result.returncode == 0, (label, result.stderr)
            assert timing.is_file(), f"{label}: missing separate inference timing output"
            with timing.open() as stream:
                records = list(csv.DictReader(stream))
            with output.open() as stream:
                estimates = list(csv.DictReader(stream))
            scan = next(row for row in estimates if row["kind"] == "S")
            assert scan["accepted"] == "1", (label, scan)
            assert (scan["fallback"] == "1") == fallback, (label, scan)
            assert len(records) == int(attempted), (label, records)
            if attempted:
                row = records[0]
                assert set(row) == {"stamp", "duration_us", "accepted", "fallback"}, row
                assert float(row["stamp"]) == 0
                assert math.isfinite(float(row["duration_us"])) and float(row["duration_us"]) >= 0
                assert row["accepted"] == "1"
                assert (row["fallback"] == "1") == fallback
            for name in ("rx", "ry", "ryaw", "p00", "p11", "p22"):
                assert math.isfinite(float(scan[name])) and float(scan[name]) > 0, (label, name)
        print("PASS separate inference timing: fixed, valid, nonfinite-output fallback, missing model")


if __name__ == "__main__":
    check(sys.argv[1])
