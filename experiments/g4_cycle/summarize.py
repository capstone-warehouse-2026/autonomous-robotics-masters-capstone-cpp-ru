import csv
import math
import sys
from pathlib import Path

root = Path(sys.argv[1])
summary = []
for profile in ("C0", "C4"):
    directory = root / ("s1-original-02-" + profile)
    with (directory / "events.csv").open() as f:
        goals = sum("navigation_succeeded" in row for row in csv.reader(f))
    csv_path = directory / "g4-performance.csv.cycle.csv"
    data = csv_path.read_bytes()
    if data and not data.endswith(b"\n"):
        data, _, tail = data.rpartition(b"\n")
        print(f"{profile}: исключена незавершённая последняя строка ({len(tail)} байт)")
    reader = csv.DictReader(data.decode("utf-8").splitlines())
    expected = ["tick", "sim_time", "cycle_ms", "start_gap_ms", "period_ms", "v", "w"]
    if reader.fieldnames != expected:
        raise SystemExit(f"{csv_path}: неожиданный заголовок {reader.fieldnames}")
    rows = []
    for line, row in enumerate(reader, start=2):
        if None in row or any(row[key] in (None, "") for key in expected):
            raise SystemExit(f"{csv_path}:{line}: неполная строка {row}")
        rows.append(row)
    if not rows or not goals:
        raise SystemExit(f"{profile}: missing working samples or successful navigation")
    times = sorted(float(r["cycle_ms"]) for r in rows)
    if not all(math.isfinite(x) and x >= 0 for x in times):
        raise SystemExit(f"{profile}: invalid latency")
    ticks = [int(r["tick"]) for r in rows]
    if any(b <= a for a, b in zip(ticks, ticks[1:])):
        raise SystemExit(f"{profile}: invalid tick ordering")
    periods = {float(r["period_ms"]) for r in rows}
    if len(periods) != 1 or not all(math.isfinite(x) and x > 0 for x in periods):
        raise SystemExit(f"{profile}: invalid period")
    period = periods.pop()
    gaps = [float(r["start_gap_ms"]) for r in rows]
    if not all(math.isfinite(x) and x >= 0 for x in gaps):
        raise SystemExit(f"{profile}: invalid timer gaps")
    moving = sum(abs(float(r["v"])) + abs(float(r["w"])) > 0.0001 for r in rows)
    if not moving:
        raise SystemExit(f"{profile}: no nonzero commands")
    summary.append([profile, goals, len(rows), moving, period,
                    times[math.ceil(.95*len(times))-1], times[math.ceil(.99*len(times))-1],
                    times[-1], sum(t > period for t in times), max(gaps),
                    sum(g >= 2*period for g in gaps)])
with (root / "cycle_summary.csv").open("w", newline="") as f:
    writer = csv.writer(f)
    writer.writerow("profile,successful_legs,working_ticks,nonzero_ticks,period_ms,p95_ms,p99_ms,max_ms,over_period,max_start_gap_ms,gaps_at_least_two_periods".split(","))
    writer.writerows(summary)
    for row in summary:
        print(*row, sep=",")
