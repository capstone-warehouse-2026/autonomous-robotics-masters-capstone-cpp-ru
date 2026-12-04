#!/usr/bin/env python3
"""Compare two G3 simulation runs (C0 classical vs C3 learned) produced by scripts/run_g3_demo.sh.

Parses mission events (events.csv + manifest.json), physical telemetry (physical.csv),
Webots crossing evidence (crossing.csv), and G3 planning diagnostics (diagnostics.yaml),
then writes a Markdown + CSV comparison table.
"""

import argparse
import csv
import json
import re
from pathlib import Path

TERMINAL = {"episode_completed", "episode_failed", "episode_fault", "episode_cancelled"}


def parse_events(run_dir: Path) -> dict:
    info = {
        "terminal": "missing",
        "reason": "",
        "delivered": 0,
        "released": 0,
        "on_time": 0,
        "elapsed_sim_s": "",
        "collision_count": "—",
        "distance_m": "—",
    }
    events_path = run_dir / "events.csv"
    if events_path.is_file():
        with events_path.open(newline="", encoding="utf-8") as f:
            rows = list(csv.DictReader(f))
        if rows:
            deadlines = {}
            manifest_path = run_dir / "manifest.json"
            if manifest_path.is_file():
                try:
                    data = json.loads(manifest_path.read_text(encoding="utf-8"))
                    deadlines = {j["id"]: float(j["due_time"]) for j in data.get("jobs", [])}
                except (OSError, KeyError, ValueError):
                    pass

            released_ids = set()
            delivered_map = {}
            max_t = 0.0
            for r in rows:
                ev = (r.get("event") or "").strip()
                jid = (r.get("job_id") or "").strip()
                try:
                    t = float(r.get("sim_time") or r.get("sim_time_s") or 0.0)
                    if t > max_t:
                        max_t = t
                except ValueError:
                    t = 0.0
                if ev in ("released", "job_released") and jid:
                    released_ids.add(jid)
                elif ev in ("delivered", "job_delivered", "job_completed") and jid:
                    delivered_map[jid] = t
                elif ev in TERMINAL:
                    info["terminal"] = ev
                    info["reason"] = (r.get("reason") or "").strip()
                    info["elapsed_sim_s"] = f"{t:.2f}"

            info["released"] = len(released_ids)
            info["delivered"] = len(delivered_map)
            if deadlines:
                info["on_time"] = sum(
                    1 for jid, t in delivered_map.items() if jid in deadlines and t <= deadlines[jid]
                )
            if not info["elapsed_sim_s"]:
                info["elapsed_sim_s"] = f"{max_t:.2f}"
            if info["terminal"] == "missing":
                info["terminal"] = (rows[-1].get("event") or "unknown").strip()

    phys_path = run_dir / "physical.csv"
    if phys_path.is_file():
        with phys_path.open(newline="", encoding="utf-8") as f:
            samples = list(csv.DictReader(f))
        if samples:
            last = samples[-1]
            if "collision_count" in last:
                info["collision_count"] = str(int(last["collision_count"]))
            if "distance_m" in last:
                info["distance_m"] = f"{float(last['distance_m']):.2f}"
    return info


def parse_crossing(path: Path) -> str:
    if not path.is_file():
        return "—"
    with path.open(newline="", encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    contacts = sum(int(r.get("obstacle_contact", 0) or 0) for r in rows)
    return str(contacts)


def parse_planning_diagnostics(path: Path) -> dict:
    """Extract the last planning diagnostic key-value block from diagnostics.yaml."""
    keys = {
        "method": "—",
        "requests": "—",
        "succeeded": "—",
        "latency_p50_ms": "—",
        "latency_p95_ms": "—",
        "latency_p99_ms": "—",
        "deadline_misses": "—",
        "path_blocked_events": "—",
        "learned_fallbacks": "—",
    }
    if not path.is_file():
        return keys
    text = path.read_text(encoding="utf-8", errors="ignore")
    blocks = re.split(r"(?=^---$)", text, flags=re.MULTILINE)
    planning_blocks = [b for b in blocks if "planning" in b and ("requests" in b or "method" in b)]
    if not planning_blocks:
        return keys
    # Extract specifically the planning status section from the last block
    last = planning_blocks[-1]
    status_sections = re.split(r"(?=- level:)", last)
    target = next((s for s in reversed(status_sections) if "planning" in s and "requests" in s), last)
    kv_re = re.compile(r"key:\s*['\"]?([a-zA-Z0-9_]+)['\"]?\s*\n\s*value:\s*['\"]?([^\n'\"]+)['\"]?")
    found = dict(kv_re.findall(target))
    # Map possible diagnostic key aliases from planning_node.cpp
    alias = {
        "latency_p50_ms": ("latency_ms_p50", "latency_p50_ms", "p50_ms", "planning_ms_p50"),
        "latency_p95_ms": ("latency_ms_p95", "latency_p95_ms", "p95_ms", "planning_ms_p95"),
        "latency_p99_ms": ("latency_ms_p99", "latency_p99_ms", "p99_ms", "planning_ms_p99"),
        "succeeded": ("successes", "succeeded", "success"),
        "requests": ("requests", "total_requests"),
    }
    for k in list(keys.keys()):
        raw = None
        if k in found:
            raw = found[k].strip()
        elif k in alias:
            for alt in alias[k]:
                if alt in found:
                    raw = found[alt].strip()
                    break
        if raw is not None:
            if k.startswith("latency_"):
                try:
                    raw = f"{float(raw):.2f}"
                except ValueError:
                    pass
            keys[k] = raw
    return keys


def summarize(run_dir: Path, label: str) -> dict:
    ev = parse_events(run_dir)
    diag = parse_planning_diagnostics(run_dir / "diagnostics.yaml")
    return {
        "run": label,
        "dir": str(run_dir),
        **ev,
        "obstacle_contacts": parse_crossing(run_dir / "crossing.csv"),
        **diag,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--classical", type=Path, required=True, help="Directory of C0 (classical) run")
    parser.add_argument("--learned", type=Path, required=True, help="Directory of C3 (learned) run")
    parser.add_argument("--out-md", type=Path, required=True)
    parser.add_argument("--out-csv", type=Path, required=True)
    args = parser.parse_args()

    rows = [
        summarize(args.classical, "C0 (G3: classical A*)"),
        summarize(args.learned, "C3 (G3: learned CNN + A*)"),
    ]

    fields = [
        "run", "terminal", "reason", "delivered", "released", "on_time", "elapsed_sim_s",
        "distance_m", "collision_count", "obstacle_contacts", "method", "requests", "succeeded",
        "latency_p50_ms", "latency_p95_ms", "latency_p99_ms",
        "deadline_misses", "path_blocked_events", "learned_fallbacks",
    ]
    args.out_csv.parent.mkdir(parents=True, exist_ok=True)
    with args.out_csv.open("w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=fields, extrasaction="ignore")
        w.writeheader()
        w.writerows(rows)

    md_lines = [
        "# Сравнение двух симуляций G3: классический (C0) vs нейросетевой (C3) планировщик",
        "",
        "| Конфигурация | Итог | Доставки | В срок | Время сим., с | Дистанция, м | Столкн. / конт. | Запросы / успехи G3 | p50 / p95 / p99, мс | Deadline misses | Replans | Fallbacks |",
        "|---|---|---:|---:|---:|---:|---:|---|---:|---:|---:|---:|",
    ]
    for r in rows:
        md_lines.append(
            f"| {r['run']} | {r['terminal']} | {r['delivered']}/{r['released']} | {r['on_time']} | "
            f"{r['elapsed_sim_s'] or '—'} | {r['distance_m']} | {r['collision_count']} / {r['obstacle_contacts']} | "
            f"{r['requests']} / {r['succeeded']} | "
            f"{r['latency_p50_ms']} / {r['latency_p95_ms']} / {r['latency_p99_ms']} | "
            f"{r['deadline_misses']} | {r['path_blocked_events']} | {r['learned_fallbacks']} |"
        )
    md = "\n".join(md_lines) + "\n"
    args.out_md.write_text(md, encoding="utf-8")
    print(md)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
