#!/usr/bin/env python3
"""Compare two G3 simulation runs (C0 classical vs C3 learned) produced by scripts/run_g3_demo.sh.

Parses mission events (events.csv), Webots crossing evidence (crossing.csv), and G3 planning
diagnostics (diagnostics.yaml) when present, and writes a Markdown + CSV comparison table.
"""

import argparse
import csv
import re
from pathlib import Path


def parse_events(path: Path) -> dict:
    info = {
        "terminal": "missing",
        "delivered": 0,
        "released": 0,
        "on_time": 0,
        "elapsed_sim_s": "",
    }
    if not path.is_file():
        return info
    with path.open(newline="", encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    if not rows:
        return info
    max_t = 0.0
    for r in rows:
        ev = (r.get("event") or r.get("type") or "").strip()
        try:
            t = float(r.get("sim_time_s") or r.get("time_s") or r.get("t") or 0.0)
            if t > max_t:
                max_t = t
        except ValueError:
            pass
        if ev in ("job_released", "released"):
            info["released"] += 1
        elif ev in ("job_delivered", "delivered", "job_completed"):
            info["delivered"] += 1
            if str(r.get("on_time", "")).lower() in ("1", "true", "yes"):
                info["on_time"] += 1
        elif ev in ("episode_completed", "timeout", "collision", "abort", "failed"):
            info["terminal"] = ev
    if info["terminal"] == "missing":
        info["terminal"] = rows[-1].get("event") or rows[-1].get("type") or "unknown"
    info["elapsed_sim_s"] = f"{max_t:.2f}"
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
    # Find the last block mentioning planning_node / capstone_planning
    blocks = re.split(r"(?=^---$)", text, flags=re.MULTILINE)
    planning_blocks = [b for b in blocks if "planning" in b and ("requests" in b or "method" in b)]
    if not planning_blocks:
        return keys
    last = planning_blocks[-1]
    kv_re = re.compile(r"key:\s*['\"]?([a-zA-Z0-9_]+)['\"]?\s*\n\s*value:\s*['\"]?([^\n'\"]+)['\"]?")
    found = dict(kv_re.findall(last))
    for k in list(keys.keys()):
        if k in found:
            keys[k] = found[k].strip()
    return keys


def summarize(run_dir: Path, label: str) -> dict:
    ev = parse_events(run_dir / "events.csv")
    diag = parse_planning_diagnostics(run_dir / "diagnostics.yaml")
    return {
        "run": label,
        "dir": str(run_dir),
        "terminal": ev["terminal"],
        "delivered": ev["delivered"],
        "released": ev["released"],
        "on_time": ev["on_time"],
        "elapsed_sim_s": ev["elapsed_sim_s"],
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
        "run", "terminal", "delivered", "released", "on_time", "elapsed_sim_s",
        "obstacle_contacts", "method", "requests", "succeeded",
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
        "| Конфигурация | Итог | Доставки | В срок | Время сим., с | Контакты | Запросы / успехи G3 | p50 / p95 / p99, мс | Deadline misses | Replans (blocked) | Fallbacks |",
        "|---|---|---:|---:|---:|---:|---|---:|---:|---:|---:|",
    ]
    for r in rows:
        md_lines.append(
            f"| {r['run']} | {r['terminal']} | {r['delivered']}/{r['released']} | {r['on_time']} | "
            f"{r['elapsed_sim_s'] or '—'} | {r['obstacle_contacts']} | "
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
