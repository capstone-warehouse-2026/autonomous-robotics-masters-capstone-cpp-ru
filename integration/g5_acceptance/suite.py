#!/usr/bin/env python3
"""Validate frozen inputs and completeness; primary metrics/CI are computed in C++."""
import argparse
import collections
import csv
import hashlib
import json
import math
import os
from pathlib import Path
import platform
import shutil
import subprocess
from datetime import datetime, timezone

FAMILIES = ("low", "high", "bottleneck", "blocked", "unequal")
METHODS = ("classical", "seed0", "seed1", "seed2", "ablation0", "ablation1", "ablation2")
ROOT = Path(__file__).resolve().parents[2]


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def write(path, data):
    path.write_text(json.dumps(data, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")


def validate(root):
    base = root / "ml/mission/scenarios"
    catalog = json.loads((base / "manifest.json").read_text())["scenarios"]
    declared = set()
    layouts = collections.defaultdict(set)
    tests = []
    for item in catalog:
        rel = Path(item["path"])
        if rel.is_absolute() or ".." in rel.parts or str(rel) in declared:
            raise ValueError(f"unsafe/duplicate scenario path: {rel}")
        declared.add(str(rel))
        path = base / rel
        if sha(path) != item["sha256"]:
            raise ValueError(f"scenario checksum mismatch: {rel}")
        scene = json.loads(path.read_text())
        if scene["split"] != item["split"]:
            raise ValueError(f"split mismatch: {rel}")
        layouts[scene["split"]].add(scene["layout_id"])
        if item["split"] == "test":
            tests.append(scene)
    if any(layouts[a] & layouts[b] for a, b in
           [("train", "validation"), ("train", "test"), ("validation", "test")]):
        raise ValueError("layouts overlap between splits")
    if len(layouts["train"]) < 3 or len(layouts["validation"]) < 1 or len(layouts["test"]) != 2:
        raise ValueError("expected >=3 train, >=1 validation and exactly 2 frozen test layouts")
    actual = {"test/" + p.name for p in (base / "test").glob("*.json")}
    expected = {p for p in declared if p.startswith("test/")}
    if actual != expected or list((base / "test").glob("*.yaml")):
        raise ValueError("test directory differs from the frozen manifest")
    ids = set()
    coverage = collections.Counter()
    for scene in tests:
        ident, family, seed = scene["episode_id"], scene["family"], scene["scenario_seed"]
        if ident != f"test_{family}_{seed}" or ident in ids or family not in FAMILIES:
            raise ValueError(f"unexpected/duplicate episode: {ident}")
        if seed not in range(2000, 2020) or scene["horizon"] != 300:
            raise ValueError(f"unexpected seed/horizon: {ident}")
        if any(job["release_time"] > 180 for job in scene["jobs"]):
            raise ValueError(f"late arrivals outside finite suite: {ident}")
        ids.add(ident)
        coverage[family, scene["layout_id"]] += 1
    if len(tests) != 100 or any(coverage[f, layout] != 10 for f in FAMILIES for layout in layouts["test"]):
        raise ValueError("expected 5 families x 20 episodes, balanced 10+10 across test layouts")
    models = root / "ros2_ws/src/capstone_mission/models"
    card = json.loads((models / "model_card.json").read_text())
    required = {f"dqn{suffix}_seed_{seed}.json" for suffix in ("", "_no_congestion") for seed in range(3)}
    if set(card["all_model_sha256"]) != required:
        raise ValueError("expected three trained models and three trained ablations")
    for name in sorted(required):
        if sha(models / name) != card["all_model_sha256"][name]:
            raise ValueError(f"model checksum mismatch: {name}")
    return {"scope": "isolated_dispatch_tables", "test_episodes": 100,
            "methods": list(METHODS), "expected_rows": 700,
            "families": list(FAMILIES), "test_layouts": sorted(layouts["test"]),
            "scenario_manifest_sha256": sha(base / "manifest.json"),
            "model_sha256": card["all_model_sha256"]}


def fingerprint(root):
    files = {}
    for directory in ("ros2_ws/src/capstone_mission", "ros2_ws/src/capstone_benchmark",
                      "ml/mission/scenarios", "integration/g5_acceptance"):
        for path in sorted((root / directory).rglob("*")):
            if path.is_file() and "__pycache__" not in path.parts:
                files[str(path.relative_to(root))] = sha(path)
    return files


def validate_rows(rows):
    expected = {(f"test_{family}_{seed}", method) for family in FAMILIES
                for seed in range(2000, 2020) for method in METHODS}
    seen = set()
    for row in rows:
        key = row["episode_id"], row["method"]
        if key not in expected or key in seen:
            raise ValueError(f"unexpected or duplicate result: {key}")
        if row["family"] not in FAMILIES or not key[0].startswith(f"test_{row['family']}_"):
            raise ValueError(f"family mismatch: {key}")
        if float(row["fallbacks"]) != 0:
            raise ValueError(f"learned evaluation contains fallback: {key}")
        for name in ("released", "delivered", "on_time", "unfinished", "elapsed_sim_s"):
            value = float(row[name])
            if not math.isfinite(value) or value < 0:
                raise ValueError(f"invalid metric {name}: {key}")
        released, delivered, on_time = (int(row[k]) for k in ("released", "delivered", "on_time"))
        if not 0 <= on_time <= delivered <= released or int(row["unfinished"]) != released - delivered:
            raise ValueError(f"inconsistent job counts: {key}")
        if not math.isclose(float(row["on_time_fraction"]), on_time / released if released else 0,
                            rel_tol=1e-8, abs_tol=1e-10):
            raise ValueError(f"on-time denominator does not include all released jobs: {key}")
        if not delivered and row["distance_per_job_m"] != "NA":
            raise ValueError(f"zero-delivery distance/job must be NA: {key}")
        seen.add(key)
    if seen != expected:
        raise ValueError(f"incomplete comparison: missing {len(expected - seen)} paired rows")
    return len(seen)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, default=ROOT)
    parser.add_argument("command", choices=("validate", "fingerprint", "record", "verify"))
    parser.add_argument("output", nargs="?", type=Path)
    args = parser.parse_args()
    if args.command == "fingerprint":
        print(json.dumps(fingerprint(args.root), sort_keys=True, indent=2))
        return
    checked = validate(args.root)
    if args.command == "validate":
        print("PASS: 100 frozen scenarios, 5 families, disjoint layouts, 6 model hashes")
        return
    if args.output is None:
        parser.error("record/verify require output directory")
    if args.command == "record":
        checked.update({"code_commit": os.getenv("G5_CODE_COMMIT", "unrecorded"),
                        "dirty": os.getenv("G5_CODE_DIRTY", "true") != "false",
                        "runtime": os.getenv("G5_RUNTIME", "native_development"),
                        "docker_image_id": os.getenv("G5_IMAGE_ID", "not_available"),
                        "start_utc": datetime.now(timezone.utc).isoformat(),
                        "platform": platform.platform(), "logical_cpus": os.cpu_count(),
                        "source_sha256": fingerprint(args.root)})
        cpu = Path("/proc/cpuinfo")
        if cpu.exists():
            checked["cpu"] = next((line.split(":", 1)[1].strip() for line in cpu.read_text().splitlines()
                                   if line.startswith("model name")), "unrecorded")
        binaries = Path(os.getenv("G5_BIN", "/opt/g5-build"))
        checked["binary_sha256"] = {p.name: sha(p) for p in (binaries / "dispatch_benchmark",
                                                            binaries / "aggregate_dispatch")}
        write(args.output / "provenance.json", checked)
        deps = args.root / "dependency-versions.txt"
        if deps.exists():
            shutil.copyfile(deps, args.output / deps.name)
        else:
            result = subprocess.run(["c++", "--version"], capture_output=True, text=True, check=True)
            (args.output / "dependency-versions.txt").write_text(result.stdout)
        return
    with (args.output / "metrics.csv").open(newline="") as stream:
        count = validate_rows(list(csv.DictReader(stream)))
    with (args.output / "summary.csv").open(newline="") as stream:
        summary = list(csv.DictReader(stream))
    if len(summary) != 35 or {(r["family"], r["method"]) for r in summary} != set(
            (f, m) for f in FAMILIES for m in METHODS) or any(int(r["n"]) != 20 for r in summary):
        raise ValueError("C++ aggregate is incomplete")
    if not (args.output / "summary_all_metrics.csv").is_file():
        raise ValueError("missing C++ aggregate of secondary metrics")
    write(args.output / "acceptance.json", {"complete": True, "rows": count,
          "scope": "component_only_not_Webots_or_system_acceptance",
          "end_utc": datetime.now(timezone.utc).isoformat(),
          "metric_files_sha256": {name: sha(args.output / name) for name in
              ("metrics.csv", "events.csv", "summary.csv", "summary_all_metrics.csv")}})
    print("PASS: complete paired matrix; no hidden fallback; job denominators verified")


if __name__ == "__main__":
    main()
