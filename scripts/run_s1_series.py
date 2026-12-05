"""Run the S1–S4 mission matrix serially in Webots."""
import argparse
import csv
import hashlib
import itertools
import json
import math
import os
from pathlib import Path
import random
import signal
import subprocess
import sys
import time

from s1_s2_report import render

ROOT = Path(__file__).resolve().parents[1]
SCENES = {"original": "1", "test_0": "2"}
PROFILES = [f"C{i}" for i in range(7)]
TERMINAL = {"episode_completed", "episode_failed", "episode_fault", "episode_cancelled"}
CATALOG = ROOT / "ros2_ws/src/capstone_bringup/scenarios/s1/catalog.json"
# The episode budget is simulation time, so results do not depend on the host's real-time factor.
# Real time only guards startup (image build, Webots load) and a frozen simulation.
STARTUP_WALL_S = 900
STALL_WALL_S = 120
HORIZON_MARGIN_SIM_S = 60


def latest_sim_time(directory):
    """Last complete sim_time in physical.csv, written by the simulator plugin."""
    try:
        with (directory / "physical.csv").open("rb") as stream:
            stream.seek(0, os.SEEK_END)
            stream.seek(max(0, stream.tell() - 4096))
            lines = stream.read().decode("utf-8", "replace").splitlines()
    except OSError:
        return None
    # The newest line may still be partial; take the newest one with every column.
    for line in reversed(lines):
        fields = line.split(",")
        if len(fields) != 5:
            continue
        try:
            value = float(fields[0])
        except ValueError:
            continue
        if math.isfinite(value):
            return value
    return None


class EpisodeWatch:
    """Decide when a launch without a terminal mission event must be abandoned."""

    def __init__(self, started):
        self.started = started
        self.sim = None
        self.progress_at = started

    def check(self, now, sim, horizon):
        if sim is not None and (self.sim is None or sim > self.sim):
            self.sim, self.progress_at = sim, now
        if self.sim is None:
            if now - self.started > STARTUP_WALL_S:
                return {"terminal": "wall_timeout", "reason": "simulation time did not start"}
        elif now - self.progress_at > STALL_WALL_S:
            return {"terminal": "wall_timeout", "reason": f"simulation time stalled at {self.sim:.1f} s"}
        elif horizon is not None and self.sim > horizon + HORIZON_MARGIN_SIM_S:
            return {"terminal": "sim_timeout",
                    "reason": f"no terminal mission event by {self.sim:.1f} s simulation time"}
        return None


def episode_horizon(directory):
    try:
        return float(json.loads((directory / "manifest.json").read_text()).get("horizon", 300.0))
    except (OSError, ValueError):
        return None


def mission_result(directory):
    events = directory / "events.csv"
    if not events.is_file():
        return None
    with events.open(newline="") as stream:
        rows = list(csv.DictReader(stream))
    terminal = next((row for row in reversed(rows) if row["event"] in TERMINAL), None)
    if terminal is None:
        return None
    deadlines = {job["id"]: job["due_time"]
                 for job in json.loads((directory / "manifest.json").read_text())["jobs"]}
    delivered = {row["job_id"]: float(row["sim_time"]) for row in rows if row["event"] == "delivered"}
    result = {
        "terminal": terminal["event"],
        "reason": terminal["reason"],
        "elapsed_sim_s": float(terminal["sim_time"]),
        "released": len({row["job_id"] for row in rows if row["event"] == "released"}),
        "delivered": len(delivered),
        "expected_jobs": len(deadlines),
        "on_time": sum(stamp <= deadlines[job_id] for job_id, stamp in delivered.items()),
    }
    disturbance = json.loads((directory / "manifest.json").read_text()).get("disturbance")
    if disturbance:
        result["disturbance"] = disturbance["type"]
    physical = directory / "physical.csv"
    if physical.is_file():
        with physical.open(newline="") as stream:
            samples = list(csv.DictReader(stream))
        if samples:
            result["collision_count"] = int(samples[-1]["collision_count"])
            result["distance_m"] = float(samples[-1]["distance_m"])
    return result


def stop(process):
    if process.poll() is None:
        os.killpg(process.pid, signal.SIGINT)
        try:
            process.wait(timeout=35)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGTERM)
            process.wait(timeout=20)


def run_episode(scene, episode, profile, directory, headless):
    scenario = episode.split("-", 1)[0]
    env = dict(os.environ, SCENE=scene, EPISODE=episode, CONFIG=profile, S1_RUN_DIR=str(directory), S1_PHYSICAL_EVIDENCE="1")
    command = ["bash", "scripts/run_s1.sh"] if headless else ["make", f"scenario-{scenario}-gui"]
    if headless:
        env["SCENARIO"] = scenario.upper()
    process = subprocess.Popen(
        command, cwd=ROOT, env=env, start_new_session=True,
    )
    watch = EpisodeWatch(time.monotonic())
    try:
        while process.poll() is None:
            result = mission_result(directory)
            if result is not None:
                return result
            abandoned = watch.check(time.monotonic(), latest_sim_time(directory), episode_horizon(directory))
            if abandoned is not None:
                return abandoned
            time.sleep(1)
        result = mission_result(directory)
        if result is not None:
            return result
        return {"terminal": "launch_failed", "reason": f"command exit status {process.returncode}"}
    finally:
        stop(process)


def write_json(path, value):
    temporary = path.with_suffix(".tmp")
    temporary.write_text(json.dumps(value, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    temporary.replace(path)


def source_hash():
    digest = hashlib.sha256()
    names = subprocess.check_output(
        ["git", "ls-files", "-z", "--cached", "--others", "--exclude-standard"], cwd=ROOT,
    )
    for name in sorted(set(names.split(b"\0")) - {b""}):
        path = ROOT / os.fsdecode(name)
        if path.is_file():
            digest.update(name + b"\0" + hashlib.sha256(path.read_bytes()).digest())
    return digest.hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True, help="result directory for this series")
    parser.add_argument("--families", nargs="+", choices=("S1", "S2", "S3", "S4"), default=("S1",))
    parser.add_argument("--profiles", nargs="+", choices=PROFILES, default=PROFILES)
    parser.add_argument("--episodes", nargs="+", help="limit to selected episode IDs for a rehearsal")
    parser.add_argument("--no-rviz", action="store_true",
                        help="keep Webots visible but do not open RViz (it competes with Webots for CPU)")
    parser.add_argument("--headless", action="store_true",
                        help="run without windows using the prebuilt simulator and dev images")
    args = parser.parse_args()
    recovery = os.environ.get("PPO_RECOVERY", "0")
    if recovery not in ("0", "1"):
        parser.error("PPO_RECOVERY must be 0 or 1")
    os.environ["PPO_RECOVERY"] = recovery
    if args.no_rviz:
        os.environ["RVIZ"] = "0"
    if len(set(args.profiles)) != len(args.profiles):
        parser.error("duplicate profiles")
    model_hash = None
    if set(args.profiles) & {"C1", "C6"}:
        model = Path(os.environ.get("G1_MODEL", ""))
        if not model.is_file():
            parser.error("C1/C6 require G1_MODEL")
        model_hash = hashlib.sha256(model.read_bytes()).hexdigest()
        os.environ["G1_MODEL"] = str(model.resolve())

    catalog = json.loads(CATALOG.read_text())
    episodes = {Path(entry["path"]).stem: scene
                for layout, scene in SCENES.items() for entry in catalog[layout]["episodes"]}
    s2_catalog = CATALOG.parent.parent / "s2/catalog.json"
    family_catalogs = {family: CATALOG.parent.parent / f"{family.lower()}/catalog.json"
                       for family in ("S2", "S3", "S4")}
    if "S1" not in args.families:
        episodes = {}
    for family, path in family_catalogs.items():
        if family in args.families:
            entries = json.loads(path.read_text())
            episodes.update({Path(entry["path"]).stem: scene
                             for layout, scene in SCENES.items() for entry in entries[layout]})
    if args.episodes and "s1-demo" in args.episodes and "S1" in args.families:
        episodes["s1-demo"] = SCENES["original"]
    selected = args.episodes or list(episodes)
    if len(set(selected)) != len(selected) or any(episode not in episodes for episode in selected):
        parser.error("unknown or repeated episode ID")

    output = args.out.resolve()
    output.mkdir(parents=True, exist_ok=True)
    pairs = list(itertools.product(selected, args.profiles))
    random.Random(1701).shuffle(pairs)
    spec = {
        "revision": subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=ROOT, text=True).strip(),
        "source_tree_sha256": source_hash(),
        "dirty": bool(subprocess.check_output(["git", "status", "--porcelain"], cwd=ROOT)),
        "catalog_sha256": hashlib.sha256(CATALOG.read_bytes()).hexdigest(),
        "s2_catalog_sha256": hashlib.sha256(s2_catalog.read_bytes()).hexdigest() if "S2" in args.families else None,
        **{f"{family.lower()}_catalog_sha256": hashlib.sha256(path.read_bytes()).hexdigest()
           for family, path in family_catalogs.items() if family in args.families and family != "S2"},
        "g1_model_sha256": model_hash,
        "ppo_recovery_enabled": recovery == "1",
        "runs": pairs,
    }
    if "s1-demo" in selected:
        spec["demo_sha256"] = hashlib.sha256((CATALOG.parent / "s1-demo.json").read_bytes()).hexdigest()
    if args.headless:
        spec["headless"] = True
    manifest = output / "series.json"
    if manifest.exists() and json.loads(manifest.read_text()) != json.loads(json.dumps(spec)):
        parser.error("series manifest differs; use a new output directory")
    if not manifest.exists():
        write_json(manifest, spec)

    report = output / "report.md"
    render(output, report)
    failures = 0
    for index, (episode, profile) in enumerate(pairs, 1):
        label = f"{episode}-{profile}"
        run = output / label
        outcome = output / f"{label}.json"
        if outcome.exists():
            result = json.loads(outcome.read_text())
        elif run.exists():
            parser.error(f"incomplete prior launch at {run}; preserve it and use a new output directory")
        else:
            print(f"[{index}/{len(pairs)}] {label}", flush=True)
            started = time.monotonic()
            result = run_episode(episodes[episode], episode, profile, run, args.headless)
            result["elapsed_wall_s"] = round(time.monotonic() - started, 3)
            blockage = run / "blockage.csv"
            if blockage.is_file():
                with blockage.open(newline="") as stream:
                    samples = list(csv.DictReader(stream))
                closed = [row for row in samples if row["closed"] == "1"]
                if closed:
                    result["barrier_closed_sim_s"] = float(closed[0]["sim_time"])
                    result["robot_barrier_distance_at_closure_m"] = float(
                        closed[0]["tiago_barrier_distance_m"])
                    result["min_robot_barrier_distance_m"] = min(
                        float(row["tiago_barrier_distance_m"]) for row in closed)
                result["barrier_contact_samples"] = sum(int(row["barrier_contact"]) for row in samples)
            crossing = run / "crossing.csv"
            if crossing.is_file():
                with crossing.open(newline="") as stream:
                    samples = list(csv.DictReader(stream))
                result["obstacle_contact_samples"] = sum(
                    int(row["obstacle_contact"]) for row in samples
                )
                # README, S2: the scene must actually bring the box to the robot.
                if samples:
                    result["min_robot_obstacle_distance_m"] = min(math.hypot(
                        float(row["obstacle_world_x"]) - float(row["tiago_world_x"]),
                        float(row["obstacle_world_y"]) - float(row["tiago_world_y"]))
                        for row in samples)
            write_json(outcome, result)
            render(output, report)
        print(f"{label}: {result['terminal']} ({result.get('delivered', '—')}/{result.get('expected_jobs', 6)})", flush=True)
        failures += result["terminal"] != "episode_completed"
    print(f"Completed missions: {len(pairs) - failures}/{len(pairs)}", flush=True)
    return int(bool(failures))


if __name__ == "__main__":
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        sys.exit(130)
