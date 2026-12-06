#!/usr/bin/env python3
"""Execute the immutable G4 fault manifest and persist steady-clock traces.

Use scripts/run_system_faults.py (make system-faults) for fresh Webots and G1–G5
per trial. External shell hooks remain available for custom simulator setups.
"""

import argparse
import csv
import json
import os
import pathlib
import signal
import subprocess
import sys
import threading
import time

import plan
import reaction
from managed_runtime import RosRecorder, atomic_json, bridge_request
from plan import Fault

DEFAULT_MANIFEST = pathlib.Path(__file__).resolve().parent / "faults_manifest.csv"
SAMPLE_COLUMNS = ["t", "v", "w", "reason"]
RESULT_COLUMNS = plan.COLUMNS + [
    "valid", "detected", "detection_delay", "detection_reason", "reason_ok",
    "stop_delay", "leaked", "recovered", "recovery_delay", "passed", "note",
    "injection", "expected_reaction", "expected_detection_deadline_s", "expected_stop_deadline_s",
    "actual_onset_steady_s", "fault_end_steady_s", "model_started", "model_fallback", "model_diagnostic",
]


def verify_manifest_digest(path, trials):
    """Verify the committed sidecar when present; never silently run a changed schedule."""
    sidecar = pathlib.Path(path).with_suffix(".sha256")
    if not sidecar.exists():
        return plan.manifest_digest(trials)
    expected = sidecar.read_text(encoding="utf-8").split()[0]
    actual = plan.manifest_digest(trials)
    if expected != actual:
        raise ValueError(f"manifest SHA-256 mismatch: expected {expected}, got {actual}")
    return actual


def select(trials, args):
    return [t for t in trials
            if (args.config is None or t.config == args.config)
            and (args.fault is None or t.fault.value == args.fault)
            and (args.repeat is None or t.repeat == args.repeat)]


def finished(results_path):
    if not results_path.exists():
        return set()
    with open(results_path, newline="", encoding="utf-8") as f:
        return {row["trial_id"] for row in csv.DictReader(f)}


def append_result(results_path, row):
    exists = results_path.exists()
    with open(results_path, "a", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=RESULT_COLUMNS, extrasaction="ignore")
        if not exists:
            writer.writeheader()
        writer.writerow(row)


def write_samples(path, samples):
    with open(path, "w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow(SAMPLE_COLUMNS)
        writer.writerows((s.t, s.v, s.w, s.reason) for s in samples)


def _hook(name, required=True, **values):
    template = os.environ.get(name, "").strip()
    if not template:
        if required:
            raise RuntimeError(f"required integration hook {name} is not set")
        return None
    command = template.format_map({k: str(v) for k, v in values.items()})
    subprocess.run(command, shell=True, check=True, executable="/bin/bash", timeout=60)
    return command


def _launch_stack(trial, model_path=None, managed_dir=None):
    cmd = ["ros2", "launch", "capstone_faults", "fault_trial.launch.py",
           f"profile:={trial.config}"]
    if managed_dir is not None:
        cmd.extend([f"manifest:={managed_dir / 'mission.json'}",
                    f"event_log:={managed_dir / 'mission-events.csv'}"])
    else:
        manifest = os.environ.get("CAPSTONE_FAULT_MISSION_MANIFEST")
        if manifest:
            cmd.append(f"manifest:={manifest}")
    if model_path:
        cmd.append(f"g4_model_path:={model_path}")
    return subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                            text=True, bufsize=1, start_new_session=True)


def _launch_output(process, lines):
    if process.stdout is None:
        return
    for line in process.stdout:
        lines.append(line.rstrip())


def _terminate_stack(process, reader):
    if process is not None:
        # Stop the whole launch process group, not only its parent. The managed
        # Docker worker is also removed by the host, even on an interrupted trial.
        for sig, timeout in ((signal.SIGINT, 8), (signal.SIGTERM, 3), (signal.SIGKILL, 2)):
            try:
                os.killpg(process.pid, sig)
            except ProcessLookupError:
                break
            try:
                process.wait(timeout=timeout)
            except subprocess.TimeoutExpired:
                continue
            # A normally exiting ROS launch has already stopped its children.
            if reader is not None:
                reader.join(timeout=1)
                if reader.is_alive():
                    continue
            break
        if process.poll() is None:
            raise RuntimeError("could not terminate fault launch")
    if reader is not None:
        reader.join(timeout=2)


def _model_diagnostic(lines, damaged_path):
    """Require an actual load/shape error at the exact damaged G4 path."""
    path = str(damaged_path)
    return "\n".join(line for line in lines if path in line and any(
        marker in line for marker in ("cannot load the model", "the model must have one input and one output",
                                      "expected float input")))


def _control_exited(lines):
    return any("control_node" in line and "process has died" in line for line in lines)


def _node_names():
    result = subprocess.run(["ros2", "node", "list", "--no-daemon"], capture_output=True,
                            text=True, timeout=10)
    return set(result.stdout.splitlines()) if result.returncode == 0 else set()


def _wait_stack_ready(timeout=30.0):
    required = {"/control", "/safety_monitor", "/fault_injector", "/mission"}
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if required.issubset(_node_names()):
            return True
        time.sleep(0.25)
    return False


def apply_fault(trial, recorder=None, managed_dir=None):
    """Return the injection description and a monotonic request/acknowledgment bracket."""
    before = time.monotonic()
    if trial.fault == Fault.SENSOR_DROPOUT:
        if managed_dir is not None:
            before, after = recorder.set_injector("scan_dropout", True)
        else:
            subprocess.run(["ros2", "param", "set", "/fault_injector", "scan_dropout", "true"],
                           check=True, timeout=10)
            after = time.monotonic()
        return "scan_dropout=true", before, after
    if trial.fault == Fault.STALE_COMMAND:
        if managed_dir is not None:
            before, after = recorder.set_injector("cmd_mode", trial.variant)
        else:
            subprocess.run(["ros2", "param", "set", "/fault_injector", "cmd_mode", trial.variant],
                           check=True, timeout=10)
            after = time.monotonic()
        return f"cmd_mode={trial.variant}", before, after
    if trial.fault == Fault.PROCESS_EXIT:
        # The managed worker is an isolated container containing one G4 process.
        pids = []
        for entry in pathlib.Path("/proc").iterdir():
            if not entry.name.isdigit():
                continue
            try:
                if (entry / "comm").read_text().strip() == "control_node":
                    pids.append(int(entry.name))
            except (FileNotFoundError, ProcessLookupError, PermissionError):
                continue
        if len(pids) != 1:
            raise RuntimeError(f"expected exactly one control_node process, found {len(pids)}")
        before = time.monotonic()
        os.kill(pids[0], signal.SIGKILL)
        return f"SIGKILL control_node pid={pids[0]}", before, time.monotonic()
    if trial.fault == Fault.FROZEN_CLOCK:
        if managed_dir is not None:
            before, after = bridge_request(managed_dir, "pause")
            return "docker pause (Webots and its /clock publisher)", before, after
        command = _hook("CAPSTONE_FAULT_PAUSE_CLOCK_CMD", trial_id=trial.trial_id,
                        duration=trial.duration_s, seed=trial.scenario_seed, config=trial.config)
        return f"pause_clock: {command}", before, time.monotonic()
    raise ValueError(f"unsupported timed fault: {trial.fault}")


def end_fault(trial, recorder=None, managed_dir=None):
    before = time.monotonic()
    if trial.fault == Fault.SENSOR_DROPOUT:
        if managed_dir is not None:
            return recorder.set_injector("scan_dropout", False)
        subprocess.run(["ros2", "param", "set", "/fault_injector", "scan_dropout", "false"],
                       check=True, timeout=10)
    elif trial.fault == Fault.STALE_COMMAND:
        if managed_dir is not None:
            return recorder.set_injector("cmd_mode", "forward")
        subprocess.run(["ros2", "param", "set", "/fault_injector", "cmd_mode", "forward"],
                       check=True, timeout=10)
    elif trial.fault == Fault.FROZEN_CLOCK:
        if managed_dir is not None:
            return bridge_request(managed_dir, "resume")
        _hook("CAPSTONE_FAULT_RESUME_CLOCK_CMD", trial_id=trial.trial_id,
              duration=trial.duration_s, seed=trial.scenario_seed, config=trial.config)
    return before, time.monotonic()


def _save_launch_log(directory, output_lines):
    if directory is not None:
        (directory / "autonomy.log").write_text("\n".join(output_lines) + "\n", encoding="utf-8")


def _model_trial(trial, output_lines, managed_dir=None):
    """Start the real profile with an isolated damaged model; never edit the original."""
    import tempfile
    import shutil
    source = pathlib.Path(subprocess.check_output(
        ["ros2", "pkg", "prefix", "--share", "capstone_control"], text=True,
        timeout=10).strip()) / "models/ppo_policy.onnx"
    if not source.is_file():
        raise RuntimeError(f"installed PPO model not found: {source}")
    with tempfile.TemporaryDirectory(prefix="g4-broken-model-") as temporary:
        damaged = pathlib.Path(temporary) / "ppo_policy.onnx"
        shutil.copy2(source, damaged)
        if trial.variant == "truncate":
            damaged.write_bytes(b"not-a-valid-onnx-model")
        elif trial.variant == "remove":
            damaged.unlink()
        else:
            raise ValueError(f"unknown broken-model variant {trial.variant}")
        model_injection_time = time.monotonic()
        recorder = process = reader = None
        try:
            recorder = RosRecorder()
            process = _launch_stack(trial, str(damaged), managed_dir)
            reader = threading.Thread(target=_launch_output, args=(process, output_lines), daemon=True)
            reader.start()
            # Node discovery alone is insufficient: construction may still fail.
            # For C6 require a G4-specific exception and actual process exit.
            deadline = time.monotonic() + 60.0
            started = False
            diagnostic = ""
            while time.monotonic() < deadline:
                started = recorder.control.server_is_ready()
                diagnostic = _model_diagnostic(output_lines, damaged)
                if started:
                    if trial.config == "C0" and managed_dir is not None:
                        recorder.wait_ready(trial, process)
                        recorder.write_readiness(managed_dir)
                    break
                if diagnostic and _control_exited(output_lines):
                    break
                if process.poll() is not None:
                    break
                time.sleep(0.05)
            refused = bool(diagnostic and _control_exited(output_lines) and not started)
            result = reaction.ModelLoadResult(started=started, fallback=False, diagnostic=diagnostic)
            passed, note = reaction.judge_model_fault(trial.config, result)
            if trial.config == "C6" and not refused:
                passed = False
                note = note or "G4 startup refusal not confirmed"
            return [], {"valid": bool(started or refused), "detected": bool(diagnostic), "detection_delay": "",
                        "detection_reason": "MODEL_LOAD" if diagnostic else "",
                        "reason_ok": (not diagnostic if trial.config == "C0" else bool(diagnostic)),
                        "stop_delay": "", "leaked": False, "recovered": "", "recovery_delay": "",
                        "passed": passed, "note": note or "model fault handled", "injection": trial.variant,
                        "expected_reaction": "C0: model not required; C6: diagnostic + startup refusal/fallback",
                        "expected_detection_deadline_s": "", "expected_stop_deadline_s": "",
                        "actual_onset_steady_s": model_injection_time, "fault_end_steady_s": "",
                        "model_started": started, "model_fallback": False, "model_diagnostic": diagnostic}
        finally:
            try:
                _terminate_stack(process, reader)
            finally:
                _save_launch_log(managed_dir, output_lines)
                if recorder is not None:
                    try:
                        if managed_dir is not None:
                            recorder.write_evidence(managed_dir)
                    finally:
                        recorder.close()


def failure_row(trial, exc, injection="", onset_t=None, end_t=None):
    expected = reaction.EXPECTED.get(trial.fault)
    return {"valid": False, "detected": False, "detection_delay": "",
            "detection_reason": "", "reason_ok": False, "stop_delay": "",
            "leaked": False, "recovered": "", "recovery_delay": "",
            "passed": False, "note": f"runner error: {type(exc).__name__}: {exc}",
            "injection": injection,
            "expected_reaction": (";".join(sorted(expected.reasons)) if expected else
                                  "C0: model not required; C6: diagnostic + startup refusal/fallback"),
            "expected_detection_deadline_s": expected.max_detection_s if expected else "",
            "expected_stop_deadline_s": expected.max_stop_s if expected else "",
            "actual_onset_steady_s": onset_t if onset_t is not None else "",
            "fault_end_steady_s": end_t if end_t is not None else ""}


def manifest_row(trial):
    return {k: getattr(trial, k).value if isinstance(getattr(trial, k), Fault)
            else getattr(trial, k) for k in plan.COLUMNS}


def run_trial(trial, managed_dir=None):
    """Run one manifest trial; never convert setup or cleanup failures into PASS."""
    launch = recorder = reader = None
    output_lines = []
    mission_started = False
    onset_t = end_t = None
    injection = ""
    fault_active = False
    result_row = None
    timing = {}
    try:
        if managed_dir is None:
            _hook("CAPSTONE_FAULT_RESET_CMD", seed=trial.scenario_seed, config=trial.config,
                  trial_id=trial.trial_id)
        else:
            managed_dir = pathlib.Path(managed_dir)
            manifest = json.loads((managed_dir / "mission.json").read_text(encoding="utf-8"))
            if (manifest.get("episode_id"), manifest.get("scenario_seed")) != (trial.trial_id, trial.scenario_seed):
                raise RuntimeError("managed mission manifest identity mismatch")
        if trial.fault == Fault.BROKEN_MODEL:
            return _model_trial(trial, output_lines, managed_dir)
        recorder = RosRecorder()
        launch = _launch_stack(trial, managed_dir=managed_dir)
        reader = threading.Thread(target=_launch_output, args=(launch, output_lines), daemon=True)
        reader.start()
        if managed_dir is not None:
            recorder.wait_ready(trial, launch)
            recorder.write_readiness(managed_dir)
            mission_started = True  # even if the response is lost, cancel/verify on exit
            mission_start = recorder.start_mission(trial, launch)
        else:
            if not _wait_stack_ready():
                raise RuntimeError("fault stack did not become ready")
            if not os.environ.get("CAPSTONE_FAULT_STOP_MISSION_CMD", "").strip():
                raise RuntimeError("CAPSTONE_FAULT_STOP_MISSION_CMD is required before starting a mission")
            mission_started = True
            _hook("CAPSTONE_FAULT_START_MISSION_CMD", seed=trial.scenario_seed, config=trial.config,
                  trial_id=trial.trial_id)
            mission_start = time.monotonic()
        timing["mission_start_ack"] = mission_start
        timing["scheduled_onset"] = mission_start + trial.onset_s
        # Do not shift the immutable onset to a convenient observed movement.
        while time.monotonic() < timing["scheduled_onset"]:
            if launch.poll() is not None:
                raise RuntimeError("bringup exited before fault onset")
            time.sleep(min(0.01, max(0.0, timing["scheduled_onset"] - time.monotonic())))
        fault_active = trial.duration_s is not None
        injection, onset_t, onset_ack = apply_fault(trial, recorder, managed_dir)
        timing.update(onset_request=onset_t, onset_ack=onset_ack)
        if trial.duration_s is not None:
            release_at = onset_ack + trial.duration_s
            frozen_stamp = None
            if trial.fault == Fault.FROZEN_CLOCK and managed_dir is not None:
                time.sleep(0.2)  # drain in-flight DDS messages from before docker pause
                frozen_stamp = recorder.clock_stamp()
                if frozen_stamp is None:
                    raise RuntimeError("no clock evidence at frozen-clock onset")
                timing["frozen_clock_stamp"] = frozen_stamp
            time.sleep(max(0.0, release_at - time.monotonic()))
            if frozen_stamp is not None and recorder.clock_stamp() != frozen_stamp:
                raise RuntimeError("/clock advanced during requested freeze")
            end_t, end_ack = end_fault(trial, recorder, managed_dir)
            fault_active = False
            timing.update(release_request=end_t, release_ack=end_ack)
            if frozen_stamp is not None:
                recorder._wait(lambda: (recorder.clock_stamp() or 0.0) > frozen_stamp,
                               5.0, "advancing /clock after resume", launch)
                timing["resumed_clock_stamp"] = recorder.clock_stamp()
            time.sleep(max(0.0, end_ack + reaction.MAX_RECOVERY_S + 1.0 - time.monotonic()))
        else:
            time.sleep(10.0)
            if trial.fault == Fault.PROCESS_EXIT and not _control_exited(output_lines):
                raise RuntimeError("G4 process exit was not confirmed by the launch log")
        if launch.poll() is not None:
            raise RuntimeError("bringup exited during trial")
        samples = recorder.snapshot()
        expected = reaction.EXPECTED[trial.fault]
        row = reaction.analyze(samples, onset_t, end_t, expected).as_row()
        row.update(injection=injection, expected_reaction=";".join(sorted(expected.reasons)),
                   expected_detection_deadline_s=expected.max_detection_s,
                   expected_stop_deadline_s=expected.max_stop_s,
                   actual_onset_steady_s=onset_t,
                   fault_end_steady_s=end_t if end_t is not None else "")
        result_row = row
        return samples, row
    except Exception as exc:
        samples = recorder.snapshot() if recorder else []
        result_row = failure_row(trial, exc, injection, onset_t, end_t)
        return samples, result_row
    finally:
        def cleanup_failure(message, exc):
            if result_row is not None:
                result_row["passed"] = False
                result_row["valid"] = False
                result_row["note"] = (str(result_row.get("note", "")) + f"; {message}: {exc}").strip("; ")
            print(f"ERROR: {trial.trial_id}: {message}: {exc}", file=sys.stderr)
        if fault_active:
            try:
                end_fault(trial, recorder, managed_dir)
            except Exception as exc:
                cleanup_failure("fault reset failed", exc)
        if mission_started:
            try:
                if managed_dir is not None:
                    timing["mission_stop_state"] = recorder.stop_mission()
                    timing["mission_stop_confirmed"] = time.monotonic()
                else:
                    _hook("CAPSTONE_FAULT_STOP_MISSION_CMD", seed=trial.scenario_seed,
                          config=trial.config, trial_id=trial.trial_id)
            except Exception as exc:
                cleanup_failure("mission stop failed", exc)
        if recorder:
            try:
                if managed_dir is not None:
                    recorder.write_evidence(managed_dir)
                    atomic_json(managed_dir / "timing.json", timing)
            except Exception as exc:
                cleanup_failure("evidence write failed", exc)
            finally:
                try:
                    recorder.close()
                except Exception as exc:
                    cleanup_failure("recorder shutdown failed", exc)
        if launch:
            try:
                _terminate_stack(launch, reader)
                _save_launch_log(managed_dir, output_lines)
            except Exception as exc:
                cleanup_failure("launch shutdown failed", exc)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--manifest", type=pathlib.Path, default=DEFAULT_MANIFEST)
    parser.add_argument("--config", choices=plan.CONFIGS)
    parser.add_argument("--fault", choices=[f.value for f in Fault])
    parser.add_argument("--repeat", type=int)
    parser.add_argument("--out", type=pathlib.Path, default=pathlib.Path("faults"))
    parser.add_argument("--list", action="store_true")
    parser.add_argument("--managed-dir", type=pathlib.Path, help=argparse.SUPPRESS)
    args = parser.parse_args()
    manifest = plan.read_manifest(args.manifest)
    digest = verify_manifest_digest(args.manifest, manifest)
    trials = select(manifest, args)
    print(f"manifest sha256 {digest}, {len(trials)} of {len(manifest)} trials selected")
    if args.list:
        for t in trials:
            print(f"{t.trial_id:28s} seed {t.scenario_seed}  onset {t.onset_s:5.1f} s  duration {t.duration_s}  {t.variant}")
        return
    if args.managed_dir is not None and len(trials) != 1:
        parser.error("managed worker requires exactly one trial")
    args.out.mkdir(parents=True, exist_ok=True)
    results = args.out / "results.csv"
    done = finished(results)
    for trial in trials:
        if trial.trial_id in done:
            print(f"{trial.trial_id}: already recorded; skipping")
            continue
        samples, row = run_trial(trial, args.managed_dir)
        write_samples(args.out / f"{trial.trial_id}.csv", samples)
        append_result(results, {**manifest_row(trial), **row})
        print(f"{trial.trial_id}: {'PASS' if row.get('passed') else 'FAIL'} {row.get('note', '')}")


if __name__ == "__main__":
    main()
