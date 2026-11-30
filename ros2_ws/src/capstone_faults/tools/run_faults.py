#!/usr/bin/env python3
"""Execute the G4 fault manifest and persist raw steady-clock traces.

The simulator/G5 mission lifecycle is intentionally supplied by explicit shell hooks:
CAPSTONE_FAULT_RESET_CMD, CAPSTONE_FAULT_START_MISSION_CMD and
CAPSTONE_FAULT_STOP_MISSION_CMD. Commands may use {seed}, {config}, {trial_id}.
Frozen-clock trials additionally require CAPSTONE_FAULT_PAUSE_CLOCK_CMD and
CAPSTONE_FAULT_RESUME_CLOCK_CMD. This avoids pretending that publishing a second
/clock or killing an arbitrary Webots process is a valid clock-freeze mechanism.
"""

import argparse
import csv
import os
import pathlib
import signal
import subprocess
import sys
import threading
import time

import plan
import reaction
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
    subprocess.run(command, shell=True, check=True, executable="/bin/bash")
    return command


def _config_methods(config):
    return {"C0": ("classical", "classical", "classical", "classical"),
            "C6": ("learned", "learned", "learned", "learned")}[config]


def _launch_stack(trial, model_path=None):
    g1, g2, g3, g4 = _config_methods(trial.config)
    cmd = ["ros2", "launch", "capstone_faults", "fault_trial.launch.py",
           f"g1_method:={g1}", f"g2_method:={g2}", f"g3_method:={g3}", f"g4_method:={g4}", "g5_method:=classical"]
    if model_path:
        cmd.append(f"g4_model_path:={model_path}")
    return subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                            text=True, bufsize=1, start_new_session=True)


def _launch_output(process, lines, stop_event):
    if process.stdout is None:
        return
    for line in process.stdout:
        lines.append(line.rstrip())
        if stop_event.is_set():
            break


def _model_diagnostic(lines, damaged_path):
    """Require the exact damaged G4 path; unrelated component/model errors must not pass."""
    path = str(damaged_path)
    return "\n".join(line for line in lines if path in line)


def _node_names():
    result = subprocess.run(["ros2", "node", "list"], capture_output=True, text=True)
    return set(result.stdout.splitlines()) if result.returncode == 0 else set()


def _wait_control_node(timeout=30.0, output_lines=None):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if "/control" in _node_names():
            return True
        # A model-construction exception is emitted before the ROS node is registered.
        if output_lines is not None and any("/g4-broken-model-" in line for line in output_lines):
            time.sleep(0.5)  # allow the launch logger to flush the complete exception
            return False
        time.sleep(0.25)
    return False


def _wait_stack_ready(timeout=30.0):
    required = {"/control", "/safety_monitor", "/fault_injector", "/mission"}
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if required.issubset(_node_names()):
            return True
        time.sleep(0.25)
    return False


class RosRecorder:
    """Record monitor output and diagnostics with host monotonic timestamps."""
    def __init__(self):
        try:
            import rclpy
            from geometry_msgs.msg import TwistStamped
            from diagnostic_msgs.msg import DiagnosticArray
        except ImportError as exc:
            raise RuntimeError("ROS 2 Python packages (rclpy, geometry_msgs, diagnostic_msgs) are required") from exc
        self.rclpy = rclpy
        self.rclpy.init(args=None)
        self.node = rclpy.create_node("g4_fault_recorder", enable_rosout=False)
        self.samples = []
        self.reason = "UNKNOWN"
        self.lock = threading.Lock()
        self.node.create_subscription(TwistStamped, "/cmd_vel", self._cmd, 10)
        self.node.create_subscription(DiagnosticArray, "/diagnostics", self._diag, 10)
        self.thread = threading.Thread(target=self.rclpy.spin, args=(self.node,), daemon=True)
        self.thread.start()

    def _cmd(self, msg):
        now = time.monotonic()
        with self.lock:
            self.samples.append(reaction.Sample(now, float(msg.twist.linear.x),
                                                float(msg.twist.angular.z), self.reason))

    def _diag(self, msg):
        for status in msg.status:
            if status.name == "capstone_safety/safety_monitor":
                with self.lock:
                    self.reason = status.message or "UNKNOWN"

    def snapshot(self):
        with self.lock:
            return list(self.samples)

    def close(self):
        self.rclpy.shutdown()
        self.thread.join(timeout=2.0)


def apply_fault(trial):
    """Apply one fault. Returns an auditable description of the injected action."""
    if trial.fault == Fault.SENSOR_DROPOUT:
        subprocess.run(["ros2", "param", "set", "/fault_injector", "scan_dropout", "true"], check=True)
        return "scan_dropout=true"
    if trial.fault == Fault.STALE_COMMAND:
        subprocess.run(["ros2", "param", "set", "/fault_injector", "cmd_mode", trial.variant], check=True)
        return f"cmd_mode={trial.variant}"
    if trial.fault == Fault.PROCESS_EXIT:
        # Executable name is exact: do not match or kill the launch, monitor, or simulator.
        result = subprocess.run(["pkill", "-KILL", "-x", "control_node"], check=False)
        if result.returncode != 0:
            raise RuntimeError("could not SIGKILL the exact control_node process")
        return "SIGKILL control_node"
    if trial.fault == Fault.FROZEN_CLOCK:
        command = _hook("CAPSTONE_FAULT_PAUSE_CLOCK_CMD", trial_id=trial.trial_id,
                        duration=trial.duration_s, seed=trial.scenario_seed)
        return f"pause_clock: {command}"
    raise ValueError(f"unsupported timed fault: {trial.fault}")


def end_fault(trial):
    if trial.fault == Fault.SENSOR_DROPOUT:
        subprocess.run(["ros2", "param", "set", "/fault_injector", "scan_dropout", "false"], check=True)
    elif trial.fault == Fault.STALE_COMMAND:
        subprocess.run(["ros2", "param", "set", "/fault_injector", "cmd_mode", "forward"], check=True)
    elif trial.fault == Fault.FROZEN_CLOCK:
        _hook("CAPSTONE_FAULT_RESUME_CLOCK_CMD", trial_id=trial.trial_id,
              duration=trial.duration_s, seed=trial.scenario_seed)


def _model_trial(trial, output_lines):
    """Damage an isolated copy of the model, launch C0/C6, then restore by deleting the temp copy."""
    import tempfile
    import shutil
    source = pathlib.Path(subprocess.check_output(
        ["ros2", "pkg", "prefix", "--share", "capstone_control"], text=True).strip()) / "models/ppo_policy.onnx"
    if not source.is_file():
        raise RuntimeError(f"installed PPO model not found: {source}")
    temp = tempfile.TemporaryDirectory(prefix="g4-broken-model-")
    damaged = pathlib.Path(temp.name) / "ppo_policy.onnx"
    shutil.copy2(source, damaged)
    if trial.config == "C6":
        if trial.variant == "truncate":
            damaged.write_bytes(b"not-a-valid-onnx-model")
        elif trial.variant == "remove":
            damaged.unlink()
        else:
            raise ValueError(f"unknown broken-model variant {trial.variant}")
    else:
        # C0 must not load this file at all; still pass the damaged path to catch accidental learned loading.
        damaged.write_bytes(b"not-a-valid-onnx-model")
    model_injection_time = time.monotonic()
    process = _launch_stack(trial, str(damaged))
    stop = threading.Event()
    reader = threading.Thread(target=_launch_output, args=(process, output_lines, stop), daemon=True)
    reader.start()
    try:
        started = _wait_control_node(timeout=30.0, output_lines=output_lines)
        time.sleep(1.0)
        diagnostic = _model_diagnostic(output_lines, damaged)
        result = reaction.ModelLoadResult(started=started, fallback=False, diagnostic=diagnostic)
        passed, note = reaction.judge_model_fault(trial.config, result)
        return [], {"valid": True, "detected": bool(diagnostic), "detection_delay": "",
                    "detection_reason": "MODEL_LOAD", "reason_ok": bool(diagnostic),
                    "stop_delay": "", "leaked": False, "recovered": "", "recovery_delay": "",
                    "passed": passed, "note": note or "model fault handled", "injection": trial.variant,
                    "expected_reaction": "C0: model not required; C6: diagnostic + startup refusal/fallback",
                    "expected_detection_deadline_s": "", "expected_stop_deadline_s": "",
                    "actual_onset_steady_s": model_injection_time, "fault_end_steady_s": "",
                    "model_started": started, "model_fallback": False, "model_diagnostic": diagnostic}
    finally:
        stop.set()
        if process.poll() is None:
            os.killpg(process.pid, signal.SIGTERM)
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
        reader.join(timeout=2)
        temp.cleanup()


def run_trial(trial):
    """Run one manifest trial; any setup/runtime exception is recorded as a failed trial."""
    launch = None
    recorder = None
    output_lines = []
    output_stop = threading.Event()
    reader = None
    mission_started = False
    onset_t = None
    end_t = None
    injection = ""
    fault_active = False
    result_row = None
    try:
        _hook("CAPSTONE_FAULT_RESET_CMD", seed=trial.scenario_seed, config=trial.config,
              trial_id=trial.trial_id)
        if trial.fault == Fault.BROKEN_MODEL:
            return _model_trial(trial, output_lines)
        launch = _launch_stack(trial)
        reader = threading.Thread(target=_launch_output, args=(launch, output_lines, output_stop), daemon=True)
        reader.start()
        if not _wait_stack_ready():
            raise RuntimeError("/control, /safety_monitor and /fault_injector did not all become ready")
        recorder = RosRecorder()
        if not os.environ.get("CAPSTONE_FAULT_STOP_MISSION_CMD", "").strip():
            raise RuntimeError("CAPSTONE_FAULT_STOP_MISSION_CMD is required before starting a mission")
        _hook("CAPSTONE_FAULT_START_MISSION_CMD", seed=trial.scenario_seed, config=trial.config,
              trial_id=trial.trial_id)
        mission_started = True
        mission_start = time.monotonic()
        # The onset remains the immutable manifest value; do not shift it to a convenient observed moment.
        while time.monotonic() - mission_start < trial.onset_s:
            if launch.poll() is not None:
                raise RuntimeError("bringup exited before fault onset")
            time.sleep(0.01)
        injection = apply_fault(trial)
        fault_active = True
        onset_t = time.monotonic()  # timestamp after the injection command has taken effect
        if trial.duration_s is not None:
            time.sleep(trial.duration_s)
            end_fault(trial)
            fault_active = False
            end_t = time.monotonic()
            time.sleep(reaction.MAX_RECOVERY_S + 1.0)
        else:
            time.sleep(10.0)
        samples = recorder.snapshot()
        result = reaction.analyze(samples, onset_t, end_t, reaction.EXPECTED[trial.fault])
        row = result.as_row()
        expected = reaction.EXPECTED[trial.fault]
        row["injection"] = injection
        row["expected_reaction"] = ";".join(sorted(expected.reasons))
        row["expected_detection_deadline_s"] = expected.max_detection_s
        row["expected_stop_deadline_s"] = expected.max_stop_s
        row["actual_onset_steady_s"] = onset_t
        row["fault_end_steady_s"] = end_t if end_t is not None else ""
        result_row = row
        return samples, row
    except Exception as exc:  # failures must remain visible in results.csv
        samples = recorder.snapshot() if recorder else []
        result_row = {"valid": False, "detected": False, "detection_delay": "",
                      "detection_reason": "", "reason_ok": False, "stop_delay": "",
                      "leaked": False, "recovered": "", "recovery_delay": "",
                      "passed": False, "note": f"runner error: {type(exc).__name__}: {exc}",
                      "injection": injection,
                      "expected_reaction": ("C0: model not required; C6: diagnostic + startup refusal/fallback"
                                            if trial.fault == Fault.BROKEN_MODEL else
                                            ";".join(sorted(reaction.EXPECTED[trial.fault].reasons))),
                      "expected_detection_deadline_s": ("" if trial.fault == Fault.BROKEN_MODEL else
                                                         reaction.EXPECTED[trial.fault].max_detection_s),
                      "expected_stop_deadline_s": ("" if trial.fault == Fault.BROKEN_MODEL else
                                                   reaction.EXPECTED[trial.fault].max_stop_s),
                      "actual_onset_steady_s": onset_t if onset_t is not None else "",
                      "fault_end_steady_s": end_t if end_t is not None else ""}
        return samples, result_row
    finally:
        if fault_active:
            try:
                end_fault(trial)
            except Exception as cleanup_error:
                if result_row is not None:
                    result_row["passed"] = False
                    result_row["note"] = (str(result_row.get("note", "")) +
                                           f"; fault reset failed: {cleanup_error}").strip("; ")
                print(f"ERROR: fault reset failed for {trial.trial_id}: {cleanup_error}", file=sys.stderr)
        if mission_started:
            try:
                _hook("CAPSTONE_FAULT_STOP_MISSION_CMD", seed=trial.scenario_seed,
                      config=trial.config, trial_id=trial.trial_id)
            except Exception as cleanup_error:
                if result_row is not None:
                    result_row["passed"] = False
                    result_row["note"] = (str(result_row.get("note", "")) +
                                           f"; mission stop hook failed: {cleanup_error}").strip("; ")
                print(f"ERROR: mission stop hook failed for {trial.trial_id}: {cleanup_error}", file=sys.stderr)
        if recorder:
            try:
                recorder.close()
            except Exception as cleanup_error:
                print(f"WARNING: recorder shutdown failed for {trial.trial_id}: {cleanup_error}", file=sys.stderr)
        if launch and launch.poll() is None:
            output_stop.set()
            os.killpg(launch.pid, signal.SIGTERM)
            try:
                launch.wait(timeout=8)
            except subprocess.TimeoutExpired:
                os.killpg(launch.pid, signal.SIGKILL)
        if reader:
            output_stop.set()
            reader.join(timeout=2)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--manifest", type=pathlib.Path, default=DEFAULT_MANIFEST)
    parser.add_argument("--config", choices=plan.CONFIGS)
    parser.add_argument("--fault", choices=[f.value for f in Fault])
    parser.add_argument("--repeat", type=int)
    parser.add_argument("--out", type=pathlib.Path, default=pathlib.Path("faults"))
    parser.add_argument("--list", action="store_true")
    args = parser.parse_args()
    manifest = plan.read_manifest(args.manifest)
    digest = verify_manifest_digest(args.manifest, manifest)
    trials = select(manifest, args)
    print(f"manifest sha256 {digest}, {len(trials)} of {len(manifest)} trials selected")
    if args.list:
        for t in trials:
            print(f"{t.trial_id:28s} seed {t.scenario_seed}  onset {t.onset_s:5.1f} s  duration {t.duration_s}  {t.variant}")
        return
    args.out.mkdir(parents=True, exist_ok=True)
    results = args.out / "results.csv"
    done = finished(results)
    for trial in trials:
        if trial.trial_id in done:
            print(f"{trial.trial_id}: already recorded; skipping")
            continue
        samples, row = run_trial(trial)
        write_samples(args.out / f"{trial.trial_id}.csv", samples)
        manifest_row = {k: getattr(trial, k).value if isinstance(getattr(trial, k), Fault)
                        else getattr(trial, k) for k in plan.COLUMNS}
        append_result(results, {**manifest_row, **row})
        print(f"{trial.trial_id}: {'PASS' if row.get('passed') else 'FAIL'} {row.get('note', '')}")


if __name__ == "__main__":
    main()
