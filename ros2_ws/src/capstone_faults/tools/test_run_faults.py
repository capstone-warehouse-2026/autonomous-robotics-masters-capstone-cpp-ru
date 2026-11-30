"""Tests for deterministic selection and failure-safe runner helpers."""

import csv
import types

import pytest

import run_faults as runner
import plan
from plan import Fault


def test_select_filters_without_changing_manifest_order():
    trials = plan.make_plan()
    args = types.SimpleNamespace(config="C6", fault="stale_command", repeat=3)
    selected = runner.select(trials, args)
    assert len(selected) == 1
    assert selected[0].trial_id == "C6-stale_command-3"
    assert selected[0].variant == "replay"


def test_finished_is_resumable(tmp_path):
    path = tmp_path / "results.csv"
    assert runner.finished(path) == set()
    runner.append_result(path, {"trial_id": "C0-sensor_dropout-0", "passed": False})
    assert runner.finished(path) == {"C0-sensor_dropout-0"}


def test_manifest_rows_are_not_lost_when_a_trial_fails(tmp_path, monkeypatch):
    trial = plan.make_plan()[0]
    out = tmp_path / "faults"
    out.mkdir()
    samples, row = [], {"valid": False, "passed": False, "note": "runner error"}
    runner.write_samples(out / f"{trial.trial_id}.csv", samples)
    manifest_row = {k: getattr(trial, k).value if isinstance(getattr(trial, k), Fault)
                    else getattr(trial, k) for k in plan.COLUMNS}
    runner.append_result(out / "results.csv", {**manifest_row, **row})
    with (out / "results.csv").open(newline="", encoding="utf-8") as f:
        saved = next(csv.DictReader(f))
    assert saved["trial_id"] == trial.trial_id
    assert saved["passed"] == "False"
    assert saved["note"] == "runner error"
    # Subsequent result variants (e.g. broken-model diagnostics) fit the same schema.
    runner.append_result(out / "results.csv", {"trial_id": "C6-broken_model-0", "passed": True,
                                                "model_started": False, "model_diagnostic": "ONNX invalid"})
    with (out / "results.csv").open(newline="", encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    assert rows[1]["model_diagnostic"] == "ONNX invalid"


def test_required_hook_fails_closed(monkeypatch):
    monkeypatch.delenv("CAPSTONE_FAULT_RESET_CMD", raising=False)
    with pytest.raises(RuntimeError, match="CAPSTONE_FAULT_RESET_CMD"):
        runner._hook("CAPSTONE_FAULT_RESET_CMD", seed=7000)


def test_hook_formats_trial_fields_and_preserves_ros_empty_request(monkeypatch):
    captured = {}

    def fake_run(command, **kwargs):
        captured["command"] = command
        captured["kwargs"] = kwargs
        return None

    monkeypatch.setenv(
        "CAPSTONE_FAULT_START_MISSION_CMD",
        "ros2 param set /mission scenario_seed {seed} && "
        "ros2 service call /mission/start std_srvs/srv/Trigger '{{}}'",
    )
    monkeypatch.setattr(runner.subprocess, "run", fake_run)
    runner._hook("CAPSTONE_FAULT_START_MISSION_CMD", seed=7000, trial_id="C0-sensor_dropout-0")
    assert captured["command"] == (
        "ros2 param set /mission scenario_seed 7000 && "
        "ros2 service call /mission/start std_srvs/srv/Trigger '{}'"
    )
    assert captured["kwargs"]["check"] is True


def test_config_methods_are_exactly_c0_and_c6():
    assert runner._config_methods("C0") == ("classical",) * 4
    assert runner._config_methods("C6") == ("learned",) * 4
    with pytest.raises(KeyError):
        runner._config_methods("C3")


def test_manifest_digest_sidecar_detects_edits(tmp_path):
    trials = plan.make_plan()
    manifest = tmp_path / "faults_manifest.csv"
    plan.write_manifest(trials, manifest)
    sidecar = manifest.with_suffix(".sha256")
    sidecar.write_text(plan.manifest_digest(trials) + "  faults_manifest.csv\n", encoding="utf-8")
    assert runner.verify_manifest_digest(manifest, trials) == plan.manifest_digest(trials)
    sidecar.write_text("0" * 64 + "  faults_manifest.csv\n", encoding="utf-8")
    with pytest.raises(ValueError, match="SHA-256 mismatch"):
        runner.verify_manifest_digest(manifest, trials)


def test_model_diagnostic_ignores_unrelated_bringup_errors():
    damaged = "/tmp/g4-broken-model-123/ppo_policy.onnx"
    assert runner._model_diagnostic(["planner model failed", "safety monitor stopped"], damaged) == ""
    assert damaged in runner._model_diagnostic(
        [f"cannot load the model {damaged}: ONNX invalid"], damaged)
