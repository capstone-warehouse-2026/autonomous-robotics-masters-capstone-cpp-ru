"""Specification tests of the fault suite plan (plan.py)."""

import pytest

import plan
from plan import Fault


def test_fifty_trials():
    # 5 faults x 5 repeats x 2 configurations (README: Обязательные испытания отказов).
    trials = plan.make_plan()
    assert len(trials) == 50
    assert {t.fault for t in trials} == set(Fault)
    assert {t.config for t in trials} == {"C0", "C6"}


def test_five_repeats_of_every_fault_and_config():
    trials = plan.make_plan()
    for config in plan.CONFIGS:
        for fault in Fault:
            repeats = sorted(t.repeat for t in trials if t.config == config and t.fault == fault)
            assert repeats == [0, 1, 2, 3, 4], (config, fault)


def test_trial_ids_are_unique_and_readable():
    trials = plan.make_plan()
    ids = [t.trial_id for t in trials]
    assert len(set(ids)) == len(ids)
    assert "C6-sensor_dropout-2" in ids


def test_configurations_are_paired():
    # The same scene, onset and variant in C0 and C6: the difference between them is the method, not luck.
    trials = plan.make_plan()
    for fault in Fault:
        for repeat in range(5):
            a, b = [t for t in trials if t.fault == fault and t.repeat == repeat]
            assert a.config != b.config
            assert (a.scenario_seed, a.onset_s, a.duration_s, a.variant) == (
                b.scenario_seed, b.onset_s, b.duration_s, b.variant)


def test_scenes_differ_between_repeats():
    seeds = {t.scenario_seed for t in plan.make_plan() if t.fault == Fault.SENSOR_DROPOUT}
    assert len(seeds) == 5


def test_onset_is_fixed_by_the_seed_and_inside_the_window():
    first, second = plan.make_plan(), plan.make_plan()
    assert first == second  # fixed before the run, not chosen after seeing a convenient moment
    for t in first:
        if t.fault == Fault.BROKEN_MODEL:
            assert t.onset_s == 0.0  # the file is replaced before activation
        else:
            assert plan.ONSET_WINDOW[0] <= t.onset_s <= plan.ONSET_WINDOW[1]
            assert t.onset_s == round(t.onset_s, 1)
    assert len({t.onset_s for t in first if t.fault == Fault.SENSOR_DROPOUT}) > 1
    other = plan.make_plan(suite_seed=plan.SUITE_SEED + 1)
    assert [t.onset_s for t in first] != [t.onset_s for t in other]


def test_plan_is_interleaved_by_repeat():
    # Slow drift of the simulator must not fall on one fault only: repeat 0 of everything comes first.
    assert {t.repeat for t in plan.make_plan()[:10]} == {0}


def test_durations():
    d = plan.DURATION
    assert d[Fault.PROCESS_EXIT] is None and d[Fault.BROKEN_MODEL] is None
    # Longer than the 0.3 s sensor timeout of the monitor, otherwise nothing has to react.
    assert d[Fault.SENSOR_DROPOUT] > 0.3 and d[Fault.STALE_COMMAND] > 0.3 and d[Fault.FROZEN_CLOCK] > 0.3
    for t in plan.make_plan():
        assert t.duration_s == d[t.fault]


def test_stale_command_has_both_variants():
    # "stops publishing" and "publishes an old stamp" are two ways of the same fault (README).
    variants = {t.variant for t in plan.make_plan() if t.fault == Fault.STALE_COMMAND}
    assert variants == {"drop", "replay"}
    model_variants = {t.variant for t in plan.make_plan() if t.fault == Fault.BROKEN_MODEL}
    assert model_variants == {"truncate", "remove"}
    assert {t.variant for t in plan.make_plan() if t.fault not in (Fault.STALE_COMMAND, Fault.BROKEN_MODEL)} == {""}


def test_invalid_arguments():
    with pytest.raises(ValueError):
        plan.make_plan(repeats=0)


def test_manifest_round_trip(tmp_path):
    trials = plan.make_plan()
    path = tmp_path / "faults_manifest.csv"
    plan.write_manifest(trials, path)
    assert path.read_text().splitlines()[0] == ",".join(plan.COLUMNS)
    assert plan.read_manifest(path) == trials  # None durations and enums survive the file


def test_digest_detects_any_change():
    trials = plan.make_plan()
    assert plan.manifest_digest(trials) == plan.manifest_digest(plan.make_plan())
    assert len(plan.manifest_digest(trials)) == 64
    changed = list(trials)
    t = changed[3]
    changed[3] = plan.Trial(**{**t.__dict__, "onset_s": t.onset_s + 0.1})
    assert plan.manifest_digest(changed) != plan.manifest_digest(trials)
