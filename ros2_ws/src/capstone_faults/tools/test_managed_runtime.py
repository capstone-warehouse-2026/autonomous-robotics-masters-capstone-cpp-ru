"""Fast, ROS-independent checks of the managed trial contract."""
import collections
import json
from pathlib import Path
import threading
import time
import types

import pytest

import managed_runtime as runtime
import plan


def test_seed_and_trial_id_are_fixed_in_both_profiles():
    c0, c6 = plan.make_plan()[:2]
    a, b = runtime.scenario_manifest(c0), runtime.scenario_manifest(c6)
    assert a['scenario_seed'] == b['scenario_seed'] == 7000
    assert a['episode_id'] == c0.trial_id and b['episode_id'] == c6.trial_id
    assert a['jobs'] == b['jobs'] and a['stations'] == b['stations']
    assert runtime.seeded_world('WorldInfo {\n  randomSeed 0\n}\n', c0.scenario_seed) == (
        'WorldInfo {\n  randomSeed 7000\n}\n')
    with pytest.raises(ValueError, match='exactly one randomSeed'):
        runtime.seeded_world('WorldInfo {}', 7000)


def test_clock_bridge_rejects_stale_ack_and_uses_worker_clock(tmp_path):
    runtime.atomic_json(tmp_path / 'clock-reply.json', {'token': 'old', 'ok': True})

    def host():
        path = tmp_path / 'clock-request.json'
        deadline = time.monotonic() + 2.0
        while not path.exists() and time.monotonic() < deadline:
            time.sleep(0.005)
        request = json.loads(path.read_text())
        assert request['operation'] == 'pause'
        # Host clock may have a completely different epoch.
        runtime.atomic_json(tmp_path / 'clock-reply.json', {
            'token': request['token'], 'operation': 'pause', 'ok': True,
            'before': -1000.0, 'after': -999.0})

    thread = threading.Thread(target=host)
    thread.start()
    started = time.monotonic()
    try:
        before, after = runtime.bridge_request(tmp_path, 'pause', timeout=2.0)
        assert started <= before <= after <= time.monotonic()
    finally:
        thread.join(timeout=3.0)


def test_readiness_requires_three_fresh_poses_and_exact_mission_identity():
    trial = plan.make_plan()[0]
    recorder = runtime.RosRecorder.__new__(runtime.RosRecorder)
    recorder.lock = threading.Lock()
    now = time.monotonic()
    recorder.clock = (now, 10.0)
    recorder.g1 = (now, 'ok', {'initialized': 'true', 'map_received': 'true'})
    fields = {'scenario_id': trial.trial_id, 'scenario_seed': str(trial.scenario_seed),
              'ready_for_start': 'true', 'robot_stopped': 'true'}
    recorder.mission = (now, 'idle', fields)
    recorder.control = recorder.planning = types.SimpleNamespace(server_is_ready=lambda: True)
    recorder.pose_samples = collections.deque([(now - 0.2, 9.8), (now - 0.1, 9.9)], maxlen=3)
    assert not recorder._ready(trial)
    recorder.pose_samples.append((now, 10.0))
    assert recorder._ready(trial)
    fields['scenario_seed'] = '999'
    assert not recorder._ready(trial)
    fields['scenario_seed'] = str(trial.scenario_seed)
    recorder.pose_samples[0] = (now - 2.0, 9.8)
    assert not recorder._ready(trial)


def test_host_clock_operation_checks_container_state(monkeypatch, tmp_path):
    import importlib.util
    root = Path(__file__).resolve().parents[4]
    spec = importlib.util.spec_from_file_location('host_fault_runner', root / 'scripts/run_system_faults.py')
    host = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(host)
    state = {'Running': True, 'Paused': False}
    commands = []
    monkeypatch.setattr(host, 'inspect_container', lambda name: dict(state))

    def fake_command(args, **kwargs):
        commands.append(args)
        state['Paused'] = args[1] == 'pause'

    monkeypatch.setattr(host, 'command', fake_command)
    runtime.atomic_json(tmp_path / 'clock-request.json', {'token': 'one', 'operation': 'pause'})
    assert host.service_clock_request(tmp_path, 'only-this-simulator', None) == 'one'
    assert json.loads((tmp_path / 'clock-reply.json').read_text())['ok'] is True
    host.service_clock_request(tmp_path, 'only-this-simulator', 'one')
    runtime.atomic_json(tmp_path / 'clock-request.json', {'token': 'two', 'operation': 'resume'})
    assert host.service_clock_request(tmp_path, 'only-this-simulator', 'one') == 'two'
    assert commands == [['docker', 'pause', 'only-this-simulator'],
                        ['docker', 'unpause', 'only-this-simulator']]
    assert not state['Paused']
