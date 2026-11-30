#!/usr/bin/env python3
"""Inject pose loss in this explicitly selected live run; require stop and open UI.

Expected FAILED physical audit is retained. This is a fault test, not a delivery
PASS. Only the AMCL PID proven to belong to the selected run is suspended.
"""
import argparse
import json
import os
from pathlib import Path
import re
import signal
import time
from urllib.error import URLError
from urllib.request import Request, urlopen
import yaml


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run', type=Path, required=True)
    parser.add_argument('--url', default='http://127.0.0.1:8766')
    args = parser.parse_args()

    def get(path):
        with urlopen(args.url + path, timeout=3) as response:
            return json.load(response)

    def wait(predicate, timeout=60):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            try:
                state = get('/api/state')
                if predicate(state):
                    return state
            except (URLError, TimeoutError):
                pass
            time.sleep(.1)
        raise AssertionError('fault test state deadline')

    wait(lambda s: s['accepting_jobs'])
    info = get('/api/info')
    assert info['run'] == args.run.name, 'panel belongs to a different run'
    jobs = [{'id': f'fault_trip_{i}', 'kind': 'navigate', 'pickup': '', 'dropoff': target,
             'requested_robot': f'robot_{i}', 'due_in': 300.0}
            for i, target in enumerate(['east', 'west', 'north'], 1)]
    request = Request(args.url + '/api/jobs', method='POST',
        headers={'Content-Type': 'application/json', 'X-Fleet-Token': info['control_token']},
        data=json.dumps({'request_id': 'active_fault_test', 'jobs': jobs}).encode())
    with urlopen(request, timeout=5) as response:
        assert json.load(response)['accepted']
    before = wait(lambda s: s['step'] >= 1 and s['initial_conflicts'] == 4)
    # Let the first edge actually move before interrupting localization.
    robot = next(r for r in before['robots'] if r['id'] == 'robot_1')
    x0, y0 = robot['pose']['x'], robot['pose']['y']
    wait(lambda s: any(r['id'] == 'robot_1' and r['pose'] and
                      ((r['pose']['x'] - x0)**2 + (r['pose']['y'] - y0)**2) > .04
                      for r in s['robots']))
    log = (args.run / 'logs/robot_1_nav2.log').read_text()
    match = re.search(r'\[amcl-\d+\]: process started with pid \[(\d+)\]', log)
    assert match, 'AMCL PID missing'
    pid = int(match.group(1))
    command = Path(f'/proc/{pid}/cmdline').read_bytes().replace(b'\0', b' ')
    assert b'amcl' in command and b'robot_1' in command, 'PID does not match this robot AMCL'
    started = time.monotonic()
    os.kill(pid, signal.SIGSTOP)
    try:
        time.sleep(.65)
    finally:
        os.kill(pid, signal.SIGCONT)
    duration = time.monotonic() - started
    fault = wait(lambda s: s['status'] == 'fault', 15)
    deadline = time.monotonic() + 20
    audit_path = args.run / 'physical/audit.yaml'
    while not audit_path.exists() and time.monotonic() < deadline:
        time.sleep(.1)
    audit = yaml.safe_load(audit_path.read_text())
    episode = yaml.safe_load((args.run / 'runtime/fleet_episode.yaml').read_text())
    assert not audit['success'], audit
    assert episode['terminal_state'] == 'fault'
    assert episode['terminal_reason'] == 'stale_navigation_input:robot_1', episode
    assert episode['physical_stop_confirmed_by_odometry'], episode
    assert not any(audit['physical_contacts'].values()), audit
    # After failed audit, require live clock/poses for ten seconds, closed intake,
    # no new assignments and no motion. This proves Webots and ROS stayed alive.
    start_sim, positions = fault['sim_time'], {r['id']: r['pose'] for r in fault['robots']}
    deadline = time.monotonic() + 10
    while time.monotonic() < deadline:
        state = get('/api/state')
        assert state['status'] == 'fault' and not state['accepting_jobs']
        assert state['clock_fresh'] and state['delivered'] == 0
        for robot in state['robots']:
            assert robot['pose'] and not robot['stale']
            p, origin = robot['pose'], positions[robot['id']]
            assert ((p['x'] - origin['x'])**2 + (p['y'] - origin['y'])**2) ** .5 < .05
        time.sleep(.2)
    assert state['sim_time'] - start_sim > 5
    evidence = {'expected_failed_audit': True, 'injected_amcl_pause_s': duration,
                'terminal_reason': episode['terminal_reason'], 'odometry_stop_confirmed': True,
                'gui_panel_and_ros_alive_after_fault_s': 10, 'physical_contacts': audit['physical_contacts'],
                'final_state': state}
    (args.run / 'fault-hold-evidence.json').write_text(json.dumps(evidence, indent=2))
    print('PASS fault handling: active pose loss → confirmed stop; Webots/ROS/panel remain alive; audit stays FAILED', flush=True)


if __name__ == '__main__':
    main()
