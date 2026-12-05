#!/usr/bin/env python3
"""Send five test jobs through a running interactive dashboard and audit their execution.

This command controls the explicitly selected local simulation. It does not start
one. Browser clicks/layout are not tested; HTTP, ROS and Webots execution are.
"""
import argparse
import json
import os
from pathlib import Path
import re
import signal
import time
from urllib.error import HTTPError, URLError
from urllib.request import Request, urlopen
import yaml


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--url', default='http://127.0.0.1:8766')
    parser.add_argument('--run', type=Path, required=True)
    parser.add_argument('--expect-dispatcher', choices=['hungarian', 'dqn'], default='hungarian')
    parser.add_argument('--navigation', action='store_true', help='Check station-only trips and requested robots')
    parser.add_argument('--idle-recovery', action='store_true',
                        help='Pause this run\'s robot_1 AMCL while idle, then observe 65 seconds before navigation')
    args = parser.parse_args()
    if args.idle_recovery and not args.navigation:
        parser.error('--idle-recovery requires --navigation')
    evidence = []
    token = ''

    def check_dispatch(state):
        assert state['dispatcher'] == args.expect_dispatcher, state
        assert state['dispatch_fallbacks'] == 0, state
        assignments = [yaml.safe_load(p.read_text()) for p in (args.run / 'runtime').glob('assignment_*.yaml')]
        assert assignments and all(a['policy'] == args.expect_dispatcher and not a['fallback'] for a in assignments)
        evidence.append({'dispatcher': args.expect_dispatcher, 'assignments_without_fallback': len(assignments)})

    def get(path):
        with urlopen(args.url + path, timeout=4) as response:
            return json.load(response)

    def post(path, body, expected=200):
        request = Request(args.url + path, data=json.dumps(body).encode(), method='POST',
                          headers={'Content-Type': 'application/json', 'X-Fleet-Token': token})
        try:
            with urlopen(request, timeout=8) as response:
                code, data = response.status, json.load(response)
        except HTTPError as error:
            code, data = error.code, json.load(error)
        evidence.append({'endpoint': path, 'request': body, 'code': code, 'response': data})
        assert code == expected, (code, data)
        return data

    def wait(predicate, seconds=120):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            try:
                state = get('/api/state')
                assert state['status'] != 'fault', state['events'][-2:]
                if predicate(state):
                    evidence.append({'state': state})
                    return state
            except (URLError, TimeoutError):
                pass
            time.sleep(.3)
        raise AssertionError('dashboard state deadline')

    def job(name, pickup, dropoff):
        return {'id': name, 'pickup': pickup, 'dropoff': dropoff, 'due_in': 600.0}

    try:
        initial = wait(lambda s: s['accepting_jobs'])
        assert initial['total_jobs'] == 0
        info = get('/api/info')
        assert info['run'] == args.run.name, 'selected HTTP panel belongs to a different run'
        token = info['control_token']
        if args.idle_recovery:
            log = (args.run / 'logs/robot_1_nav2.log').read_text()
            match = re.search(r'\[amcl-\d+\]: process started with pid \[(\d+)\]', log)
            assert match, 'AMCL PID not found in selected run log'
            pid = int(match[1])
            command = Path(f'/proc/{pid}/cmdline').read_bytes().split(b'\0')
            assert command[0].endswith(b'/amcl') and b'__ns:=/robot_1' in command
            started = time.monotonic()
            os.kill(pid, signal.SIGSTOP)
            try:
                paused = wait(lambda s: s['status'] == 'waiting_inputs' and not s['accepting_jobs'], 2)
                assert not paused['accepting_jobs'] and paused['total_jobs'] == 0
                assert not post('/api/jobs', {'request_id': 'during_pose_gap', 'jobs': [
                    {**job('blocked_trip', '', 'east'), 'kind': 'navigate', 'due_in': 300.0}]}, 409)['accepted']
            finally:
                os.kill(pid, signal.SIGCONT)
            evidence.append({'idle_pose_pause': {'pid': pid, 'wall_seconds': time.monotonic() - started}})
            wait(lambda s: s['accepting_jobs'] and s['status'] == 'running', 6)
            deadline = time.monotonic() + 65
            while time.monotonic() < deadline:
                state = get('/api/state')
                assert state['status'] not in ['fault', 'stopping'], state['events'][-2:]
                assert state['total_jobs'] == 0
                time.sleep(.2)
            wait(lambda s: s['accepting_jobs'])
            print('PASS: idle pose loss blocked submissions, recovered, and GUI remained idle for 65 s', flush=True)
        if args.navigation:
            trips = [{**job(f'trip_{i+1}', '', target), 'kind': 'navigate',
                      'requested_robot': f'robot_{i+1}', 'due_in': 300.0}
                     for i, target in enumerate(['east', 'west', 'north'])]
            invalid = {'request_id': 'bad_robot', 'jobs': [{**trips[0], 'requested_robot': 'unknown'}]}
            assert not post('/api/jobs', invalid, 409)['accepted']
            assert get('/api/state')['total_jobs'] == 0
            batch = {'request_id': 'trips', 'jobs': trips}
            assert post('/api/jobs', batch)['accepted']
            assert post('/api/jobs', batch)['accepted']
            moving = wait(lambda s: s['initial_conflicts'] == 4 and s['step'] >= 2)
            assert moving['final_conflicts'] == 0
            assert {j['id']: j['robot_id'] for j in moving['job_status']} == {
                j['id']: j['requested_robot'] for j in trips}
            wait(lambda s: len(s['job_status']) == 3 and
                 all(j['state'] == 'arrived' for j in s['job_status']), 240)
            auto = {**job('auto_trip', '', 'east'), 'kind': 'navigate', 'due_in': 300.0}
            assert post('/api/jobs', {'request_id': 'automatic_trip', 'jobs': [auto]})['accepted']
            done = wait(lambda s: len(s['job_status']) == 4 and
                        all(j['state'] == 'arrived' for j in s['job_status']), 120)
            if args.expect_dispatcher == 'hungarian':
                assert done['job_status'][-1]['robot_id'] == 'robot_1'
            check_dispatch(done)
            assert post('/api/finish', {})['accepted']
            audit_path = args.run / 'physical/audit.yaml'
            deadline = time.monotonic() + 30
            while not audit_path.exists() and time.monotonic() < deadline:
                time.sleep(.2)
            audit = yaml.safe_load(audit_path.read_text())
            assert audit['success'] and audit['physical_stop_confirmed'], audit
            assert audit['total_jobs'] == 4 and not any(audit['physical_contacts'].values())
            events = (args.run / 'runtime/events.csv').read_text()
            assert 'pickup_service' not in events and 'dropoff_service' not in events
            assert len(audit['service_positions']) == 4
            print(f'PASS: 3 requested robot trips + automatic arrival, {moving["method"].upper()} 4→0, no cargo services or contacts', flush=True)
            return
        invalid = {'request_id': 'invalid_batch', 'jobs': [
            job('not_added', 'west', 'east'), job('invalid', 'unknown_station', 'north')]}
        assert not post('/api/jobs', invalid, 409)['accepted']
        assert get('/api/state')['total_jobs'] == 0
        batch = {'request_id': 'first_batch', 'jobs': [job('gui_1', 'west', 'east'),
                 job('gui_2', 'east', 'west'), job('gui_3', 'south', 'north')]}
        assert post('/api/jobs', batch)['accepted']
        assert post('/api/jobs', batch)['accepted']
        changed = {'request_id': 'first_batch', 'jobs': [job('other', 'west', 'north')]}
        assert not post('/api/jobs', changed, 409)['accepted']
        moving = wait(lambda s: (s['initial_conflicts'] or 0) > 0 and s['step'] >= 2)
        assert moving['final_conflicts'] == 0
        assert all(r['pose'] and not r['stale'] for r in moving['robots'])
        assert len({j['robot_id'] for j in moving['job_status']}) == 3
        queued = {'request_id': 'queued_batch', 'jobs': [job('gui_4', 'west', 'east'),
                  job('gui_5', 'west', 'north')]}
        assert post('/api/jobs', queued)['accepted']
        print('Accepted 3 deliveries + 2 queued jobs while moving; duplicate/invalid checks passed', flush=True)
        delivered = wait(lambda s: len(s['job_status']) == 5 and
                         all(j['state'] == 'delivered' for j in s['job_status']), 600)
        assert delivered['delivered'] == 5 and delivered['accepting_jobs']
        assert delivered['total_jobs'] == 5
        check_dispatch(delivered)
        time.sleep(2)
        assert get('/api/state')['accepting_jobs']  # Empty queue keeps accepting new work.
        assert post('/api/finish', {})['accepted']
        deadline = time.monotonic() + 30
        audit_path = args.run / 'physical/audit.yaml'
        while not audit_path.exists() and time.monotonic() < deadline:
            time.sleep(.2)
        audit = yaml.safe_load(audit_path.read_text())
        assert audit['success'] and audit['physical_stop_confirmed'], audit
        assert not any(audit['physical_contacts'].values()), audit
        assert audit['total_jobs'] == 5
        print(f'PASS: HTTP → ROS → {args.expect_dispatcher} → {moving["method"].upper()} → G4; 5/5 physical deliveries, no contacts', flush=True)
    finally:
        (args.run / 'online-api-evidence.json').write_text(json.dumps(evidence, ensure_ascii=False, indent=2))


if __name__ == '__main__':
    main()
