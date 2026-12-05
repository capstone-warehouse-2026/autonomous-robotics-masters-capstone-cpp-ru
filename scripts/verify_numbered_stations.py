#!/usr/bin/env python3
"""Drive to all six numbered warehouse stations through an explicit live panel.

Submit one automatic trip first, then queue the other five while it is moving.
Require actual physical arrivals and a successful independent Webots audit.
"""
import argparse
import json
from pathlib import Path
import time
from urllib.error import URLError
from urllib.request import Request, urlopen
import yaml


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run', type=Path, required=True)
    parser.add_argument('--url', default='http://127.0.0.1:8765')
    args = parser.parse_args()
    evidence = []

    def get(path):
        with urlopen(args.url + path, timeout=4) as response:
            return json.load(response)

    def wait(predicate, timeout=90):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            try:
                state = get('/api/state')
                assert state['status'] != 'fault', state['events']
                if predicate(state):
                    return state
            except (URLError, TimeoutError):
                if (args.run / 'physical/audit.yaml').exists():
                    raise AssertionError((args.run / 'physical/audit.yaml').read_text())
            time.sleep(.2)
        raise AssertionError('numbered station test timed out')

    wait(lambda s: s['accepting_jobs'])
    info = get('/api/info')
    assert info['run'] == args.run.name, 'panel belongs to a different run'
    targets = {s['id']: s for s in info['stations'] if s['kind'] == 'mission'}
    assert len(targets) == 10 and len(info['stations']) == 10
    assert all(f'station_{n}' in targets for n in range(1, 7))
    evidence.append({'selectable_stations': list(targets.values())})
    token = info['control_token']

    def post(path, body):
        request = Request(args.url + path, method='POST', data=json.dumps(body).encode(),
            headers={'Content-Type': 'application/json', 'X-Fleet-Token': token})
        with urlopen(request, timeout=8) as response:
            result = json.load(response)
        evidence.append({'request': body, 'response': result})
        assert result['accepted'], result

    jobs = [{'id': f'visit_{n}', 'kind': 'navigate', 'pickup': '', 'dropoff': f'station_{n}',
             'due_in': 1200.0} for n in range(1, 7)]
    try:
        post('/api/jobs', {'request_id': 'numbered_first', 'jobs': jobs[:1]})
        wait(lambda s: s['step'] >= 1 and s['initial_conflicts'] is not None)
        post('/api/jobs', {'request_id': 'numbered_queue', 'jobs': jobs[1:]})
        print('All six numbered stations accepted: one automatic trip and five queued while moving', flush=True)
        done = wait(lambda s: len(s['job_status']) == 6 and all(j['state'] == 'arrived' for j in s['job_status']), 1300)
        assert done['dispatch_fallbacks'] == 0
        assert {j['dropoff'] for j in done['job_status']} == {f'station_{n}' for n in range(1, 7)}
        evidence.append({'completed_state': done})
        post('/api/finish', {})
        deadline = time.monotonic() + 30
        audit_path = args.run / 'physical/audit.yaml'
        while not audit_path.exists() and time.monotonic() < deadline:
            time.sleep(.2)
        audit = yaml.safe_load(audit_path.read_text())
        assert audit['success'] and audit['physical_stop_confirmed'], audit
        assert audit['total_jobs'] == 6 and not any(audit['physical_contacts'].values()), audit
        assert len(audit['service_positions']) == 6
        print(f'PASS: {done["dispatcher"]}, six physical station arrivals, no contacts, confirmed stop', flush=True)
    finally:
        (args.run / 'numbered-stations-evidence.json').write_text(json.dumps(evidence, ensure_ascii=False, indent=2))


if __name__ == '__main__':
    main()
