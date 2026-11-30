#!/usr/bin/env python3
"""Send five test jobs through a running interactive dashboard and audit their execution.

This command controls the explicitly selected local simulation. It does not start
one. Browser clicks/layout are not tested; HTTP, ROS and Webots execution are.
"""
import argparse
import json
from pathlib import Path
import time
from urllib.error import HTTPError, URLError
from urllib.request import Request, urlopen
import yaml


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--url', default='http://127.0.0.1:8766')
    parser.add_argument('--run', type=Path, required=True)
    args = parser.parse_args()
    evidence = []
    token = ''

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
        token = get('/api/info')['control_token']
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
        moving = wait(lambda s: s['initial_conflicts'] == 4 and s['step'] >= 2)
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
        print('PASS: HTTP → ROS → Hungarian → CBS → G4; 5/5 physical deliveries, no contacts', flush=True)
    finally:
        (args.run / 'online-api-evidence.json').write_text(json.dumps(evidence, ensure_ascii=False, indent=2))


if __name__ == '__main__':
    main()
