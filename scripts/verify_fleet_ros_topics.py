#!/usr/bin/env python3
"""Check a late-joining live panel with no access to a run's telemetry files."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
from urllib.error import URLError
from urllib.request import urlopen
import uuid


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run', type=Path, required=True)
    parser.add_argument('--domain', type=int, required=True)
    parser.add_argument('--source-url', default='http://127.0.0.1:8766')
    parser.add_argument('--port', type=int, default=8767)
    args = parser.parse_args()

    def get(url, path):
        with urlopen(url + path, timeout=3) as response:
            return json.load(response)

    deadline = time.monotonic() + 120
    while time.monotonic() < deadline:
        try:
            state = get(args.source_url, '/api/state')
            if state['initial_conflicts'] is not None and state['step'] >= 1:
                break
        except (URLError, TimeoutError):
            pass
        time.sleep(.2)
    else:
        raise AssertionError('source panel did not show a validated joint plan')

    nonexistent = Path('/tmp') / ('ros-topic-probe-' + uuid.uuid4().hex)
    assert not nonexistent.exists()
    env = dict(os.environ, ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
    env.setdefault('RMW_FASTRTPS_PUBLICATION_MODE', 'ASYNCHRONOUS')
    with (args.run / 'late-panel.log').open('w') as log:
        process = subprocess.Popen([sys.executable, str(Path(__file__).with_name('fleet_dashboard.py')),
            '--mode', 'live', '--domain', str(args.domain), '--port', str(args.port),
            '--run', str(nonexistent)], env=env, stdout=log, stderr=subprocess.STDOUT)
        try:
            url = f'http://127.0.0.1:{args.port}'
            deadline = time.monotonic() + 20
            while time.monotonic() < deadline:
                assert process.poll() is None, 'late panel terminated'
                try:
                    info, late = get(url, '/api/info'), get(url, '/api/state')
                    if (info['ready'] and late['initial_conflicts'] is not None and len(late['robots']) == 3 and
                            all(r['pose'] and not r['stale'] and r['planned'] and r['independent'] for r in late['robots'])):
                        break
                except (URLError, TimeoutError):
                    pass
                time.sleep(.2)
            else:
                raise AssertionError('late panel did not receive retained map/state/plan and fresh poses')
            assert len(info['stations']) == 10
            assert len(late['job_status']) >= 3 and late['final_conflicts'] == 0
            assert not nonexistent.exists(), 'live panel touched its nonexistent recording directory'
            with urlopen(url + '/api/map.png') as response:
                map_hash = hashlib.sha256(response.read()).hexdigest()
            with urlopen(args.source_url + '/api/map.png') as response:
                assert map_hash == hashlib.sha256(response.read()).hexdigest()
            info.pop('control_token', None)
            (args.run / 'late-join-ros-evidence.json').write_text(json.dumps(
                {'recording_directory_exists': False, 'info': info, 'state': late, 'map_sha256': map_hash},
                ensure_ascii=False, indent=2))
            print('PASS: late ROS-only panel received map, 10 stations, robot poses, jobs, paths and conflicts', flush=True)
        finally:
            process.send_signal(signal.SIGINT)
            try:
                process.wait(timeout=10)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()


if __name__ == '__main__':
    main()
