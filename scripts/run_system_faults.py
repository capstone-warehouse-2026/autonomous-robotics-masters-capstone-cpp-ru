#!/usr/bin/env python3
"""Run the committed G4 fault suite in fresh Webots + G1–G5 Docker containers.

This host-side process owns only its private Compose project. It pauses only
its simulator container; the ROS safety monitor and recorder remain running.
No Docker socket or privileges are passed into the autonomy container.
"""
import argparse
import csv
import fcntl
import json
import os
from pathlib import Path
import subprocess
import sys
import time
import uuid

ROOT = Path(__file__).resolve().parents[1]
TOOLS = ROOT / 'ros2_ws/src/capstone_faults/tools'
sys.path.insert(0, str(TOOLS))
import plan  # noqa: E402
import run_faults as runner  # noqa: E402
from managed_runtime import atomic_json, scenario_manifest, seeded_world  # noqa: E402


def command(args, **kwargs):
    return subprocess.run(args, cwd=ROOT, check=True, **kwargs)


def inspect_container(name):
    result = subprocess.run(['docker', 'inspect', '--format', '{{json .State}}', name],
                            cwd=ROOT, capture_output=True, text=True, timeout=5)
    if result.returncode != 0:
        return None
    return json.loads(result.stdout)


def simulator_operation(name, operation):
    """Idempotent operations, with verified Docker state and measured time bracket."""
    state = inspect_container(name)
    if not state or not state.get('Running'):
        raise RuntimeError(f'simulator {name} is not running')
    if operation not in ('pause', 'resume'):
        raise ValueError(f'unknown clock operation {operation}')
    want_paused = operation == 'pause'
    before = time.monotonic()
    if bool(state.get('Paused')) != want_paused:
        command(['docker', 'pause' if want_paused else 'unpause', name],
                stdout=subprocess.DEVNULL, timeout=8)
    after = time.monotonic()
    state = inspect_container(name)
    if not state or not state.get('Running') or bool(state.get('Paused')) != want_paused:
        raise RuntimeError(f'simulator did not enter requested {operation} state')
    return before, after


def service_clock_request(directory, simulator, last_token):
    """One host-side IPC step. A stale ack never authorizes a different request."""
    try:
        request = json.loads((directory / 'clock-request.json').read_text(encoding='utf-8'))
    except FileNotFoundError:
        return last_token
    token = request.get('token')
    if not token or token == last_token:
        return last_token
    operation = request.get('operation')
    reply = {'token': token, 'operation': operation, 'ok': False}
    try:
        before, after = simulator_operation(simulator, operation)
        reply.update(ok=True, before=before, after=after)
    except Exception as exc:
        reply['error'] = str(exc)
    atomic_json(directory / 'clock-reply.json', reply)
    with (directory / 'clock-operations.jsonl').open('a', encoding='utf-8') as stream:
        stream.write(json.dumps(reply) + '\n')
    return token


def stop_container(name, log_path=None):
    """Unpause before stopping. Collect logs even if the simulator crashed."""
    state = inspect_container(name)
    if state is None:
        return
    if state.get('Paused'):
        command(['docker', 'unpause', name], stdout=subprocess.DEVNULL, timeout=10)
    if state.get('Running'):
        try:
            command(['docker', 'stop', '-t', '12', name], stdout=subprocess.DEVNULL, timeout=20)
        except (subprocess.CalledProcessError, subprocess.TimeoutExpired):
            pass  # rm -f below is the final containment step
    if log_path is not None:
        with log_path.open('w', encoding='utf-8') as stream:
            subprocess.run(['docker', 'logs', name], cwd=ROOT, stdout=stream,
                           stderr=subprocess.STDOUT, timeout=10, check=False)
    command(['docker', 'rm', '-f', name], stdout=subprocess.DEVNULL, timeout=10)


def prepare_attempt(out, trial):
    directory = out / 'trials' / trial.trial_id / ('attempt-' + uuid.uuid4().hex[:12])
    directory.mkdir(parents=True, exist_ok=False)
    atomic_json(directory / 'mission.json', scenario_manifest(trial))
    world = ROOT / 'simulation/worlds/warehouse.wbt'
    (directory / 'world.wbt').write_text(seeded_world(world.read_text(encoding='utf-8'),
                                                      trial.scenario_seed), encoding='utf-8')
    return directory


def preflight(compose, domain):
    # Fail before consuming manifest rows if images or the built workspace are absent.
    for image in ('capstone-simulator:local', 'capstone-dev:local'):
        command(['docker', 'image', 'inspect', image], stdout=subprocess.DEVNULL, timeout=15)
    packages = ('capstone_faults', 'capstone_bringup', 'capstone_localization',
                'capstone_perception', 'capstone_planning', 'capstone_control',
                'capstone_safety', 'capstone_mission')
    checks = '; '.join(f'ros2 pkg prefix {package} >/dev/null' for package in packages)
    command(compose + ['run', '--rm', '--no-deps', '-T', '-e', f'ROS_DOMAIN_ID={domain}',
                       'dev', 'bash', '-c',
                       'set -e; source /etc/capstone_dev.sh; '
                       'test -f /workspace/ros2_ws/install/setup.bash; ' + checks +
                       '; python3 -c "import rclpy; import nav2_msgs.action; import std_srvs.srv"'],
            timeout=90)


def run_one(compose, project, domain, out, trial):
    directory = prepare_attempt(out, trial)
    simulator = project + '-sim'
    worker = project + '-worker'
    relative = directory.relative_to(out).as_posix()
    worker_dir = '/fault-suite/' + relative
    process = None
    cleanup_errors = []
    try:
        # Mount a seeded copy in the original world's directory so relative PROTO
        # references are unchanged; each run begins at the original start pose.
        command(compose + ['run', '--no-deps', '-d', '--name', simulator,
                           '-e', f'ROS_DOMAIN_ID={domain}', '-e', 'SIM_GUI=0',
                           '-e', 'SIM_MODE=realtime', '-e', 'SIM_WORLD=warehouse-fault.wbt',
                           '-v', f'{directory / "world.wbt"}:/opt/capstone/simulation/worlds/warehouse-fault.wbt:ro',
                           'simulator'], stdout=subprocess.DEVNULL, timeout=60)
        args = compose + ['run', '--no-deps', '-T', '--name', worker,
                          '-e', f'ROS_DOMAIN_ID={domain}', '-v', f'{out}:/fault-suite',
                          'dev', 'bash', '-c',
                          'set -e; source /etc/capstone_dev.sh; '
                          'exec python3 /workspace/ros2_ws/src/capstone_faults/tools/run_faults.py "$@"',
                          'fault-worker', '--manifest', '/fault-suite/faults_manifest.csv',
                          '--config', trial.config, '--fault', trial.fault.value,
                          '--repeat', str(trial.repeat), '--out', '/fault-suite',
                          '--managed-dir', worker_dir]
        with (directory / 'worker.log').open('w', encoding='utf-8') as stream:
            process = subprocess.Popen(args, cwd=ROOT, stdout=stream, stderr=subprocess.STDOUT,
                                       start_new_session=True)
            deadline = time.monotonic() + 240.0
            last_token = None
            while process.poll() is None:
                last_token = service_clock_request(directory, simulator, last_token)
                if time.monotonic() > deadline:
                    raise TimeoutError('fault worker exceeded 240 s wall-clock limit')
                time.sleep(0.02)
            if process.returncode != 0:
                raise RuntimeError(f'fault worker exited with code {process.returncode}')
        if trial.trial_id not in runner.finished(out / 'results.csv'):
            raise RuntimeError('fault worker returned without recording a result')
    finally:
        # If interrupted during freeze, always unpause the simulator before
        # stopping the worker (its final cancellation needs live clock/odom).
        try:
            state = inspect_container(simulator)
            if state and state.get('Paused'):
                simulator_operation(simulator, 'resume')
        except Exception as exc:
            cleanup_errors.append(f'unpause: {exc}')
        for name, log in ((worker, None), (simulator, directory / 'webots.log')):
            try:
                stop_container(name, log)
            except Exception as exc:
                cleanup_errors.append(f'{name}: {exc}')
        if process is not None and process.poll() is None:
            process.terminate()
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait(timeout=5)
        if cleanup_errors:
            atomic_json(directory / 'cleanup-errors.json', cleanup_errors)
            raise RuntimeError('container cleanup failed: ' + '; '.join(cleanup_errors))


def record_host_failure(out, trial, exc):
    results = out / 'results.csv'
    # The worker may have committed a row before the host detected a cleanup
    # problem. In that case invalidate that row rather than append a duplicate.
    if trial.trial_id in runner.finished(results):
        with results.open(newline='', encoding='utf-8') as stream:
            reader = csv.DictReader(stream)
            fieldnames = reader.fieldnames
            rows = list(reader)
        for row in rows:
            if row['trial_id'] == trial.trial_id:
                row['valid'] = 'False'
                row['passed'] = 'False'
                row['note'] += f'; host error: {exc}'
        temporary = results.with_suffix('.tmp')
        with temporary.open('w', newline='', encoding='utf-8') as stream:
            writer = csv.DictWriter(stream, fieldnames=fieldnames)
            writer.writeheader()
            writer.writerows(rows)
        os.replace(temporary, results)
    else:
        runner.write_samples(out / f'{trial.trial_id}.csv', [])
        runner.append_result(results, {**runner.manifest_row(trial), **runner.failure_row(trial, exc)})


def prepare_manifest(out, trials, digest):
    path = out / 'faults_manifest.csv'
    if path.exists():
        existing = plan.read_manifest(path)
        if plan.manifest_digest(existing) != digest:
            raise RuntimeError('output directory already contains a different fault manifest')
    elif (out / 'results.csv').exists():
        raise RuntimeError('use a new output directory; existing results have no recorded suite manifest')
    else:
        plan.write_manifest(trials, path)
    path.with_suffix('.sha256').write_text(f'{digest}  faults_manifest.csv\n', encoding='utf-8')


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', choices=plan.CONFIGS)
    parser.add_argument('--fault', choices=[fault.value for fault in plan.Fault])
    parser.add_argument('--repeat', type=int, choices=range(plan.REPEATS))
    parser.add_argument('--manifest', type=Path, default=runner.DEFAULT_MANIFEST)
    parser.add_argument('--out', type=Path, default=ROOT / 'data/g4/faults/system')
    parser.add_argument('--domain', type=int, default=43, help='ROS domain inside the private Compose network')
    parser.add_argument('--list', action='store_true')
    args = parser.parse_args(argv)
    if not 0 <= args.domain <= 101:
        parser.error('--domain must be in [0,101]')
    trials = plan.read_manifest(args.manifest)
    digest = runner.verify_manifest_digest(args.manifest, trials)
    selected = runner.select(trials, args)
    print(f'manifest sha256 {digest}, {len(selected)} of {len(trials)} trials selected', flush=True)
    if not selected:
        parser.error('no trials match filters')
    if args.list:
        for trial in selected:
            print(f'{trial.trial_id:28s} seed {trial.scenario_seed}  onset {trial.onset_s:5.1f} s  '
                  f'duration {trial.duration_s}  {trial.variant}')
        return 0
    out = args.out.resolve()
    out.mkdir(parents=True, exist_ok=True)
    os.environ.setdefault('HOST_UID', str(os.getuid()))
    os.environ.setdefault('HOST_GID', str(os.getgid()))
    project = 'capstone-faults-' + uuid.uuid4().hex[:12]
    compose = ['docker', 'compose', '--project-directory', str(ROOT), '-p', project]
    with (out / '.suite.lock').open('a') as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            raise SystemExit('another fault suite is already writing to this output directory')
        prepare_manifest(out, trials, digest)
        done = runner.finished(out / 'results.csv')
        pending = [trial for trial in selected if trial.trial_id not in done]
        if pending:
            try:
                preflight(compose, args.domain)
                for trial in pending:
                    print(f'>>> {trial.trial_id}', flush=True)
                    try:
                        run_one(compose, project, args.domain, out, trial)
                    except Exception as exc:
                        record_host_failure(out, trial, exc)
                        print(f'{trial.trial_id}: FAIL {exc}', file=sys.stderr, flush=True)
                        # Infrastructure failures can leave a container behind;
                        # do not mix it into the next trial. Resume in a fresh suite.
                        raise
                    with (out / 'results.csv').open(newline='', encoding='utf-8') as stream:
                        row = next(row for row in csv.DictReader(stream) if row['trial_id'] == trial.trial_id)
                    print(f'{trial.trial_id}: {"PASS" if row["passed"] == "True" else "FAIL"} '
                          f'{row["note"]}', flush=True)
            finally:
                # Never stop the user's normal Compose project or another suite.
                for name in (project + '-worker', project + '-sim'):
                    try:
                        stop_container(name)
                    except Exception as exc:
                        print(f'cleanup error: {exc}', file=sys.stderr)
                command(compose + ['down', '--remove-orphans'], timeout=60)
        with (out / 'results.csv').open(newline='', encoding='utf-8') as stream:
            results = {row['trial_id']: row for row in csv.DictReader(stream)}
        passed = sum(results.get(t.trial_id, {}).get('passed') == 'True' and
                     results.get(t.trial_id, {}).get('valid') == 'True' for t in selected)
        print(f'{passed}/{len(selected)} selected trials passed; results: {out / "results.csv"}', flush=True)
        return 0 if passed == len(selected) else 1


if __name__ == '__main__':
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        sys.exit(130)
    except Exception as error:
        print(f'ERROR: {error}', file=sys.stderr)
        sys.exit(1)
