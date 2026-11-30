#!/usr/bin/env python3
"""Local fleet dashboard: interactive ROS job submission, telemetry and recorded replay."""
import argparse
import csv
import io
import json
import math
from pathlib import Path
import re
import signal
import secrets
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlsplit

from PIL import Image
import yaml


ROOT = Path(__file__).resolve().parents[1]
ASSETS = ROOT / 'web/fleet-dashboard'
LABELS = {'west': 'Западная', 'east': 'Восточная', 'south': 'Южная', 'north': 'Северная'}
COLORS = ['#2878e8', '#ed8626', '#1aa87a', '#9461d7', '#d74e78']


def read_csv(path):
    if not path.exists():
        return []
    with path.open(newline='') as stream:
        return list(csv.DictReader(stream))


def finite(value):
    value = float(value)
    if not math.isfinite(value):
        raise ValueError('nonfinite telemetry')
    return value


class FleetData:
    def __init__(self, run, mode):
        self.run, self.mode = run.resolve(), mode
        self.scenario = yaml.safe_load((run / 'scenario.yaml').read_text())
        self.robot_ids = [robot['id'] for robot in self.scenario['robots']]
        self.jobs = {job['id']: job for job in self.scenario['jobs']}
        self.controls_enabled = mode == 'live' and self.scenario.get('interactive', False)
        self.control_token = secrets.token_urlsafe(24)
        self.command_handler = None
        self.job_status = None
        self.jobs_received = 0.0
        self.stations = self.load_stations()
        self.map_path = run / 'inputs/warehouse-map.yaml'
        if not self.map_path.exists():
            self.map_path = ROOT / 'simulation/fleet/map.yaml'
        map_data = yaml.safe_load(self.map_path.read_text())
        if map_data.get('negate', 0) or abs(map_data['origin'][2]) > 1e-8:
            raise ValueError('dashboard needs an axis-aligned non-negated map')
        raster = Image.open(self.map_path.parent / map_data['image']).convert('L')
        encoded = io.BytesIO()
        raster.save(encoded, format='PNG')
        self.map_png = encoded.getvalue()
        self.map = {'width': raster.width, 'height': raster.height,
                    'resolution': map_data['resolution'], 'origin': map_data['origin'],
                    'source': 'SLAM Toolbox' if 'inputs' in self.map_path.parts else 'Стенд флота'}
        self.lock = threading.RLock()
        self.poses, self.trails = {}, {name: [] for name in self.robot_ids}
        self.clock = None
        self.clock_received = None
        self.events, self.plans = [], {}
        self.signature = None
        self.load_runtime()
        self.samples = {name: [] for name in self.robot_ids}
        if mode == 'replay':
            for row in read_csv(run / 'physical/trajectory.csv'):
                if row.get('source') == 'ground_truth' and row['robot_id'] in self.samples:
                    self.samples[row['robot_id']].append({key: finite(row[key])
                                                        for key in ['sim_time', 'x', 'y', 'yaw']})
            if any(not values for values in self.samples.values()):
                raise ValueError('replay requires recorded ground truth for every robot')
        all_times = [sample['sim_time'] for values in self.samples.values() for sample in values]
        self.start = min(all_times) if all_times else 0.0
        self.end = max(all_times) if all_times else 0.0

    def load_stations(self):
        result = []
        contract = self.run / 'inputs/world_contract.yaml'
        if contract.exists():
            world = (self.run / 'inputs/warehouse-three-tiago.wbt').read_text()
            pattern = r'DEF STATION_(\d+) Solid\s*\{\s*translation\s+([-\d.]+)\s+([-\d.]+)'
            for number, x, y in re.findall(pattern, world):
                result.append({'id': f'station_{number}', 'name': f'Станция {number}',
                               'x': float(x), 'y': float(y), 'kind': 'warehouse'})
        for station in self.scenario['stations']:
            result.append({**station, 'name': station.get('display_name',
                           LABELS.get(station['id'], station['id'])), 'kind': 'mission'})
        return result

    def load_runtime(self):
        files = [self.run / 'runtime/events.csv', self.run / 'runtime/plans.csv']
        files += sorted((self.run / 'runtime/plans').glob('plan_*.yaml'))
        definitions = self.run / 'runtime/accepted_jobs.yaml'
        signature = [(p.name, p.stat().st_mtime_ns, p.stat().st_size)
                     for p in files + [definitions] if p.exists()]
        if signature == self.signature:
            return
        try:
            events = read_csv(files[0])
            jobs = (yaml.safe_load(definitions.read_text())['jobs']
                    if definitions.exists() else self.scenario['jobs'])
            for event in events:
                if any(not isinstance(event.get(key), str) for key in
                       ['sim_time', 'event', 'robot_id', 'job_id', 'detail']):
                    return
                event['sim_time'] = finite(event['sim_time'])
            plans = {}
            for row in read_csv(files[1]):
                paths = plans.setdefault(row['plan_id'], {}).setdefault(row['variant'], {})
                paths.setdefault(row['robot_id'], []).append([finite(row['x']), finite(row['y'])])
            for path in files[2:]:
                metadata = yaml.safe_load(path.read_text())
                if not isinstance(metadata, dict) or 'plan_id' not in metadata:
                    return  # Coordinator can still be writing its next atomic logical record.
                plans.setdefault(str(metadata['plan_id']), {})['metadata'] = metadata
        except (ValueError, KeyError, TypeError, yaml.YAMLError):
            return  # Keep the last complete snapshot while CSV/YAML is being flushed.
        self.events, self.plans, self.signature = events, plans, signature
        self.jobs = {job['id']: job for job in jobs}

    def set_jobs(self, message):
        with self.lock:
            self.job_status = {'accepting_jobs': message.accepting_jobs,
                               'mission_state': message.mission_state,
                               'jobs': [{key: getattr(job, key) for key in
                                         ['id', 'pickup', 'dropoff', 'robot_id', 'state', 'kind', 'requested_robot']}
                                        for job in message.jobs]}
            self.jobs_received = time.monotonic()

    def set_clock(self, stamp):
        with self.lock:
            if self.clock is not None and stamp < self.clock:
                self.poses.clear()
                self.trails = {name: [] for name in self.robot_ids}
            self.clock, self.clock_received = stamp, time.monotonic()

    def set_pose(self, robot, stamp, x, y, yaw):
        values = [finite(value) for value in [stamp, x, y, yaw]]
        with self.lock:
            self.poses[robot] = dict(zip(['sim_time', 'x', 'y', 'yaw'], values),
                                     received=time.monotonic())
            trail = self.trails[robot]
            if not trail or math.hypot(x - trail[-1][0], y - trail[-1][1]) > 0.025:
                trail.append([x, y])
                del trail[:-3000]

    def info(self):
        return {'mode': self.mode, 'map': self.map, 'stations': self.stations,
                'controls_enabled': self.controls_enabled,
                'control_token': self.control_token if self.controls_enabled else None,
                'episode_id': self.scenario['episode_id'],
                'duration': self.end - self.start, 'robots': self.robot_ids,
                'position_source': 'Локализация ROS' if self.mode == 'live'
                else 'Запись физики Webots', 'run': self.run.name}

    def snapshot(self, elapsed=0.0):
        with self.lock:
            self.load_runtime()
            if self.mode == 'replay':
                stamp = self.start + min(max(0.0, finite(elapsed)), self.end - self.start)
            else:
                stamp = self.clock if self.clock is not None else 0.0
            robots = {name: {'id': name, 'color': COLORS[index % len(COLORS)], 'job': None,
                            'phase': 'waiting', 'target': None, 'pose': None, 'stale': True,
                            'trail': [], 'planned': [], 'independent': []}
                      for index, name in enumerate(self.robot_ids)}
            status, method, plan_id, delivered, step = 'waiting', 'cbs', None, set(), 0
            visible_events = [event for event in self.events if event['sim_time'] <= stamp]
            for event in visible_events:
                kind, robot, job = event['event'], event['robot_id'], event['job_id']
                if kind == 'fleet_started':
                    status = 'running'
                    method = event['detail'].removeprefix('method=')
                if kind == 'fleet_completed':
                    status = 'completed'
                if kind == 'waiting_inputs':
                    status = 'waiting_inputs'
                if kind == 'inputs_restored':
                    status = 'running'
                if kind == 'stopping':
                    status = 'stopping'
                if kind == 'fleet_stopped':
                    status = 'cancelled' if event['detail'] == 'operator_cancel' else 'fault'
                if kind == 'planning_started':
                    plan_id = None
                if kind == 'planning_succeeded':
                    plan_id = event['detail'].split(';')[0].split('=')[-1]
                if kind == 'round_started':
                    step = int(event['detail'].split('step=')[-1])
                if kind in ('delivered', 'arrived'):
                    delivered.add(job)
                if robot in robots and kind in ('parking', 'parked'):
                    robots[robot]['phase'] = 'parking' if kind == 'parking' else 'waiting'
                    robots[robot]['target'] = None
                    robots[robot]['job'] = None
                if robot not in robots or job not in self.jobs:
                    continue
                entry, request = robots[robot], self.jobs[job]
                entry['job'] = job
                phases = {'assigned': ('to_pickup', request['pickup']),
                          'pickup_service': ('loading', request['pickup']),
                          'picked': ('to_dropoff', request['dropoff']),
                          'dropoff_service': ('unloading', request['dropoff']),
                          'delivered': ('delivered', None)}
                if request.get('kind') == 'navigate':
                    phases.update({'assigned': ('navigating', request['dropoff']),
                                   'arrived': ('arrived', None)})
                if kind in phases:
                    entry['phase'], entry['target'] = phases[kind]
            plan = self.plans.get(plan_id, {})
            for name, robot in robots.items():
                robot['planned'] = plan.get('resolved', {}).get(name, [])
                robot['independent'] = plan.get('independent', {}).get(name, [])
                if self.mode == 'replay':
                    samples = [sample for sample in self.samples[name] if sample['sim_time'] <= stamp]
                    if samples:
                        robot['pose'] = samples[-1]
                        robot['stale'] = False
                        robot['trail'] = [[point['x'], point['y']] for point in samples[::5]]
                elif name in self.poses:
                    robot['pose'] = {key: value for key, value in self.poses[name].items()
                                     if key != 'received'}
                    sample = self.poses[name]
                    robot['stale'] = (time.monotonic() - sample['received'] > 1.0 or
                                      stamp - sample['sim_time'] > 0.3)
                    robot['trail'] = list(self.trails[name])
            metadata = plan.get('metadata', {})
            live_jobs = self.job_status or {'jobs': [], 'accepting_jobs': False}
            return {'mode': self.mode, 'sim_time': stamp,
                    'elapsed': stamp - self.start if self.mode == 'replay' else stamp,
                    'status': status, 'method': method, 'robots': list(robots.values()),
                    'delivered': len(delivered), 'total_jobs': len(self.jobs),
                    'plan_id': plan_id, 'step': step,
                    'job_status': live_jobs['jobs'],
                    'accepting_jobs': bool(self.controls_enabled and live_jobs['accepting_jobs']
                                           and time.monotonic() - self.jobs_received < 1.0),
                    'coordinator_fresh': time.monotonic() - self.jobs_received < 1.0,
                    'initial_conflicts': metadata.get('initial_conflicts'),
                    'final_conflicts': metadata.get('final_conflicts'),
                    'clock_fresh': self.mode == 'replay' or (self.clock_received is not None and
                                   time.monotonic() - self.clock_received < 1.0),
                    'events': visible_events[-8:]}


def start_ros(data, domain):
    import rclpy
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.executors import ExternalShutdownException
    from rclpy.qos import qos_profile_sensor_data
    from rosgraph_msgs.msg import Clock
    from capstone_fleet_interfaces.msg import FleetJobs, JobRequest
    from capstone_fleet_interfaces.srv import SubmitJobs
    from std_srvs.srv import Trigger
    from rclpy.qos import QoSProfile, DurabilityPolicy

    rclpy.init(args=[], domain_id=domain)
    node = Node('fleet_dashboard_observer', parameter_overrides=[
        Parameter('use_sim_time', value=True)])
    node.create_subscription(FleetJobs, '/fleet/jobs', data.set_jobs,
                             QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    submit = node.create_client(SubmitJobs, '/fleet/submit_jobs')
    finish = node.create_client(Trigger, '/fleet/finish')

    def command(action, payload):
        if action == 'submit':
            if not isinstance(payload.get('request_id'), str) or not isinstance(payload.get('jobs'), list):
                raise ValueError('request_id and jobs are required')
            if not 1 <= len(payload['jobs']) <= 50:
                raise ValueError('batch must contain 1..50 jobs')
            request = SubmitJobs.Request(request_id=payload['request_id'])
            for value in payload['jobs']:
                if not isinstance(value, dict) or any(not isinstance(value.get(k), str)
                                                     for k in ['id', 'dropoff']):
                    raise ValueError('invalid job')
                if any(not isinstance(value.get(k, ''), str) for k in ['pickup', 'kind', 'requested_robot']):
                    raise ValueError('invalid task options')
                request.jobs.append(JobRequest(id=value['id'], pickup=value.get('pickup', ''),
                                               dropoff=value['dropoff'],
                                               kind=value.get('kind', ''),
                                               requested_robot=value.get('requested_robot', ''),
                                               due_in=finite(value.get('due_in', 300))))
            client = submit
        elif action == 'finish':
            client, request = finish, Trigger.Request()
        else:
            raise ValueError('unknown command')
        if not client.service_is_ready():
            raise ConnectionError('Координатор ещё не готов или уже завершён')
        future = client.call_async(request)
        done = threading.Event()
        future.add_done_callback(lambda _: done.set())
        if not done.wait(5):
            raise TimeoutError('Нет подтверждения. Повторите отправку с тем же request_id')
        result = future.result()
        if action == 'submit':
            return {'accepted': result.accepted, 'message': result.message, 'job_ids': result.job_ids}
        return {'accepted': result.success, 'message': result.message}
    data.command_handler = command
    node.create_subscription(Clock, '/clock', lambda msg: data.set_clock(
        msg.clock.sec + msg.clock.nanosec * 1e-9), qos_profile_sensor_data)

    def receive(name, message):
        if message.header.frame_id != 'map':
            return
        pose, q = message.pose.pose.position, message.pose.pose.orientation
        try:
            data.set_pose(name, message.header.stamp.sec + message.header.stamp.nanosec * 1e-9,
                          pose.x, pose.y, math.atan2(2 * (q.w * q.z + q.x * q.y),
                                                  1 - 2 * (q.y * q.y + q.z * q.z)))
        except ValueError:
            node.get_logger().warning('Ignored nonfinite pose', throttle_duration_sec=5)
    for robot in data.robot_ids:
        node.create_subscription(PoseWithCovarianceStamped, f'/{robot}/localization/pose',
                                 lambda msg, name=robot: receive(name, msg), 5)
    def spin():
        try:
            rclpy.spin(node)
        except (ExternalShutdownException, KeyboardInterrupt):
            pass
    thread = threading.Thread(target=spin, daemon=True)
    thread.start()
    return node, rclpy, thread


def handler(data):
    class Handler(BaseHTTPRequestHandler):
        def do_POST(self):
            def reply(code, body):
                raw = json.dumps(body, ensure_ascii=False).encode()
                self.send_response(code)
                self.send_header('Content-Type', 'application/json; charset=utf-8')
                self.send_header('Content-Length', str(len(raw)))
                self.end_headers()
                self.wfile.write(raw)
            if not data.controls_enabled or not data.command_handler:
                reply(403, {'message': 'Управление доступно только в интерактивной симуляции'})
                return
            if not secrets.compare_digest(self.headers.get('X-Fleet-Token', ''), data.control_token):
                reply(403, {'message': 'Обновите страницу панели'})
                return
            action = {'/api/jobs': 'submit', '/api/finish': 'finish'}.get(self.path)
            if not action:
                reply(404, {'message': 'Unknown endpoint'})
                return
            try:
                length = int(self.headers.get('Content-Length', '0'))
                if not 0 < length <= 32768 or self.headers.get_content_type() != 'application/json':
                    raise ValueError('Expected bounded JSON request')
                payload = json.loads(self.rfile.read(length))
                if not isinstance(payload, dict):
                    raise ValueError('Expected JSON object')
                result = data.command_handler(action, payload)
                reply(200 if result['accepted'] else 409, result)
            except (ValueError, TypeError) as error:
                reply(400, {'message': str(error)})
            except TimeoutError as error:
                reply(504, {'message': str(error)})
            except ConnectionError as error:
                reply(503, {'message': str(error)})

        def do_GET(self):
            url = urlsplit(self.path)
            try:
                if url.path == '/api/info':
                    payload, kind = json.dumps(data.info(), ensure_ascii=False).encode(), 'application/json'
                elif url.path == '/api/state':
                    elapsed = finite(parse_qs(url.query).get('t', ['0'])[0])
                    payload = json.dumps(data.snapshot(elapsed), ensure_ascii=False,
                                         allow_nan=False).encode()
                    kind = 'application/json'
                elif url.path == '/api/map.png':
                    payload, kind = data.map_png, 'image/png'
                elif url.path in ['/', '/index.html', '/app.js', '/style.css']:
                    filename = 'index.html' if url.path == '/' else url.path[1:]
                    payload = (ASSETS / filename).read_bytes()
                    kind = {'html': 'text/html', 'js': 'text/javascript',
                            'css': 'text/css'}[filename.split('.')[-1]]
                else:
                    self.send_error(404)
                    return
            except (ValueError, OSError):
                self.send_error(400)
                return
            self.send_response(200)
            self.send_header('Content-Type', kind + ('; charset=utf-8' if kind != 'image/png' else ''))
            self.send_header('Content-Length', str(len(payload)))
            self.send_header('Cache-Control', 'no-store')
            self.send_header('X-Content-Type-Options', 'nosniff')
            self.end_headers()
            try:
                self.wfile.write(payload)
            except (BrokenPipeError, ConnectionResetError):
                pass

        def log_message(self, *_):
            pass
    return Handler


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run', type=Path, required=True)
    parser.add_argument('--mode', choices=['replay', 'live'], default='replay')
    parser.add_argument('--port', type=int, default=8765)
    parser.add_argument('--domain', type=int, default=193)
    args = parser.parse_args()
    if not 1024 <= args.port <= 65535 or not 1 <= args.domain <= 220:
        parser.error('port: 1024..65535; domain: 1..220')
    data = FleetData(args.run, args.mode)
    server = ThreadingHTTPServer(('127.0.0.1', args.port), handler(data))
    ros = start_ros(data, args.domain) if args.mode == 'live' else None
    signal.signal(signal.SIGTERM, lambda *_: threading.Thread(target=server.shutdown).start())
    print(f'Fleet dashboard: http://127.0.0.1:{args.port} ({args.mode})', flush=True)
    try:
        server.serve_forever(poll_interval=0.2)
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()
        if ros:
            if ros[1].ok():
                ros[1].shutdown()
            ros[2].join(timeout=2)
            ros[0].destroy_node()


if __name__ == '__main__':
    main()
