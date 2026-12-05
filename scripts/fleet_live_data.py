"""Live dashboard state from ROS messages only. No run-directory reads."""
import io
import math
import re
import secrets
import threading
import time

from PIL import Image


COLORS = ['#2878e8', '#ed8626', '#1aa87a', '#9461d7', '#d74e78']


def finite(value):
    value = float(value)
    if not math.isfinite(value):
        raise ValueError('nonfinite telemetry')
    return value


def stamp(header):
    if header.frame_id != 'map':
        raise ValueError('fleet telemetry must use map frame')
    return finite(header.stamp.sec + header.stamp.nanosec * 1e-9)


class LiveFleetData:
    def __init__(self, run):
        self.run, self.mode = run.resolve(), 'live'
        self.lock = threading.RLock()
        self.control_token = secrets.token_urlsafe(24)
        self.command_handler = None
        self.controls_enabled = False
        self.map, self.map_png = None, None
        self.robot_ids, self.stations = [], []
        self.poses, self.trails = {}, {}
        self.clock, self.clock_received = None, None
        self.state, self.plan = None, None
        self.state_received = 0.0
        self.job_status = None
        self.jobs_received = 0.0
        self.events = []

    def set_map(self, message):
        stamp(message.header)
        info = message.info
        width, height = info.width, info.height
        resolution = finite(info.resolution)
        rotation = info.origin.orientation
        if (width <= 0 or height <= 0 or len(message.data) != width * height or resolution <= 0 or
                any(abs(finite(v)) > 1e-8 for v in [rotation.x, rotation.y, rotation.z]) or
                abs(abs(finite(rotation.w)) - 1.0) > 1e-8):
            raise ValueError('invalid axis-aligned OccupancyGrid')
        pixels = bytes(205 if value < 0 else round(255 * (100 - value) / 100)
                       for value in message.data)
        raster = Image.frombytes('L', (width, height), pixels).transpose(Image.Transpose.FLIP_TOP_BOTTOM)
        encoded = io.BytesIO()
        raster.save(encoded, format='PNG')
        metadata = {'width': width, 'height': height, 'resolution': resolution,
                    'origin': [finite(info.origin.position.x), finite(info.origin.position.y), 0],
                    'source': 'ROS /fleet/map'}
        with self.lock:
            self.map, self.map_png = metadata, encoded.getvalue()

    def set_state(self, message):
        stamp(message.header)
        names = [robot.robot_id for robot in message.robots]
        if len(set(names)) != len(names) or any(not re.fullmatch(r'[A-Za-z_][A-Za-z0-9_]*', n) for n in names):
            raise ValueError('invalid robot ids')
        stations = [{'id': s.id, 'name': s.display_name or s.id, 'kind': s.kind,
                     'x': finite(s.x), 'y': finite(s.y)} for s in message.stations]
        if len({s['id'] for s in stations}) != len(stations):
            raise ValueError('duplicate station ids')
        robots = {r.robot_id: {'job': r.job_id or None, 'phase': r.phase,
                              'target': r.target_station or None} for r in message.robots}
        with self.lock:
            self.robot_ids, self.stations = names, stations
            for name in names:
                self.trails.setdefault(name, [])
            self.controls_enabled = message.interactive
            self.state = {'episode_id': message.episode_id, 'status': message.mission_state,
                          'method': message.planner, 'plan_id': message.plan_id,
                          'dispatcher': message.dispatcher, 'dispatch_fallbacks': message.dispatch_fallbacks,
                          'step': message.step, 'reason': message.reason, 'robots': robots}
            self.state_received = time.monotonic()

    def set_plan(self, message):
        stamp(message.header)
        paths = {}
        for robot in message.robots:
            entry = {}
            for kind in ['independent', 'resolved']:
                path = getattr(robot, kind)
                stamp(path.header)
                for pose in path.poses:
                    stamp(pose.header)
                entry[kind] = [[finite(p.pose.position.x), finite(p.pose.position.y)] for p in path.poses]
            paths[robot.robot_id] = entry
        with self.lock:
            self.plan = {'plan_id': message.plan_id, 'valid': message.valid,
                         'initial_conflicts': message.initial_conflicts,
                         'final_conflicts': message.final_conflicts, 'paths': paths}

    def set_event(self, message):
        event = {'sim_time': stamp(message.header), 'event': message.event, 'job_id': message.job_id,
                 'robot_id': message.robot_id, 'detail': message.detail}
        with self.lock:
            self.events.append(event)
            del self.events[:-64]

    def set_jobs(self, message):
        stamp(message.header)
        with self.lock:
            self.job_status = {'accepting_jobs': message.accepting_jobs,
                               'mission_state': message.mission_state,
                               'jobs': [{key: getattr(job, key) for key in
                                         ['id', 'pickup', 'dropoff', 'robot_id', 'state', 'kind', 'requested_robot']}
                                        for job in message.jobs]}
            self.jobs_received = time.monotonic()

    def set_clock(self, value):
        value = finite(value)
        with self.lock:
            if self.clock is not None and value < self.clock:
                self.poses.clear()
                self.trails = {name: [] for name in self.robot_ids}
                self.plan = None
                self.jobs_received = self.state_received = 0.0
            self.clock, self.clock_received = value, time.monotonic()

    def set_pose(self, robot, stamp_value, x, y, yaw):
        values = [finite(v) for v in [stamp_value, x, y, yaw]]
        with self.lock:
            if robot not in self.robot_ids:
                return
            self.poses[robot] = dict(zip(['sim_time', 'x', 'y', 'yaw'], values), received=time.monotonic())
            trail = self.trails[robot]
            if not trail or math.hypot(x - trail[-1][0], y - trail[-1][1]) > 0.025:
                trail.append([x, y])
                del trail[:-3000]

    def info(self):
        with self.lock:
            return {'mode': self.mode, 'ready': self.map is not None and bool(self.robot_ids),
                    'map': self.map, 'stations': list(self.stations), 'controls_enabled': self.controls_enabled,
                    'control_token': self.control_token if self.controls_enabled else None,
                    'episode_id': self.state['episode_id'] if self.state else '', 'duration': 0,
                    'robots': list(self.robot_ids), 'position_source': 'Локализация ROS', 'run': self.run.name}

    def snapshot(self, _elapsed=0.0):
        with self.lock:
            current = time.monotonic()
            clock = self.clock if self.clock is not None else 0.0
            state = self.state or {'status': 'waiting', 'method': '', 'plan_id': 0, 'step': 0, 'robots': {}}
            plan = self.plan if self.plan and self.plan['valid'] and self.plan['plan_id'] == state['plan_id'] else {}
            robots = []
            for index, name in enumerate(self.robot_ids):
                sample = self.poses.get(name)
                paths = plan.get('paths', {}).get(name, {})
                robots.append({'id': name, 'color': COLORS[index % len(COLORS)], **state['robots'][name],
                               'pose': {k: v for k, v in sample.items() if k != 'received'} if sample else None,
                               'stale': not sample or not -0.1 <= clock - sample['sim_time'] <= 0.3 or
                                        current - sample['received'] > 1.0,
                               'trail': list(self.trails[name]), 'planned': paths.get('resolved', []),
                               'independent': paths.get('independent', [])})
            jobs = self.job_status or {'jobs': [], 'accepting_jobs': False}
            fresh = current - self.state_received < 1 and current - self.jobs_received < 1
            return {'mode': self.mode, 'sim_time': clock, 'elapsed': clock,
                    'status': state['status'], 'method': state['method'], 'robots': robots,
                    'dispatcher': state.get('dispatcher', ''), 'dispatch_fallbacks': state.get('dispatch_fallbacks', 0),
                    'delivered': sum(j['state'] in ['delivered', 'arrived'] for j in jobs['jobs']),
                    'total_jobs': len(jobs['jobs']), 'plan_id': state['plan_id'], 'step': state['step'],
                    'job_status': jobs['jobs'], 'accepting_jobs': bool(self.controls_enabled and fresh and
                        jobs['accepting_jobs'] and state['status'] == 'running'), 'coordinator_fresh': fresh,
                    'initial_conflicts': plan.get('initial_conflicts'), 'final_conflicts': plan.get('final_conflicts'),
                    'clock_fresh': self.clock_received is not None and current - self.clock_received < 1,
                    'events': list(self.events[-8:])}
