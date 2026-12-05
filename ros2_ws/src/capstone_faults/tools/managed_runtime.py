"""ROS lifecycle and host/simulator handshake for isolated fault trials.

The host owns the Docker simulator. ROS nodes and recorder stay in a separate
container, so freezing the simulator never freezes the safety watchdog.
"""
import collections
import csv
import json
import math
import os
from pathlib import Path
import re
import threading
import time
import uuid

import reaction


def atomic_json(path, value):
    path = Path(path)
    temporary = path.with_name(path.name + '.tmp')
    temporary.write_text(json.dumps(value, ensure_ascii=False) + '\n', encoding='utf-8')
    os.replace(temporary, path)


def seeded_world(text, seed):
    text, count = re.subn(r'(?m)^(\s*randomSeed )[+-]?\d+[ \t]*$',
                          lambda match: f'{match[1]}{int(seed)}', text)
    if count != 1:
        raise ValueError('expected exactly one randomSeed in warehouse.wbt')
    return text


def scenario_manifest(trial):
    # Coordinates are from warehouse.wbt; G1 map(0,0) = Webots(-8,0).
    # A long delivery instead of the short debug route leaves room for the
    # precommitted 5–25 s fault onsets. Never move an onset to force a valid trial.
    return {
        'schema_version': 1, 'episode_id': trial.trial_id,
        'split': 'fault', 'family': 'static_warehouse',
        'scenario_seed': trial.scenario_seed, 'horizon': 300.0,
        'initial_station': 'home',
        'stations': [
            {'id': 'home', 'x': 0.0, 'y': 0.0, 'yaw': 0.0},
            {'id': 'station_4', 'x': 16.8, 'y': -7.5, 'yaw': 0.0},
            {'id': 'station_1', 'x': -0.8, 'y': 7.5, 'yaw': 0.0},
        ],
        'jobs': [{'id': 'delivery', 'pickup': 'station_4', 'dropoff': 'station_1',
                  'release_time': 0.0, 'due_time': 290.0,
                  'pickup_service': 0.5, 'dropoff_service': 0.5}],
    }


def bridge_request(directory, operation, timeout=12.0):
    """Request a real Docker pause/unpause from the host, with a unique ack."""
    if operation not in ('pause', 'resume'):
        raise ValueError(operation)
    directory = Path(directory)
    token = uuid.uuid4().hex
    before = time.monotonic()
    atomic_json(directory / 'clock-request.json', {'token': token, 'operation': operation})
    deadline = before + timeout
    while time.monotonic() < deadline:
        try:
            reply = json.loads((directory / 'clock-reply.json').read_text(encoding='utf-8'))
        except FileNotFoundError:
            reply = {}
        if reply.get('token') == token:
            if not reply.get('ok'):
                raise RuntimeError(f'{operation} failed: {reply.get("error")}')
            # Do not assume the host's monotonic clock has the same epoch as
            # the ROS container (e.g. Docker Desktop). The host operation's own
            # bracket is retained separately in clock-operations.jsonl.
            return before, time.monotonic()
        time.sleep(0.02)
    raise TimeoutError(f'host did not acknowledge simulator {operation}')


def stamp_seconds(stamp):
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


class RosRecorder:
    """Steady-clock command trace, fresh G1 samples and acknowledged G5 services."""
    def __init__(self):
        import rclpy
        from rclpy.action import ActionClient
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import qos_profile_sensor_data
        from geometry_msgs.msg import TwistStamped, PoseWithCovarianceStamped
        from diagnostic_msgs.msg import DiagnosticArray
        from nav_msgs.msg import Odometry
        from nav2_msgs.action import FollowPath, ComputePathToPose
        from rosgraph_msgs.msg import Clock
        from std_srvs.srv import Trigger
        from rcl_interfaces.srv import SetParametersAtomically

        self.rclpy = rclpy
        self.context = Context()
        rclpy.init(context=self.context)
        self.node = rclpy.create_node('g4_fault_recorder', context=self.context, enable_rosout=False)
        self.lock = threading.Lock()
        self.samples = []
        self.odom_samples = []
        self.mission_events = []
        self.pose_samples = collections.deque(maxlen=3)
        self.reason = 'UNKNOWN'
        self.clock = None
        self.g1 = None
        self.mission = None
        self.odom = None
        self.node.create_subscription(TwistStamped, '/cmd_vel', self._cmd, 10)
        self.node.create_subscription(DiagnosticArray, '/diagnostics', self._diag, 10)
        self.node.create_subscription(DiagnosticArray, '/mission/status', self._mission, 10)
        self.node.create_subscription(PoseWithCovarianceStamped, '/localization/pose', self._pose, 5)
        self.node.create_subscription(Odometry, '/state/odom', self._odom, 5)
        self.node.create_subscription(Clock, '/clock', self._clock, qos_profile_sensor_data)
        self.control = ActionClient(self.node, FollowPath, '/control/follow_path')
        self.planning = ActionClient(self.node, ComputePathToPose, '/planning/compute_path')
        self.start_client = self.node.create_client(Trigger, '/mission/start')
        self.cancel_client = self.node.create_client(Trigger, '/mission/cancel')
        self.param_client = self.node.create_client(SetParametersAtomically, '/fault_injector/set_parameters_atomically')
        self.Trigger = Trigger
        self.SetParametersAtomically = SetParametersAtomically
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        self.thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.thread.start()

    def _cmd(self, msg):
        with self.lock:
            self.samples.append(reaction.Sample(time.monotonic(), float(msg.twist.linear.x),
                                                float(msg.twist.angular.z), self.reason))

    def _diag(self, msg):
        now = time.monotonic()
        with self.lock:
            for status in msg.status:
                if status.name == 'capstone_safety/safety_monitor':
                    self.reason = status.message or 'UNKNOWN'
                elif status.name == 'g1_localization':
                    self.g1 = (now, status.message, {kv.key: kv.value for kv in status.values})

    def _mission(self, msg):
        now = time.monotonic()
        with self.lock:
            for status in msg.status:
                if status.name == 'capstone_mission/mission':
                    values = {kv.key: kv.value for kv in status.values}
                    self.mission = (now, status.message, values)
                    self.mission_events.append({'t': now, 'state': status.message, **values})

    def _clock(self, msg):
        with self.lock:
            self.clock = (time.monotonic(), stamp_seconds(msg.clock))

    def _pose(self, msg):
        if msg.header.frame_id != 'map':
            return
        p = msg.pose.pose.position
        if not all(math.isfinite(x) for x in (p.x, p.y, p.z)):
            return
        stamp = stamp_seconds(msg.header.stamp)
        with self.lock:
            if self.pose_samples and stamp <= self.pose_samples[-1][1]:
                if stamp < self.pose_samples[-1][1]:
                    self.pose_samples.clear()
                else:
                    return
            self.pose_samples.append((time.monotonic(), stamp))

    def _odom(self, msg):
        if msg.header.frame_id != 'odom' or msg.child_frame_id != 'base_link':
            return
        v, w = float(msg.twist.twist.linear.x), float(msg.twist.twist.angular.z)
        if not math.isfinite(v) or not math.isfinite(w):
            return
        with self.lock:
            self.odom = (time.monotonic(), stamp_seconds(msg.header.stamp), v, w)
            self.odom_samples.append(self.odom)

    def snapshot(self):
        with self.lock:
            return list(self.samples)

    def clock_stamp(self):
        with self.lock:
            return None if self.clock is None else self.clock[1]

    def _wait(self, predicate, timeout, description, process=None):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if process is not None and process.poll() is not None:
                raise RuntimeError(f'launch exited while waiting for {description}')
            if predicate():
                return
            time.sleep(0.02)
        raise TimeoutError(f'timed out waiting for {description}')

    def _ready(self, trial):
        # G5 checks actions, odom, localization, scan/grid and safety diagnostics.
        # Independently require three distinct, recent G1 poses on advancing /clock.
        now = time.monotonic()
        with self.lock:
            if not self.clock or not self.g1 or not self.mission or len(self.pose_samples) != 3:
                return False
            clock_received, clock = self.clock
            g1_received, _, g1 = self.g1
            mission_received, state, mission = self.mission
            if not (clock > 0 and now - clock_received < 1.0 and now - g1_received < 2.0
                    and now - mission_received < 2.0 and state == 'idle'
                    and g1.get('initialized') == 'true' and g1.get('map_received') == 'true'
                    and mission.get('scenario_id') == trial.trial_id
                    and mission.get('scenario_seed') == str(trial.scenario_seed)
                    and mission.get('ready_for_start') == 'true'
                    and mission.get('robot_stopped') == 'true'):
                return False
            if not all(now - received < 1.0 and -0.15 <= clock - stamp <= 0.5
                       for received, stamp in self.pose_samples):
                return False
        return self.control.server_is_ready() and self.planning.server_is_ready()

    def wait_ready(self, trial, process, timeout=90.0):
        self._wait(lambda: self._ready(trial), timeout,
                   'fresh G1 poses, idle G5 and navigation actions', process)

    def write_readiness(self, directory):
        with self.lock:
            data = {'clock': self.clock, 'g1': self.g1, 'mission': self.mission,
                    'fresh_poses': list(self.pose_samples)}
        atomic_json(Path(directory) / 'readiness.json', data)

    def _service(self, client, request, name, timeout=5.0):
        if not client.wait_for_service(timeout_sec=timeout):
            raise TimeoutError(f'{name} service unavailable')
        future = client.call_async(request)
        self._wait(future.done, timeout, name)
        response = future.result()
        if response is None:
            raise RuntimeError(f'{name} returned no response')
        return response

    def _trigger(self, client, name):
        response = self._service(client, self.Trigger.Request(), name)
        if not response.success:
            raise RuntimeError(f'{name} rejected: {response.message}')

    def start_mission(self, trial, process):
        before = time.monotonic()
        self._trigger(self.start_client, '/mission/start')
        acknowledged = time.monotonic()

        def running():
            with self.lock:
                if not self.mission:
                    return False
                stamp, state, fields = self.mission
                return (stamp >= before and state == 'running'
                        and fields.get('scenario_id') == trial.trial_id
                        and fields.get('scenario_seed') == str(trial.scenario_seed)
                        and fields.get('episode_id', '').startswith(trial.trial_id + '-'))
        self._wait(running, 5.0, 'G5 running status for this trial', process)
        return acknowledged

    def set_injector(self, name, value):
        from rclpy.parameter import Parameter
        request = self.SetParametersAtomically.Request()
        request.parameters = [Parameter(name, value=value).to_parameter_msg()]
        before = time.monotonic()
        response = self._service(self.param_client, request, '/fault_injector/set_parameters_atomically')
        if not response.result.successful:
            raise RuntimeError(f'injector rejected {name}: {response.result.reason}')
        return before, time.monotonic()

    def stop_mission(self):
        def state():
            with self.lock:
                if self.mission and time.monotonic() - self.mission[0] < 2.0:
                    return self.mission[1]
            return None
        self._wait(lambda: state() is not None, 4.0, 'fresh G5 status for shutdown')
        if state() == 'running':
            # A mission may finish on the same tick as cancellation. Check its
            # observed terminal state rather than treating a rejected call as success.
            response = self._service(self.cancel_client, self.Trigger.Request(), '/mission/cancel')
            if not response.success:
                self._wait(lambda: state() in ('completed', 'cancelled', 'fault', 'cancelling'),
                           2.0, f'G5 terminal/cancelling status after rejected cancel: {response.message}')
        terminal = ('idle', 'completed', 'cancelled', 'fault')
        self._wait(lambda: state() in terminal, 12.0, 'G5 terminal state')
        quiet_since = None

        def stopped():
            nonlocal quiet_since
            now = time.monotonic()
            with self.lock:
                odom = self.odom
                clock = self.clock
                last = self.samples[-1] if self.samples else None
                quiet = (odom is not None and clock is not None and last is not None
                         and now - odom[0] < 0.5 and now - clock[0] < 0.5
                         and -0.15 <= clock[1] - odom[1] <= 0.5
                         and now - last.t < 0.5 and abs(last.v) <= reaction.V_EPS
                         and abs(last.w) <= reaction.W_EPS and abs(odom[2]) < 0.05 and abs(odom[3]) < 0.1)
            if not quiet:
                quiet_since = None
                return False
            if quiet_since is None:
                quiet_since = now
            return now - quiet_since >= 0.2

        self._wait(stopped, 8.0, 'fresh odometry and zero safety commands after mission stop')
        return state()

    def write_evidence(self, directory):
        directory = Path(directory)
        with self.lock:
            odom = list(self.odom_samples)
            events = list(self.mission_events)
        with (directory / 'odometry.csv').open('w', newline='', encoding='utf-8') as stream:
            writer = csv.writer(stream)
            writer.writerow(['t', 'stamp_sim', 'v', 'w'])
            writer.writerows(odom)
        with (directory / 'mission-status.jsonl').open('w', encoding='utf-8') as stream:
            for event in events:
                stream.write(json.dumps(event, ensure_ascii=False) + '\n')

    def close(self):
        self.executor.shutdown(timeout_sec=2.0)
        self.thread.join(timeout=3.0)
        self.node.destroy_node()
        self.rclpy.shutdown(context=self.context)
