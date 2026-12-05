"""Проверяем настоящие методы выполнения фикстуры и свежести данных с управляемыми часами.

Подменяется только связующий код ROS. Цикл управления, проверки свежести, цели
маршрута и срок восстановления берутся прямо из drive.py без изменений.
Тесты не запускают симулятор, ROS-граф или настоящего издателя команд.
"""
import ast
import math
from pathlib import Path
import tempfile
import types
import unittest


def controller_module(run_directory):
    source = Path(__file__).with_name('drive.py')
    tree = ast.parse(source.read_text(encoding='utf-8'))
    body = []
    for item in tree.body:
        if isinstance(item, ast.Assign) and any(
                isinstance(target, ast.Name) and target.id in ('MAX_W', 'ROUTE_TOL')
                for target in item.targets):
            body.append(item)
        if isinstance(item, ast.FunctionDef) and item.name in ('angle', 'stamp', 'require', 'route_distance'):
            body.append(item)
        if isinstance(item, ast.ClassDef) and item.name == 'Drive':
            item.bases = []
            item.body = [method for method in item.body
                         if isinstance(method, ast.FunctionDef)
                         and method.name in ('ready', 'run', 'setpoint', 'progress', 'sample',
                                             'refresh_control_pose', 'on_control_odom', 'on_pose',
                                             'on_diagnostics', 'hold_obstacle', 'close_obstacle_hold')]
            body.append(item)
    module = types.ModuleType('actual_drive_control')
    module.math = math
    module.RUN = run_directory
    module.Time = type('Time', (), {'from_msg': staticmethod(lambda stamp: stamp)})
    module.TransformException = type('TransformException', (RuntimeError,), {})
    module.time = types.SimpleNamespace()
    module.spin_timeouts = []

    def spin_once(node, timeout_sec):
        module.spin_timeouts.append(timeout_sec)
        node.spin_tick()

    module.rclpy = types.SimpleNamespace(spin_once=spin_once)
    exec(compile(ast.Module(body=body, type_ignores=[]), str(source), 'exec'), module.__dict__)
    return module


def harness(module, *, recover_at, timeout, recent_arrival_with_old_stamp=False):
    class Controller(module.Drive):
        def __init__(self):
            self.elapsed = 0.
            module.time.monotonic = lambda: 100. + self.elapsed
            module.time.time = lambda: 1000. + self.elapsed
            self.wall_limit = self.sim_limit = 20.
            self.input_recovery_timeout = timeout
            self.control_wall_period = .048
            self.pose_source = 'localization'
            self.control_odom = None
            self.obstacle_recovery_timeout = 0.
            self.obstacle_hold = None
            self.obstacle_holds = []
            self.cancel = False
            self.error = None
            self.latest = {}
            self.clock = None
            self.pose = (0., 0., 0.)
            self.route = [(0., 0.), (1., 0.)]
            self.start_yaw = 0.
            self.goal = 1
            self.turn = True
            self.max_v = .15
            self.localized = True
            self.safety = 'OK'
            self.ranges = (1., 2.)
            self.nearest_scan = None
            self.sensor_pauses = []
            self.trace = []
            self.reached = []
            self.timing = {}
            self.sent = []
            self.command = types.SimpleNamespace(get_subscription_count=lambda: 1)
            self.buffer = types.SimpleNamespace(can_transform=lambda *_: True)

        def spin_tick(self):
            self.elapsed = round(self.elapsed + .1, 8)
            nanos = round(self.elapsed * 1_000_000_000)
            self.clock = types.SimpleNamespace(sec=nanos // 1_000_000_000,
                                              nanosec=nanos % 1_000_000_000)
            now, sim = module.time.monotonic(), module.stamp(self.clock)
            for name in ('clock', 'imu', 'scan', 'applied', 'safety'):
                self.latest[name] = (now, sim)
            if self.elapsed < .2 or (recover_at is not None and self.elapsed >= recover_at):
                self.latest['odom'] = (now, sim)
            elif recent_arrival_with_old_stamp:
                self.latest['odom'] = (now, self.latest['odom'][1])
            if recover_at is not None and self.elapsed >= recover_at:
                self.pose = (.1 if self.elapsed < recover_at + .4 else 1., 0., 0.)

        def get_publishers_info_by_topic(self, _):
            return [types.SimpleNamespace(node_name='safety_monitor')]

        def get_subscriptions_info_by_topic(self, _):
            return [types.SimpleNamespace(node_name='safety_monitor', node_namespace='/')]

        def count_publishers(self, _):
            return 1

        def send(self, velocity=0., angular=0.):
            self.sent.append((self.elapsed, velocity, angular,
                              self.clock is not None and self.ready(
                                  module.time.monotonic(), module.stamp(self.clock))))

    return Controller()


class InputRecoveryTest(unittest.TestCase):
    def test_obstacle_recovery_holds_zero_until_fresh_clear_scan_and_g4_ok(self):
        with tempfile.TemporaryDirectory() as folder:
            module = controller_module(Path(folder))
            node = harness(module, recover_at=.2, timeout=10.)
            node.obstacle_recovery_timeout = 2.
            tick = node.spin_tick

            def hazard_tick():
                tick()
                node.pose = (0. if node.elapsed < .2 else .1 if node.elapsed < 1.3 else 1., 0., 0.)
                # Близкое отражение уже исчезло, но G4 ещё запрещает движение.
                node.ranges = (.3, .4) if .3 <= node.elapsed < .7 else (1., 2.)
                node.safety = 'COLLISION_RISK' if .3 <= node.elapsed < .9 else 'OK'
                if .7 <= node.elapsed < 1.:
                    # Ни старого свободного скана, ни одного статуса G4 OK недостаточно.
                    node.latest['scan'] = (100.3, .3)

            node.spin_tick = hazard_tick
            node.run()
            held = [row for row in node.sent if .3 <= row[0] < 1.]
            self.assertTrue(held)
            self.assertTrue(all(v == 0 and w == 0 for _, v, w, _ in held))
            self.assertTrue(any(t >= 1. and v > 0 for t, v, _, _ in node.sent))
            self.assertEqual(len(node.obstacle_holds), 1)
            self.assertTrue(node.obstacle_holds[0]['completed'])
            self.assertIn('G4_COLLISION_RISK', node.obstacle_holds[0]['reason_counts'])
            self.assertLess(node.obstacle_holds[0]['duration_wall_s'], 2.)

    def test_persistent_obstacle_times_out_and_default_g4_hazard_is_fatal(self):
        for cause in ('G4', 'near', 'front'):
            with self.subTest(cause=cause), tempfile.TemporaryDirectory() as folder:
                module = controller_module(Path(folder))
                node = harness(module, recover_at=.2, timeout=10.)
                node.obstacle_recovery_timeout = 2.
                tick = node.spin_tick

                def hazard_tick():
                    tick()
                    node.pose = (0. if node.elapsed < .2 else .1, 0., 0.)
                    if node.elapsed >= .3:
                        node.ranges = (.3, 2.) if cause == 'near' else (1., .4) if cause == 'front' else (1., 2.)
                        node.safety = 'COLLISION_RISK' if cause == 'G4' else 'OK'

                node.spin_tick = hazard_tick
                with self.assertRaisesRegex(RuntimeError, 'obstacle did not clear within recovery timeout'):
                    node.run()
                self.assertTrue(all(v == 0 and w == 0 for t, v, w, _ in node.sent if t >= .3))
                hold = node.obstacle_holds[0]
                self.assertFalse(hold['completed'])
                self.assertGreaterEqual(hold['duration_wall_s'], 2.)
                self.assertLess(hold['duration_wall_s'], 2.11)
        with tempfile.TemporaryDirectory() as folder:
            module = controller_module(Path(folder))
            node = harness(module, recover_at=.2, timeout=10.)
            msg = types.SimpleNamespace(status=[types.SimpleNamespace(
                name='capstone_safety/safety_monitor', message='COLLISION_RISK')],
                header=types.SimpleNamespace(stamp=types.SimpleNamespace(sec=1, nanosec=0)))
            node.on_diagnostics(msg)
            self.assertEqual(node.error, 'G4: COLLISION_RISK')

    def test_readonly_recorder_does_not_count_as_second_safety_consumer(self):
        with tempfile.TemporaryDirectory() as folder:
            module = controller_module(Path(folder))
            node = harness(module, recover_at=2.2, timeout=10.)
            node.latest = {name: (101., 20.)
                           for name in ('clock', 'odom', 'imu', 'scan', 'applied', 'safety')}
            endpoint = lambda name, namespace='/': types.SimpleNamespace(
                node_name=name, node_namespace=namespace)
            subscribers = [endpoint('safety_monitor'), endpoint('g1_mapping_evaluation_recorder')]
            node.get_subscriptions_info_by_topic = lambda _: subscribers
            self.assertTrue(node.ready(101., 20.))
            subscribers.pop(0)
            self.assertFalse(node.ready(101., 20.))
            subscribers += [endpoint('safety_monitor'), endpoint('safety_monitor')]
            self.assertFalse(node.ready(101., 20.))

    def test_fast_wall_heartbeat_does_not_bypass_sensor_freshness(self):
        with tempfile.TemporaryDirectory() as folder:
            module = controller_module(Path(folder))
            node = harness(module, recover_at=2.2, timeout=10.)
            now, sim = 101., 20.
            node.latest = {name: (now, sim) for name in ('clock', 'odom', 'imu', 'scan', 'applied')}
            # При большом ускорении симуляции сигнал с периодом в секунду реального времени может
            # отставать на много секунд симуляции, хотя фактически получен недавно.
            node.latest['safety'] = (100., 0.)
            self.assertTrue(node.ready(now, sim))
            for name in ('odom', 'imu', 'scan', 'applied'):
                for stale in ((now-.41, sim), (now, sim-.41)):
                    with self.subTest(source=name, stale=stale):
                        node.latest[name] = stale
                        self.assertFalse(node.ready(now, sim))
                        node.latest[name] = (now, sim)
            node.latest['safety'] = (now-2.6, sim)
            self.assertFalse(node.ready(now, sim))

    def test_slam_tf_composes_at_odom_stamp_and_does_not_refresh_old_input(self):
        with tempfile.TemporaryDirectory() as folder:
            module = controller_module(Path(folder))
            node = harness(module, recover_at=2.2, timeout=10.)
            node.pose_source = 'slam_tf'
            s = types.SimpleNamespace
            stamp = s(sec=12, nanosec=34)
            odom = s(header=s(frame_id='odom', stamp=stamp), child_frame_id='base_link',
                     pose=s(pose=s(position=s(x=1., y=2.), orientation=s(x=0., y=0., z=0., w=1.))))
            transform = s(transform=s(translation=s(x=10., y=20.),
                                      rotation=s(x=0., y=0., z=math.sqrt(.5), w=math.sqrt(.5))))
            requested = []

            def lookup(target, source, requested_stamp):
                requested.append((target, source, requested_stamp))
                return transform

            node.buffer.lookup_transform = lookup
            node.on_control_odom(odom)
            node.refresh_control_pose()
            self.assertEqual(requested, [('map', 'odom', stamp)])
            self.assertAlmostEqual(node.pose[0], 8.)
            self.assertAlmostEqual(node.pose[1], 21.)
            self.assertAlmostEqual(node.pose[2], math.pi/2)
            original_pose = node.pose
            node.on_pose(None)  # Глобальная оценка G1 намеренно игнорируется.
            self.assertEqual(node.pose, original_pose)
            receipt = node.latest['odom']
            node.elapsed = 1.
            node.refresh_control_pose()
            self.assertEqual(node.latest['odom'], receipt)
            node.latest.update({name: (101., 12.) for name in ('clock', 'imu', 'scan', 'applied', 'safety')})
            self.assertFalse(node.ready(101., 12.))

            def missing(*_):
                raise module.TransformException('not available at requested stamp')

            node.buffer.lookup_transform = missing
            node.refresh_control_pose()
            self.assertFalse(node.localized)
            self.assertNotIn('odom', node.latest)
            node.on_diagnostics(s(status=[s(name='g1_localization', message='accepted')]))
            self.assertFalse(node.localized)

    def test_missing_timestamped_slam_tf_holds_zero_until_recovery(self):
        with tempfile.TemporaryDirectory() as folder:
            module = controller_module(Path(folder))
            node = harness(module, recover_at=2.2, timeout=10.)
            node.pose_source = 'slam_tf'
            node.control_wall_period = .005
            s = types.SimpleNamespace
            original_tick = node.spin_tick

            def tick():
                original_tick()
                node.on_control_odom(s(header=s(frame_id='odom', stamp=node.clock), child_frame_id='base_link',
                    pose=s(pose=s(position=s(x=node.pose[0], y=0.),
                                  orientation=s(x=0., y=0., z=0., w=1.)))))

            def lookup(*_):
                if .2 <= node.elapsed < 2.2:
                    raise module.TransformException('TF delayed')
                return s(transform=s(translation=s(x=0., y=0.), rotation=s(x=0., y=0., z=0., w=1.)))

            node.spin_tick = tick
            node.buffer.lookup_transform = lookup
            node.run()
            waiting = [row for row in node.sent if .2 <= row[0] < 2.2]
            self.assertTrue(waiting)
            self.assertTrue(all(v == 0 and w == 0 for _, v, w, _ in waiting))
            self.assertTrue(any(t >= 2.2 and v > 0 for t, v, _, _ in node.sent))
            self.assertTrue(all(timeout <= .005 for timeout in module.spin_timeouts))

    def test_waits_at_zero_and_resumes_only_after_fresh_pose(self):
        for old_stamp in (False, True):
            with self.subTest(recent_arrival_with_old_stamp=old_stamp), tempfile.TemporaryDirectory() as folder:
                module = controller_module(Path(folder))
                node = harness(module, recover_at=2.2, timeout=10.,
                               recent_arrival_with_old_stamp=old_stamp)
                node.run()
                stale_commands = [row for row in node.sent if not row[3]]
                self.assertGreater(len(stale_commands), 12)
                self.assertTrue(all(v == 0 and w == 0 for _, v, w, _ in stale_commands))
                self.assertTrue(any(t < .5 and v > 0 for t, v, _, _ in node.sent))
                self.assertTrue(any(t >= 2.2 and v > 0 and fresh
                                    for t, v, _, fresh in node.sent))
                self.assertEqual(len(node.sensor_pauses), 1)
                self.assertGreater(node.sensor_pauses[0], 1.25)
                self.assertLess(node.sensor_pauses[0], 10.)
                self.assertIn('settled', node.timing)

    def test_unrecovered_input_fails_within_configured_bound_while_sending_zero(self):
        for timeout in (1.25, 10.):
            with self.subTest(timeout=timeout), tempfile.TemporaryDirectory() as folder:
                module = controller_module(Path(folder))
                node = harness(module, recover_at=None, timeout=timeout)
                with self.assertRaisesRegex(RuntimeError, 'stale control input did not recover'):
                    node.run()
                stale_commands = [row for row in node.sent if not row[3]]
                self.assertTrue(stale_commands)
                self.assertTrue(all(v == 0 and w == 0 for _, v, w, _ in stale_commands))
                stale_duration = stale_commands[-1][0] - stale_commands[0][0]
                self.assertGreaterEqual(stale_duration + 1e-8, timeout)
                self.assertLessEqual(stale_duration, timeout + .11)
                self.assertEqual(node.sensor_pauses, [])
                self.assertNotIn('settled', node.timing)


if __name__ == '__main__':
    unittest.main()
