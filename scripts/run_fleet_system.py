#!/usr/bin/env python3
"""Проверить CBS/ECBS и распределение заявок на настоящих роботах Webots."""
import argparse
import hashlib
import json
import os
import math
from pathlib import Path
import subprocess
import shutil
import sys
import time

from run_g5_system import ROOT, SystemRun
from warehouse_fleet import prepare_warehouse, seed_asset_cache, warehouse_display_stations
import yaml


class FleetRun(SystemRun):
    def __init__(self, args):
        super().__init__(args)
        # Keep synchronous DDS writes out of the Webots step/control loop when
        # a dashboard or ros2 topic observer joins. Respect an explicit override.
        self.env.setdefault('RMW_FASTRTPS_PUBLICATION_MODE', 'ASYNCHRONOUS')

    def capture_failure_processes(self):
        """Record only this run's process tree before cleanup destroys evidence."""
        rows = subprocess.check_output(['ps', '-e', '-o', 'pid=,ppid='], text=True).splitlines()
        tree = [tuple(map(int, row.split())) for row in rows]
        owned = {p.pid for _, p, _ in self.processes if p.poll() is None}
        while True:
            expanded = owned | {pid for pid, parent in tree if parent in owned}
            if expanded == owned:
                break
            owned = expanded
        if owned:
            with (self.output / 'failure-processes.txt').open('w') as stream:
                subprocess.run(['ps', '-L', '-p', ','.join(map(str, sorted(owned))),
                                '-o', 'pid,tid,stat,pcpu,wchan:32,comm'], stdout=stream, check=False)

    def stop_after_failed_audit(self, coordinator):
        # Keep physics and feedback alive while G4/coordinator confirm the stop.
        # Killing the bridge first made every early audit failure an unconfirmed stop.
        try:
            self.capture_failure_processes()
        except (OSError, subprocess.SubprocessError) as error:
            print(f'Не удалось сохранить снимок процессов: {error}', file=sys.stderr)
        if coordinator.poll() is None:
            client = self.start('audit_failure_cancel', ['ros2', 'service', 'call', '/fleet/cancel',
                                'std_srvs/srv/Trigger', '{}'], essential=False)
            deadline = time.monotonic() + 8
            while coordinator.poll() is None and time.monotonic() < deadline:
                time.sleep(.1)
            if client.poll() is None:
                client.terminate()

    def hold_failed_dashboard(self):
        if not self.args.interactive or not self.args.dashboard or self.args.dashboard_exit_on_complete:
            return
        report = self.output / 'runtime/fleet_episode.yaml'
        if not report.exists() or not yaml.safe_load(report.read_text()).get('physical_stop_confirmed_by_odometry'):
            return
        live = {name: process for name, process, _ in self.processes}
        if any(name not in live or live[name].poll() is not None for name in ('webots', 'dashboard')):
            return
        print('Проверка FAILED сохранена. Остановка роботов подтверждена; окно и панель '
              'оставлены для диагностики. Приём заявок закрыт. Ctrl-C завершает стенд.', flush=True)
        while live['dashboard'].poll() is None:
            self.check_stack()
            time.sleep(.2)

    def failure_reason(self):
        reasons = []
        for relative, key in [('runtime/fleet_episode.yaml', 'terminal_reason'),
                              ('physical/audit.yaml', 'reason')]:
            try:
                report = yaml.safe_load((self.output / relative).read_text())
                reason = report.get(key) if isinstance(report, dict) else None
                if reason and reason not in reasons:
                    reasons.append(str(reason))
            except (OSError, yaml.YAMLError):
                pass
        return '; '.join(reasons) or 'причина ещё не записана'

    def verify_execution_graph(self, robots):
        """Check command ownership and per-robot actions before allowing movement."""
        import rclpy
        from rclpy.action.graph import get_action_server_names_and_types_by_node
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor

        context = Context()
        rclpy.init(args=[], context=context, domain_id=self.args.domain)
        node = rclpy.create_node('fleet_execution_contract', context=context)
        executor = SingleThreadedExecutor(context=context)
        executor.add_node(node)
        expected_controller = 'control' if self.args.controller == 'g4' else 'controller_server'
        expected_raw = 'control' if self.args.controller == 'g4' else 'nav2_contracts'
        deadline = time.monotonic() + 20
        report = {}
        try:
            while True:
                self.check_stack()
                report = {}
                valid = True
                nodes = node.get_node_names_and_namespaces()
                for robot in robots:
                    namespace = '/' + robot['id']
                    entry = {}
                    for topic, owner in [('control/cmd_vel_raw', expected_raw),
                                         ('cmd_vel', 'safety_monitor')]:
                        publishers = node.get_publishers_info_by_topic(namespace + '/' + topic)
                        entry[topic] = [info.node_namespace + '/' + info.node_name
                                        for info in publishers]
                        valid &= entry[topic] == [namespace + '/' + owner]
                    action = namespace + '/control/follow_path'
                    servers = []
                    for name, ns in nodes:
                        if ns != namespace:
                            continue
                        actions = get_action_server_names_and_types_by_node(node, name, ns)
                        if any(topic == action and 'nav2_msgs/action/FollowPath' in types
                               for topic, types in actions):
                            servers.append(ns + '/' + name)
                    entry['follow_path_servers'] = servers
                    valid &= servers == [namespace + '/' + expected_controller]
                    report[robot['id']] = entry
                # Absolute G4 endpoints would mix robots if remapping were missing.
                valid &= not node.get_publishers_info_by_topic('/control/cmd_vel_raw')
                if valid:
                    (self.output / 'execution_graph.json').write_text(json.dumps(report, indent=2))
                    print(f'Execution contract verified: {self.args.controller}, {len(robots)} robots',
                          flush=True)
                    return
                if time.monotonic() >= deadline:
                    raise RuntimeError(f'Не выполнен контракт исполнителя флота: {report}')
                executor.spin_once(timeout_sec=0.1)
        finally:
            executor.shutdown()
            node.destroy_node()
            rclpy.shutdown(context=context)

    def save_provenance(self):
        folders = ['simulation/fleet', 'ros2_ws/src/capstone_fleet',
                   'ros2_ws/src/capstone_fleet_runtime', 'ros2_ws/src/capstone_nav2',
                   'ros2_ws/src/capstone_webots_bridge', 'ros2_ws/src/capstone_safety',
                   'ros2_ws/src/capstone_control', 'ros2_ws/src/capstone_fleet_interfaces']
        sources = [path for folder in folders for path in (ROOT / folder).rglob('*')
                   if path.is_file() and '__pycache__' not in path.parts]
        sources += [Path(__file__).resolve(), ROOT / 'scripts/warehouse_fleet.py',
                    ROOT / 'simulation/worlds/warehouse.wbt', ROOT / 'scripts/evaluate_fleet.py',
                    ROOT / 'scripts/fleet_evidence.py', ROOT / 'scripts/run_g5_system.py',
                    ROOT / 'ros2_ws/src/capstone_mission/src/dispatch.cpp',
                    ROOT / 'ros2_ws/src/capstone_mission/include/capstone_mission/dispatch.hpp',
                    ROOT / 'scripts/run_fleet_system.sh']
        if self.args.dashboard:
            sources += [ROOT / 'scripts/fleet_dashboard.py', ROOT / 'scripts/fleet_live_data.py']
            sources += sorted((ROOT / 'web/fleet-dashboard').glob('*'))
        if self.args.rviz:
            sources += [ROOT / 'rviz/fleet.rviz', ROOT / 'scripts/fleet_rviz_relay.py']
        commit = os.environ.get('CAPSTONE_GIT_COMMIT') or subprocess.check_output(['git', 'rev-parse', 'HEAD'], cwd=ROOT, text=True).strip()
        versions = {}
        for package in ['nav2_controller', 'nav2_amcl']:
            import xml.etree.ElementTree as tree
            manifest = Path('/opt/ros/jazzy/share') / package / 'package.xml'
            versions[package] = tree.parse(manifest).getroot().findtext('version')
        (self.output / 'provenance.json').write_text(json.dumps({
            'scope': 'multi_robot_Webots_physics_Nav2_CBS_ECBS_dispatch',
            'code_commit': commit, 'worktree_dirty': (
                os.environ['CAPSTONE_GIT_DIRTY'] == '1' if 'CAPSTONE_GIT_DIRTY' in os.environ
                else bool(subprocess.check_output(['git', 'status', '--porcelain'], cwd=ROOT, text=True))),
            'method': self.args.method, 'weight': self.args.weight, 'world': self.args.world,
            'controller': self.args.controller,
            'dispatcher': self.args.dispatcher,
            'dispatch_model_sha256': hashlib.sha256(self.args.dispatch_model.read_bytes()).hexdigest()
                if self.args.dispatcher == 'dqn' and self.args.dispatch_model.is_file() else None,
            'interactive': self.args.interactive,
            'input_timeout': self.args.input_timeout,
            'dds_publication_mode': self.env['RMW_FASTRTPS_PUBLICATION_MODE'],
            'g4_controller': 'pure_pursuit' if self.args.controller == 'g4' else None,
            'ros_domain_id': self.args.domain, 'webots': 'R2025a', 'versions': versions,
            'command': sys.argv,
            'source_sha256': {str(path.relative_to(ROOT)): hashlib.sha256(
                path.read_bytes()).hexdigest() for path in sorted(sources)},
        }, indent=2) + '\n')

    def run(self):
        scenario_path = self.args.manifest.resolve()
        scenario = yaml.safe_load(scenario_path.read_text())
        if self.args.world == 'warehouse-tiago':
            scenario['display_stations'] = warehouse_display_stations(scenario['stations'])
        if self.args.interactive:
            scenario['jobs'] = []
            scenario['interactive'] = True
            scenario['horizon'] = self.args.timeout
        robots = scenario['robots']
        wrong_fleet = len(robots) != 2 or {robot['id'] for robot in robots} != {
            'robot_1', 'robot_2'}
        if self.args.world == 'fleet' and wrong_fleet:
            raise RuntimeError(
                'Этот физический мир содержит robot_1 и robot_2; нужен их сценарий.')
        stations = {station['id']: station for station in scenario['stations']}
        if self.args.dispatcher == 'dqn' and self.args.dispatch_model.is_file():
            shutil.copyfile(self.args.dispatch_model, self.output / 'dispatch_model.json')
            self.args.dispatch_model = self.output / 'dispatch_model.json'
        self.save_provenance()
        scenario_path = self.output / 'scenario.yaml'
        scenario_path.write_text(yaml.safe_dump(scenario, sort_keys=False))
        world = ROOT / 'simulation/fleet/warehouse.wbt'
        map_path = ROOT / 'simulation/fleet/map.yaml'
        if self.args.world == 'warehouse-tiago':
            world, map_path = prepare_warehouse(self.output, scenario, self.args.controller,
                display_fps=self.args.gui_fps if self.args.gui or self.args.capture else None)
        if self.args.dashboard:
            dashboard = self.start('dashboard', [
                '/usr/bin/python3', ROOT / 'scripts/fleet_dashboard.py',
                '--run', self.output, '--mode', 'live',
                '--port', self.args.dashboard_port, '--domain', self.args.domain])
            print(f'Панель флота: http://127.0.0.1:{self.args.dashboard_port}', flush=True)
        port = str(12400 + self.args.domain)
        webots_env = self.env.copy()
        webots_env['WEBOTS_ORIGINAL_LD_LIBRARY_PATH'] = webots_env.get('LD_LIBRARY_PATH', '')
        webots_env['LD_LIBRARY_PATH'] = (
            str(self.webots / 'lib/webots') + ':' + webots_env.get('LD_LIBRARY_PATH', ''))
        webots_env['WEBOTS_TMPDIR'] = '/tmp'
        webots_env['QT_QPA_PLATFORM'] = 'xcb'
        if self.args.world == 'warehouse-tiago':
            cache = ROOT / '.cache/warehouse-webots-assets'
            seed_asset_cache(cache)
            webots_env['XDG_CACHE_HOME'] = str(cache)
        command = [self.webots / 'bin/webots-bin', '--batch', '--mode=realtime',
                   '--stdout', '--stderr', f'--port={port}']
        if not self.args.gui:
            command = ['xvfb-run', '-a', '-s', '-screen 0 1280x960x24', *command]
            if not self.args.capture:
                command.append('--no-rendering')
        self.start('webots', [*command, world], env=webots_env)
        for index, robot in enumerate(robots):
            name = robot['id']
            station = stations[robot['initial_station']]
            bridge_parameters = []
            if index == 0 and self.args.capture:
                bridge_parameters += ['-p', f'snapshot_directory:={self.output / "snapshots"}']
            if self.args.world == 'warehouse-tiago':
                for key, value in {
                    'left_motor': 'wheel_left_joint', 'right_motor': 'wheel_right_joint',
                    'left_encoder': 'wheel_left_joint_sensor',
                    'right_encoder': 'wheel_right_joint_sensor', 'lidar': 'capstone lidar',
                    'lidar_x': 0.4, 'lidar_z': 0.055, 'step_period_ms': 20,
                }.items():
                    bridge_parameters += ['-p', f'{key}:={value}']
            self.start(name + '_bridge', [
                self.webots / 'webots-controller', f'--robot-name={name}', f'--port={port}',
                self.executable('capstone_webots_bridge', 'webots_bridge'), '--ros-args',
                '-r', f'__ns:=/{name}', '-r', '/tf:=tf', '-r', '/tf_static:=tf_static',
                '-r', 'clock:=/clock', '-p', f'publish_clock:={str(index == 0).lower()}',
                '-p', 'absolute_time:=true', '-p', 'enable_reset:=false', *bridge_parameters])
            self.start(name + '_nav2', [
                'ros2', 'launch', 'capstone_nav2', 'fleet_robot.launch.py',
                f'namespace:={name}', f'map:={map_path}', f'controller:={self.args.controller}',
                f'initial_x:={station["x"]}', f'initial_y:={station["y"]}',
                f'initial_yaw:={station.get("yaw", 0.0)}', 'autostart:=false'])
        lifecycle_nodes = ['map_server', 'amcl', 'planner_server']
        if self.args.controller == 'nav2':
            lifecycle_nodes.append('controller_server')
        names = [f'{robot["id"]}/{node}' for robot in robots for node in lifecycle_nodes]
        manager_groups = []
        for robot in robots:
            group = [name for name in names if name.startswith(robot['id'] + '/')]
            manager_groups.append((f'{robot["id"]}/lifecycle_fleet', group))
        self.wait_for_navigation(names, manager_groups)
        self.verify_execution_graph(robots)
        for robot in robots:
            self.start(robot['id'] + '_diagnostics', [
                'ros2', 'topic', 'echo', f'/{robot["id"]}/diagnostics',
                'diagnostic_msgs/msg/DiagnosticArray', '--csv'])
        evaluator = self.start('evaluator', [
            '/usr/bin/python3', ROOT / 'scripts/evaluate_fleet.py',
            '--manifest', scenario_path, '--map', map_path,
            '--output', self.output / 'physical', '--runtime-output', self.output / 'runtime',
            '--timeout', str(self.args.timeout), '--mode', self.args.mode,
            *(['--interactive'] if self.args.interactive else [])], essential=False)
        self.wait_until(lambda: (self.output / 'physical/ready').exists() or
                        evaluator.poll() is not None, 20, 'приём физических измерений evaluator')
        if evaluator.poll() is not None:
            raise RuntimeError('Evaluator не смог начать сбор измерений; см. logs/evaluator.log')
        coordinator = self.node('coordinator', 'capstone_fleet_runtime', 'fleet_coordinator', {
            'use_sim_time': True, 'manifest_path': scenario_path,
            'output_directory': self.output / 'runtime', 'method': self.args.method,
            'weight': self.args.weight,
            'dispatcher': self.args.dispatcher, 'dispatch_model': self.args.dispatch_model,
            'interactive': self.args.interactive,
            'input_timeout': self.args.input_timeout,
        }, essential=False)
        if self.args.rviz:
            self.start('rviz_relay', [
                '/usr/bin/python3', ROOT / 'scripts/fleet_rviz_relay.py',
                *(robot['id'] for robot in robots), '--ros-args', '-p', 'use_sim_time:=true',
            ])
            self.start('rviz', [
                'rviz2', '-d', ROOT / 'rviz/fleet.rviz', '--ros-args',
                '-p', 'use_sim_time:=true',
            ], essential=False)
        self.wait_until(lambda: coordinator.poll() is not None or
                        (evaluator.poll() is not None and evaluator.returncode != 0),
                        self.args.timeout, 'миссия нескольких роботов')
        if coordinator.poll() is None:
            self.stop_after_failed_audit(coordinator)
            raise RuntimeError(f'Физический evaluator отверг прогон: {self.failure_reason()}; см. physical/audit.yaml')
        self.wait_until(lambda: evaluator.poll() is not None, 15, 'физическая остановка флота')
        if evaluator.returncode != 0:
            raise RuntimeError(f'Физическая проверка флота не прошла: {self.failure_reason()}; см. physical/audit.yaml')
        if self.args.mode == 'delivery' and coordinator.returncode != 0:
            raise RuntimeError('Координатор завершился с ошибкой; см. logs/coordinator.log')
        if self.args.require_conflict:
            audit = yaml.safe_load((self.output / 'physical/audit.yaml').read_text())
            if not any(plan['initial_conflicts'] > 0 for plan in audit['plans']):
                raise RuntimeError('Прогон не продемонстрировал конфликт независимых маршрутов')
        print(f'PASS {self.args.method.upper()}: {self.output}', flush=True)
        if self.args.dashboard and not self.args.dashboard_exit_on_complete:
            print('Миссия завершена. Панель открыта; Ctrl-C завершает стенд.', flush=True)
            try:
                while dashboard.poll() is None:
                    self.check_stack()
                    time.sleep(0.2)
            except KeyboardInterrupt:
                pass


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--method', choices=['cbs', 'ecbs'], default='cbs')
    parser.add_argument('--dispatcher', choices=['hungarian', 'dqn'], default='hungarian')
    parser.add_argument('--dispatch-model', type=Path, default=ROOT /
                        'ros2_ws/src/capstone_fleet_runtime/models/fleet_dqn.json')
    parser.add_argument('--controller', choices=['g4', 'nav2'], default='g4',
                        help='G4 Pure Pursuit или прежний исполнитель Nav2 RPP')
    parser.add_argument('--weight', type=float, default=1.5)
    parser.add_argument('--mode', choices=['delivery', 'cancel'], default='delivery')
    parser.add_argument('--world', choices=['fleet', 'warehouse-tiago'], default='fleet')
    parser.add_argument('--manifest', type=Path, default=ROOT /
                        'ros2_ws/src/capstone_fleet_runtime/scenarios/swap.yaml')
    parser.add_argument('--output', type=Path,
                        default=ROOT / 'results' / time.strftime('fleet-%Y%m%d-%H%M%S'))
    parser.add_argument('--domain', type=int, default=193)
    parser.add_argument('--input-timeout', type=float, default=10.0,
                        help='Допустимый возраст одометрии и позы, секунды')
    parser.add_argument('--timeout', type=float, default=None)
    parser.add_argument('--interactive', action='store_true', help='Пустая очередь, заявки из GUI/ROS')
    parser.add_argument('--gui', action='store_true')
    parser.add_argument('--rviz', action='store_true', help='Открыть карту и положения роботов в RViz')
    parser.add_argument('--gui-fps', type=int, default=10, help='GUI render limit (physics/sensor rates unchanged)')
    parser.add_argument('--capture', action='store_true', help='Save actual Webots screenshots')
    parser.add_argument('--require-conflict', action='store_true')
    parser.add_argument('--dashboard', action='store_true', help='Локальная панель флота')
    parser.add_argument('--dashboard-port', type=int, default=8765)
    parser.add_argument('--dashboard-exit-on-complete', action='store_true',
                        help='Закрыть панель вместе с завершением физического аудита')
    args = parser.parse_args()
    if args.rviz and not args.gui:
        parser.error('--rviz requires --gui')
    if not math.isfinite(args.input_timeout) or args.input_timeout <= 0:
        parser.error("--input-timeout must be finite and positive")
    if args.timeout is None:
        args.timeout = 3600.0 if args.interactive else 480.0
    if not 1 <= args.gui_fps <= 60:
        parser.error('gui-fps: 1..60')
    if not 1 <= args.domain <= 220 or args.timeout <= 0 or not 1 <= args.weight <= 5:
        parser.error('domain: 1..220, timeout > 0, weight: 1..5')
    if not 1024 <= args.dashboard_port <= 65535:
        parser.error('dashboard-port: 1024..65535')
    run = FleetRun(args)
    try:
        run.run()
        return 0
    except (RuntimeError, OSError, subprocess.CalledProcessError, KeyboardInterrupt) as error:
        print(f'FAIL: {error}\nРезультаты: {run.output}', file=sys.stderr)
        if not isinstance(error, KeyboardInterrupt):
            try:
                run.hold_failed_dashboard()
            except (RuntimeError, OSError, KeyboardInterrupt):
                pass
        return 1
    finally:
        run.close()


if __name__ == '__main__':
    sys.exit(main())
