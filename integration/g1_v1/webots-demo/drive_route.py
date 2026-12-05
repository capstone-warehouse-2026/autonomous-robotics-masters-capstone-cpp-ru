"""Следуем заданному маршруту в системе map с имеющейся защищённой фикстурой G1.

Это контроллер для показа и тестирования, а не реализация миссии G3/G4.
Только независимый монитор безопасности G4 публикует /cmd_vel.
"""
import argparse
import json
import math
import os
from pathlib import Path
import signal
import time


def read_route(path):
    data = json.loads(path.read_text())
    if data.get('frame', data.get('frame_id', 'map')) != 'map':
        raise ValueError('The route must use the map frame')
    values = data.get('waypoints', data.get('route_map_xy', data.get('waypoints_map_xy')))
    if not isinstance(values, list) or len(values) < 2:
        raise ValueError('At least two map-frame waypoints are required')
    route = []
    for value in values:
        if not isinstance(value, (list, tuple)) or len(value) != 2:
            raise ValueError('Each waypoint must contain x and y')
        point = tuple(map(float, value))
        if not all(map(math.isfinite, point)):
            raise ValueError('Nonfinite waypoint')
        if not route or point != route[-1]:
            route.append(point)
    if len(route) < 2:
        raise ValueError('The route must contain a nonzero leg')
    yaw = float(data.get('initial_yaw', 0.))
    if not math.isfinite(yaw):
        raise ValueError('Nonfinite initial yaw')
    return route, yaw


def route_limits(route, max_v, initial_yaw=0.):
    if not math.isfinite(max_v) or not 0 < max_v <= .25:
        raise ValueError('Speed must be within (0, 0.25] m/s')
    length, turning, heading = 0., 0., initial_yaw
    for (x0, y0), (x1, y1) in zip(route, route[1:]):
        dx, dy = x1-x0, y1-y0
        length += math.hypot(dx, dy)
        next_heading = math.atan2(dy, dx)
        turning += abs(math.atan2(math.sin(next_heading-heading), math.cos(next_heading-heading)))
        heading = next_heading
    # Учитываем ограниченную скорость поворота, подход и остановку у каждой точки, а также запас.
    # Лимит реального времени допускает, что программный рендеринг медленнее времени симуляции.
    simulation = max(35., 2.5*length/max_v + 1.5*turning/.35 + 3*len(route) + 30.)
    return length, simulation, 3*simulation + 60.


def atomic_json(path, value):
    temporary = path.with_name('.' + path.name + '.next')
    temporary.write_text(json.dumps(value, allow_nan=False) + '\n')
    # Программы просмотра Windows могут ненадолго удерживать файл подключённого каталога открытым.
    for _ in range(8):
        try:
            temporary.replace(path)
            return
        except PermissionError:
            time.sleep(.01)


def validate_slam_publishers(publishers):
    """Картографическая фикстура принимает один объявленный источник SLAM; GT не допускается."""
    owners = [(endpoint.node_namespace.rstrip('/') + '/' + endpoint.node_name)
              for endpoint in publishers]
    if owners != ['/slam_toolbox']:
        raise ValueError(f'Expected /slam_toolbox as sole /mapping/pose publisher, got {owners}')


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('route', type=Path)
    parser.add_argument('--max-v', type=float, default=.15)
    parser.add_argument('--input-recovery-timeout', type=float, default=1.25,
                        help='Bounded wait at zero for fresh inputs; freshness limits are unchanged')
    parser.add_argument('--control-wall-period', type=float, default=.048,
                        help='Wall seconds between fixture control ticks; use .005 for qualified FAST runs')
    parser.add_argument('--obstacle-recovery-timeout', type=float, default=0.,
                        help='Opt-in bounded zero-command wait for clear LiDAR and G4 OK; zero keeps immediate failure')
    parser.add_argument('--output', type=Path, default=Path(os.environ.get('G1_RUN_DIR', '.')))
    parser.add_argument('--pose-source', choices=('localization', 'slam', 'slam_tf'), default='localization',
                        help='Use G1 pose, sparse SLAM pose, or live odometry composed with timestamped SLAM TF')
    args = parser.parse_args(argv)
    route, yaw = read_route(args.route)
    length, simulation_limit, wall_limit = route_limits(route, args.max_v, yaw)
    args.output.mkdir(parents=True, exist_ok=True)
    os.environ['G1_RUN_DIR'] = str(args.output)

    # Откладываем импорт ROS, чтобы геометрию маршрута и манифест можно было проверить
    # без установленной ROS; выполнение самого контроллера от этого не меняется.
    import rclpy
    from drive import Drive

    class RouteDrive(Drive):
        def __init__(self):
            self.slam_pose_seen = False
            super().__init__(route, max_v=args.max_v, sim_limit=simulation_limit,
                             wall_limit=wall_limit, start_yaw=yaw,
                             input_recovery_timeout=args.input_recovery_timeout,
                             control_wall_period=args.control_wall_period, pose_source=args.pose_source,
                             obstacle_recovery_timeout=args.obstacle_recovery_timeout)
            self.last_progress = 0.

        def on_pose(self, message):
            super().on_pose(message)
            if args.pose_source == 'slam' and self.error is None:
                self.slam_pose_seen = True
                self.localized = True

        def on_diagnostics(self, message):
            super().on_diagnostics(message)
            if args.pose_source == 'slam':
                # Прогноз G1 по-прежнему полезен для одометрии, но готовность
                # этого картографического контроллера определяется только корректной позой SLAM.
                self.localized = self.slam_pose_seen

        def ready(self, now, sim):
            if args.pose_source in ('slam', 'slam_tf'):
                publishers = self.get_publishers_info_by_topic('/mapping/pose')
                if not publishers:
                    return False
                validate_slam_publishers(publishers)
            return super().ready(now, sim)

        def progress(self, sim, start):
            now = time.monotonic()
            if now-self.last_progress < .25:
                return
            self.last_progress = now
            goal = route[min(self.goal, len(route)-1)]
            value = {'phase': 'running', 'goal': min(self.goal, len(route)-1),
                     'goal_index': min(self.goal, len(route)-1),
                     'total_goals': len(route)-1, 'reached_goals': len(self.reached),
                     'pose': list(self.pose) if self.pose else None,
                     'distance_to_goal_m': math.hypot(goal[0]-self.pose[0], goal[1]-self.pose[1]),
                     'waypoint_x': goal[0], 'waypoint_y': goal[1],
                     'sim_s': sim, 'elapsed_sim_s': sim-start, 'route_length_m': length,
                     'pose_source': args.pose_source,
                     'simulation_limit_s': simulation_limit, 'updated_wall_s': time.time()}
            atomic_json(args.output/'progress.json', value)

    ros_args = ['--ros-args', '-r', '/localization/pose:=/mapping/pose'] if args.pose_source == 'slam' else []
    rclpy.init(args=ros_args)
    node = RouteDrive()
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: setattr(node, 'cancel', True))
    complete, failure = False, None
    print(f'Route: {len(route)-1} legs, {length:.2f} m, speed <= {args.max_v:.2f} m/s; '
          f'limits {simulation_limit:.1f} s simulated / {wall_limit:.1f} s wall', flush=True)
    try:
        node.run()
        complete = True
    except Exception as error:
        failure = str(error)
        print(f'Route stopped: {failure}', flush=True)
    finally:
        for _ in range(9):
            node.send()
            time.sleep(.05)
        result = {'complete': complete, 'failure': failure, 'frame': 'map',
                  'pose_source': args.pose_source,
                  'pose_topic': ('/state/odom + TF(map<-odom)' if args.pose_source == 'slam_tf' else
                                 '/mapping/pose' if args.pose_source == 'slam' else '/localization/pose'),
                  'control_wall_period_s': args.control_wall_period,
                  'input_recovery_timeout_s': args.input_recovery_timeout,
                  'obstacle_recovery_timeout_s': args.obstacle_recovery_timeout,
                  'route_map_xy': route, 'route_length_m': length,
                  'max_v': args.max_v, 'simulation_limit_s': simulation_limit,
                  'wall_limit_s': wall_limit, 'reached': node.reached,
                  'columns': ['sim_s', 'x', 'y', 'yaw', 'goal', 'raw_v', 'raw_w',
                              'nearest_range', 'front_range'],
                  'samples': node.trace, 'applied': node.applied, 'timing': node.timing,
                  'last_scan': node.nearest_scan, 'sensor_pauses_s': node.sensor_pauses,
                  'obstacle_holds': node.obstacle_holds}
        atomic_json(args.output/'drive.json', result)
        atomic_json(args.output/'progress.json', {'phase': 'complete' if complete else 'stopped',
                    'goal': min(node.goal, len(route)-1),
                    'goal_index': min(node.goal, len(route)-1), 'total_goals': len(route)-1,
                    'reached_goals': len(node.reached), 'pose': list(node.pose) if node.pose else None,
                    'distance_to_goal_m': None if complete or node.pose is None else math.hypot(
                        route[min(node.goal,len(route)-1)][0]-node.pose[0],
                        route[min(node.goal,len(route)-1)][1]-node.pose[1]),
                    'waypoint_x': None if complete else route[min(node.goal,len(route)-1)][0],
                    'waypoint_y': None if complete else route[min(node.goal,len(route)-1)][1],
                    'failure': failure, 'updated_wall_s': time.time()})
        node.destroy_node()
        rclpy.try_shutdown()
    return 0 if complete else 1


if __name__ == '__main__':
    raise SystemExit(main())
