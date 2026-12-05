"""Тестовый контроллер точек маршрута по текущей позе G1 в Webots. Только монитор G4 публикует /cmd_vel."""
import json
import math
import os
from pathlib import Path
import signal
import time

import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import PoseWithCovarianceStamped, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Imu, LaserScan
from tf2_ros import Buffer, TransformException, TransformListener

MAX_V = .15
MAX_W = .35
ROUTE_TOL = .18
RUN = Path(os.environ["G1_RUN_DIR"])


def angle(value):
    return math.atan2(math.sin(value), math.cos(value))


def stamp(msg):
    return msg.sec + msg.nanosec * 1e-9


def require(ok, why):
    if not ok:
        raise RuntimeError(why)


def route_distance(x, y, route):
    distances = []
    for (x0, y0), (x1, y1) in zip(route, route[1:]):
        dx, dy = x1-x0, y1-y0
        length_squared = dx*dx + dy*dy
        fraction = max(0., min(1., ((x-x0)*dx + (y-y0)*dy) / length_squared)) if length_squared else 0.
        distances.append(math.hypot(x-x0-fraction*dx, y-y0-fraction*dy))
    return min(distances)


def transform_scan_guard(rays, x, y, yaw):
    """Преобразуем допустимые отражения LiDAR на плоскости в (угол, расстояние) в base_link.

    Защитные расстояния отсчитываются от центра робота, а не от начала датчика.
    Сдвиг и угол датчика должны браться из TF с соответствующей временной меткой.
    """
    if not all(map(math.isfinite, (x, y, yaw))):
        raise ValueError('nonfinite LiDAR transform')
    converted = []
    for bearing, distance in rays:
        if not (math.isfinite(bearing) and math.isfinite(distance) and distance >= 0):
            raise ValueError('invalid LiDAR guard return')
        bx = x + distance * math.cos(yaw+bearing)
        by = y + distance * math.sin(yaw+bearing)
        converted.append((math.atan2(by, bx), math.hypot(bx, by)))
    return converted


class Drive(Node):
    def __init__(self, route, *, max_v=MAX_V, wall_limit=72., sim_limit=35., start_yaw=0.,
                 input_recovery_timeout=1.25, control_wall_period=.048, pose_source='localization',
                 obstacle_recovery_timeout=0.):
        super().__init__("g1_capture_waypoints", parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.route = route
        require(math.isfinite(max_v) and 0 < max_v <= .25, "fixture speed must be within (0, 0.25] m/s")
        require(all(math.isfinite(value) and value > 0 for value in (wall_limit, sim_limit)),
                "invalid route deadline")
        require(math.isfinite(input_recovery_timeout) and 0 < input_recovery_timeout <= 30.,
                "invalid input recovery timeout")
        require(math.isfinite(control_wall_period) and 0 < control_wall_period <= .1,
                "invalid control wall period")
        require(pose_source in ('localization', 'slam', 'slam_tf'), "invalid control pose source")
        require(math.isfinite(obstacle_recovery_timeout) and 0 <= obstacle_recovery_timeout <= 30.,
                "invalid obstacle recovery timeout")
        self.max_v = max_v
        self.wall_limit = wall_limit
        self.sim_limit = sim_limit
        self.start_yaw = start_yaw
        self.input_recovery_timeout = input_recovery_timeout
        self.control_wall_period = control_wall_period
        self.pose_source = pose_source
        self.obstacle_recovery_timeout = obstacle_recovery_timeout
        self.obstacle_hold = None
        self.obstacle_holds = []
        self.control_odom = None
        self.goal = 1
        self.turn = True
        self.cancel = False
        self.latest = {}
        self.clock = None
        self.pose = None
        self.ranges = None
        self.safety = None
        self.error = None
        self.localized = False
        self.timing = {"first_clock": None, "first_nonzero_command": None}
        self.sensor_pauses = []
        self.trace = []
        self.applied = []
        self.reached = []
        self.nearest_scan = None
        self.buffer = Buffer(node=self)
        self.listener = TransformListener(self.buffer, self, spin_thread=False)
        self.command = self.create_publisher(TwistStamped, "/control/cmd_vel_raw", 1)
        self.create_subscription(Clock, "/clock", self.on_clock, qos_profile_sensor_data)
        if pose_source == 'slam_tf':
            self.create_subscription(Odometry, '/state/odom', self.on_control_odom, 5)
        else:
            self.create_subscription(PoseWithCovarianceStamped, "/localization/pose", self.on_pose, 10)
        self.create_subscription(Imu, "/sensors/imu", self.on_imu, qos_profile_sensor_data)
        self.create_subscription(LaserScan, "/sensors/scan", self.on_scan, qos_profile_sensor_data)
        self.create_subscription(TwistStamped, "/cmd_vel", self.on_applied, 5)
        self.create_subscription(DiagnosticArray, "/diagnostics", self.on_diagnostics, 10)

    def sample(self, name, t):
        self.latest[name] = time.monotonic(), stamp(t)

    def on_clock(self, msg):
        if self.clock is not None and stamp(msg.clock) < stamp(self.clock):
            self.error = "clock rewind"
        self.clock = msg.clock
        if self.timing["first_clock"] is None and stamp(msg.clock) > 0:
            self.timing["first_clock"] = {"wall_s": time.time(), "sim_s": stamp(msg.clock)}
        self.sample("clock", msg.clock)

    def on_pose(self, msg):
        if self.pose_source == 'slam_tf':
            return
        if msg.header.frame_id != "map":
            self.error = "incorrect G1 pose frame"
            return
        pose = msg.pose.pose
        q = pose.orientation
        self.pose = (pose.position.x, pose.position.y, math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z)))
        if not all(map(math.isfinite, self.pose)):
            self.error = "nonfinite G1 pose"
        self.sample("odom", msg.header.stamp)

    def on_control_odom(self, msg):
        if msg.header.frame_id != 'odom' or msg.child_frame_id != 'base_link':
            self.error = 'incorrect control odometry frames'
            return
        self.control_odom = msg
        self.sample('control_odom', msg.header.stamp)

    def refresh_control_pose(self):
        if self.pose_source != 'slam_tf':
            return
        self.localized = False
        self.latest.pop('odom', None)
        if self.control_odom is None:
            return
        msg = self.control_odom
        try:
            transform = self.buffer.lookup_transform(
                'map', 'odom', Time.from_msg(msg.header.stamp)).transform
        except TransformException:
            return
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        t, r = transform.translation, transform.rotation
        if not all(map(math.isfinite, (p.x, p.y, q.x, q.y, q.z, q.w,
                                      t.x, t.y, r.x, r.y, r.z, r.w))):
            self.error = 'nonfinite control odometry or map transform'
            return
        rotation = math.atan2(2*(r.w*r.z+r.x*r.y), 1-2*(r.y*r.y+r.z*r.z))
        heading = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        c, s = math.cos(rotation), math.sin(rotation)
        self.pose = (t.x+c*p.x-s*p.y, t.y+s*p.x+c*p.y, angle(rotation+heading))
        # Повторные обращения к буферу не должны обновлять время получения старой одометрии.
        self.latest['odom'] = self.latest['control_odom']
        self.localized = True

    def on_imu(self, msg):
        if msg.header.frame_id == "imu_link" and math.isfinite(msg.angular_velocity.z):
            self.sample("imu", msg.header.stamp)

    def on_scan(self, msg):
        if msg.header.frame_id != "lidar_link":
            self.error = "wrong LiDAR frame"
            return
        rays = [(angle(msg.angle_min+i*msg.angle_increment), r) for i,r in enumerate(msg.ranges)
                if math.isfinite(r) and msg.range_min <= r <= msg.range_max]
        try:
            transform = self.buffer.lookup_transform(
                'base_link', msg.header.frame_id, Time.from_msg(msg.header.stamp)).transform
            position, q = transform.translation, transform.rotation
            if not all(map(math.isfinite, (q.x, q.y, q.z, q.w))) or abs(q.x)+abs(q.y) > 1e-6:
                raise ValueError('unsupported nonplanar LiDAR transform')
            yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
            base_rays = transform_scan_guard(rays, position.x, position.y, yaw)
        except (TransformException, ValueError):
            # Старый скан не должен сохранять готовность контроллера, если отсутствует
            # его актуальное преобразование датчика. При устаревших входах цикл удерживает нулевую команду.
            self.latest.pop('scan', None)
            self.ranges = None
            return
        front = [dist for bearing,dist in base_rays if abs(bearing) <= math.pi/4]
        if front:
            near_angle, near_range = min(base_rays, key=lambda ray: ray[1])
            self.ranges = (near_range, min(front))
            self.nearest_scan = {"sim_s": stamp(msg.header.stamp), "frame": "base_link",
                                 "range_m": near_range, "angle_rad": near_angle,
                                 "lidar_nearest_range_m": min(distance for _, distance in rays),
                                 "lidar_translation_xy_m": [position.x, position.y],
                                 "lidar_yaw_rad": yaw}
            self.sample("scan", msg.header.stamp)
        else:
            self.latest.pop('scan', None)
            self.ranges = None

    def on_applied(self, msg):
        if msg.header.frame_id == "base_link":
            v, w = msg.twist.linear.x, msg.twist.angular.z
            if not (0 <= v <= self.max_v and abs(w) <= MAX_W):
                self.error = "G4 output exceeds guarded fixture velocity"
            self.applied.append((stamp(msg.header.stamp), v, w))
            if self.timing["first_nonzero_command"] is None and (abs(v) > 1e-6 or abs(w) > 1e-6):
                self.timing["first_nonzero_command"] = {"wall_s": time.time(), "sim_s": stamp(msg.header.stamp)}
            self.sample("applied", msg.header.stamp)

    def on_diagnostics(self, msg):
        for status in msg.status:
            if (self.pose_source != 'slam_tf' and status.name == "g1_localization"
                    and status.message == "accepted"):
                self.localized = True
            if status.name == "capstone_safety/safety_monitor":
                self.safety = status.message
                self.sample("safety", msg.header.stamp)
                fatal = {'LIMIT', 'NONFINITE', 'TIME_JUMP'}
                if self.obstacle_recovery_timeout <= 0:
                    fatal.add('COLLISION_RISK')
                if self.safety in fatal:
                    self.error = f"G4: {self.safety}"

    def send(self, v=0., w=0.):
        msg = TwistStamped()
        if self.clock is not None:
            msg.header.stamp = self.clock
        msg.header.frame_id = "base_link"
        msg.twist.linear.x = v
        msg.twist.angular.z = w
        self.command.publish(msg)

    def ready(self, now, sim):
        sources = {"clock": .35, "odom": .4, "imu": .4, "scan": .4, "applied": .4}
        for key, age in sources.items():
            wall, source_sim = self.latest.get(key, (0, -1e9))
            if now-wall > age or abs(sim-source_sim) > age:
                return False
        # G4 публикует диагностический сигнал работоспособности раз в секунду реального времени даже
        # при ускоренной симуляции. Для применённых команд выше сохраняются проверки обоих часов.
        if now-self.latest.get('safety', (0, 0))[0] > 2.5:
            return False
        safety_consumers = [endpoint for endpoint in
                            self.get_subscriptions_info_by_topic('/control/cmd_vel_raw')
                            if endpoint.node_name == 'safety_monitor'
                            and endpoint.node_namespace == '/']
        return (self.localized and len(safety_consumers) == 1
                and self.buffer.can_transform("map", "odom", Time())
                and self.buffer.can_transform("base_link", "lidar_link", Time()))

    def setpoint(self, x, y, yaw, sim):
        if self.goal == len(self.route):
            return 0., 0., True
        gx, gy = self.route[self.goal]
        distance = math.hypot(gx-x, gy-y)
        if distance <= .055:
            self.reached.append((self.goal, sim, x, y))
            print(f"Waypoint {self.goal} reached at t={sim:.3f}s", flush=True)
            self.goal += 1
            self.turn = True
            return 0., 0., False
        delta = angle(math.atan2(gy-y, gx-x)-yaw)
        if self.turn and abs(delta) > .08:
            return 0., max(-MAX_W, min(MAX_W, 1.4*delta)), False
        self.turn = False
        if abs(delta) > .25:
            self.turn = True
            return 0., 0., False
        return min(self.max_v, .95*distance), max(-.12, min(.12, 1.3*delta)), False

    def progress(self, sim, start):
        """Необязательный обработчик отображения; короткой фикстуре сохранённой сцены он не нужен."""

    def hold_obstacle(self, now, reason):
        if self.obstacle_hold is None:
            self.obstacle_hold = {'started_wall_s': now, 'finished_wall_s': None,
                                  'duration_wall_s': 0., 'completed': False, 'reason_counts': {}}
            self.obstacle_holds.append(self.obstacle_hold)
        hold = self.obstacle_hold
        hold['duration_wall_s'] = now-hold['started_wall_s']
        hold['reason_counts'][reason] = hold['reason_counts'].get(reason, 0)+1
        self.send()
        require(hold['duration_wall_s'] < self.obstacle_recovery_timeout,
                f'obstacle did not clear within recovery timeout: {reason}')

    def close_obstacle_hold(self, now):
        if self.obstacle_hold is not None:
            require(now-self.obstacle_hold['started_wall_s'] < self.obstacle_recovery_timeout,
                    'obstacle did not clear within recovery timeout')
            self.obstacle_hold.update(finished_wall_s=now,
                                      duration_wall_s=now-self.obstacle_hold['started_wall_s'], completed=True)
            self.obstacle_hold = None

    def run(self):
        start = None
        started_at = time.monotonic()
        deadline = started_at + self.wall_limit
        next_tick = started_at
        settled_at = None
        safety_stopped = None
        inputs_stopped = None
        while time.monotonic() < deadline and not self.cancel:
            rclpy.spin_once(self, timeout_sec=min(.015, self.control_wall_period))
            self.refresh_control_pose()
            now = time.monotonic()
            if now < next_tick:
                continue
            next_tick = now + self.control_wall_period
            require(self.error is None, self.error)
            publishers = [p.node_name for p in self.get_publishers_info_by_topic("/cmd_vel")]
            require(not publishers or publishers == ["safety_monitor"], f"/cmd_vel writers {publishers}")
            require(self.count_publishers("/clock") <= 1, "competing clocks")
            if start is None and self.clock is not None:
                self.send()
            if self.clock is None or not self.ready(now, stamp(self.clock)):
                if start is None:
                    require(now - started_at < 35, "missing control input before start")
                    continue
                if inputs_stopped is None:
                    inputs_stopped = now
                    print("Waiting at zero speed for fresh control inputs", flush=True)
                if self.obstacle_hold is not None:
                    self.hold_obstacle(now, 'stale_input_during_obstacle_hold')
                else:
                    self.send()
                require(now - inputs_stopped < self.input_recovery_timeout,
                        "stale control input did not recover")
                continue
            if inputs_stopped is not None:
                self.sensor_pauses.append(now - inputs_stopped)
                inputs_stopped = None
            sim = stamp(self.clock)
            if start is None:
                if self.safety != "OK" or not publishers:
                    require(now-started_at < 35, "G4 failed to acknowledge initial stop")
                    continue
                require(math.hypot(self.pose[0]-self.route[0][0], self.pose[1]-self.route[0][1]) < .09
                        and abs(angle(self.pose[2]-self.start_yaw)) < .08, "unexpected start pose")
                start = sim
                self.timing["ready"] = {"wall_s": time.time(), "sim_s": sim}
                (RUN / "mission-started").touch()
                print(f"Live route started using G1 map pose at t={sim:.3f}s", flush=True)
            require(sim-start <= self.sim_limit, "route simulation deadline")
            x, y, yaw = self.pose
            require(route_distance(x, y, self.route) <= ROUTE_TOL, "outside route corridor")
            near, front = self.ranges
            if self.obstacle_recovery_timeout > 0:
                reason = ('G4_COLLISION_RISK' if self.safety == 'COLLISION_RISK' else
                          'near_field_obstacle' if near < .45 else
                          'waiting_for_G4_OK' if self.obstacle_hold is not None and self.safety != 'OK' else
                          'waiting_for_fresh_clear_scan' if self.obstacle_hold is not None and
                          self.latest.get('scan', (0, 0))[0] <= self.obstacle_hold['started_wall_s'] else None)
                if reason is not None:
                    self.hold_obstacle(now, reason)
                    continue
            require(near >= .45, f"near field obstacle: {self.nearest_scan}")
            if self.safety != "OK":
                self.send()
                safety_stopped = now if safety_stopped is None else safety_stopped
                require(now-safety_stopped < 1.25, f"G4 did not resume: {self.safety}")
                continue
            safety_stopped = None
            v, w, finished = self.setpoint(x, y, yaw, sim)
            if self.obstacle_recovery_timeout > 0 and v and front < .65:
                self.hold_obstacle(now, 'frontal_laser_clearance')
                continue
            require(not v or front >= .65, "frontal laser clearance")
            self.close_obstacle_hold(now)
            self.send(v, w)
            self.trace.append((sim, x, y, yaw, self.goal, v, w, near, front))
            self.progress(sim, start)
            if finished:
                settled_at = sim if settled_at is None else settled_at
                if sim-settled_at >= 1.5:
                    self.timing["settled"] = {"wall_s": time.time(), "sim_s": sim}
                    return
            else:
                settled_at = None
        raise RuntimeError("route cancelled or wall-time limit")


def main():
    waypoints = json.loads(Path("/opt/g1/data/route.json").read_text())["reference_route_world_xy"]
    ox, oy = waypoints[0]
    route = [(x-ox, y-oy) for x, y in waypoints]
    require(len(route) == 3 and route[0] != route[-1], "two distinct capture legs required")
    rclpy.init()
    node = Drive(route)
    complete = False
    reason = None
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: setattr(node, "cancel", True))
    try:
        node.run()
        complete = True
    except Exception as exc:
        reason = str(exc)
        raise
    finally:
        for _ in range(9):
            node.send()
            time.sleep(.05)
        (RUN / "drive.json").write_text(json.dumps(dict(complete=complete, failure=reason, local_route=route,
            columns=["sim_s","x","y","yaw","goal","raw_v","raw_w","nearest_range","front_range"],
            reached=node.reached, samples=node.trace, applied=node.applied, timing=node.timing, last_scan=node.nearest_scan,
            sensor_pauses_s=node.sensor_pauses, obstacle_holds=node.obstacle_holds))+"\n")
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
