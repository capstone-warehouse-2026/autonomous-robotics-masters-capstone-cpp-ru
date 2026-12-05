#!/usr/bin/env python3
"""Читающая проверка контрактов G1 при работающем симуляторе настоящей складской сцены.

Запускается после старта с фиксированной картой в том же изолированном ROS_DOMAIN_ID.
Это интеграционная проверка; точность, движение и безопасность оцениваются отдельно.
"""
import argparse
from collections import Counter, defaultdict, deque
import json
import math
from pathlib import Path
import time


STATIC = {('base_link', 'imu_link'), ('base_link', 'lidar_link'),
          ('base_link', 'camera_link'), ('camera_link', 'camera_optical_frame')}
DYNAMIC = {('map', 'odom'), ('odom', 'base_link')}
FRAMES = {'/map': 'map', '/sensors/wheel_odom': 'odom', '/sensors/imu': 'imu_link',
          '/sensors/scan': 'lidar_link', '/sensors/rgb': 'camera_optical_frame',
          '/sensors/depth': 'camera_optical_frame',
          '/sensors/camera_info': 'camera_optical_frame', '/state/odom': 'odom',
          '/localization/pose': 'map'}


def require(condition, message):
    if not condition:
        raise ValueError(message)


def timestamp(stamp):
    require(stamp.sec >= 0 and 0 <= stamp.nanosec < 1_000_000_000, 'invalid timestamp')
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def publisher_gid(info):
    """В выпусках Jazzy метаданные обратного вызова представлены словарём либо объектом."""
    value = info.get('publisher_gid') if isinstance(info, dict) else getattr(info, 'publisher_gid', None)
    if value is None:
        return None  # Некоторые сборки rclpy для Jazzy передают только временные метки и номера последовательности.
    try:
        gid = bytes(value)
    except (TypeError, ValueError) as error:
        raise ValueError('TF callback publisher_gid is invalid') from error
    require(gid and any(gid), 'TF callback publisher_gid is empty')
    return gid.hex()


def consistent_static_transform(previous, current):
    """Сохранённый TF может повторяться, но разные издатели не должны задавать разную геометрию."""
    same_translation = all(math.isclose(a, b, rel_tol=1e-9, abs_tol=1e-9)
                           for a, b in zip(previous[:3], current[:3]))
    same_rotation = any(all(math.isclose(a, sign * b, rel_tol=1e-9, abs_tol=1e-9)
                            for a, b in zip(previous[3:], current[3:])) for sign in (1, -1))
    require(same_translation and same_rotation, 'inconsistent duplicate static transform')


def covariance(values):
    """Проверяем ковариацию на плоскости, не требуя неопределённости по неиспользуемым осям."""
    require(len(values) == 36 and all(map(math.isfinite, values)), 'invalid covariance values')
    indices = (0, 1, 5)
    matrix = [[values[i * 6 + j] for j in indices] for i in indices]
    require(all(math.isclose(matrix[i][j], matrix[j][i], rel_tol=1e-6, abs_tol=1e-12)
                for i in range(3) for j in range(3)), 'asymmetric planar covariance')
    # Разложение Холецкого выявляет неположительно определённую матрицу даже при положительной диагонали.
    lower = [[0.0] * 3 for _ in range(3)]
    for i in range(3):
        for j in range(i + 1):
            residual = matrix[i][j] - sum(lower[i][k] * lower[j][k] for k in range(j))
            if i == j:
                require(residual > 0, 'planar covariance is not positive definite')
                lower[i][j] = math.sqrt(residual)
            else:
                lower[i][j] = residual / lower[j][j]


def validate_map(message):
    info = message.info
    require(info.width > 0 and info.height > 0 and math.isfinite(info.resolution)
            and info.resolution > 0, 'invalid map lattice')
    require(len(message.data) == info.width * info.height, 'map data size mismatch')
    require(all(-1 <= value <= 100 for value in message.data), 'invalid occupancy value')
    require(any(value == 0 for value in message.data)
            and any(value == 100 for value in message.data), 'map lacks free or occupied cells')


def validate_scan(message):
    require(len(message.ranges) >= 2, 'empty scan')
    values = (message.angle_min, message.angle_max, message.angle_increment,
              message.range_min, message.range_max)
    require(all(map(math.isfinite, values)) and message.angle_increment > 0
            and 0 <= message.range_min < message.range_max, 'invalid scan geometry')
    expected_end = message.angle_min + (len(message.ranges) - 1) * message.angle_increment
    require(math.isclose(expected_end, message.angle_max, rel_tol=1e-5, abs_tol=1e-5),
            'scan angles do not match ray count')
    # Inf/NaN означают отсутствие отражения; их нельзя считать препятствиями.
    valid = [value for value in message.ranges if math.isfinite(value)]
    require(valid and all(message.range_min <= value <= message.range_max for value in valid),
            'scan has no usable returns or finite values outside its range')


def validate_image(message, encoding, stride):
    require(message.width > 0 and message.height > 0 and message.encoding == encoding,
            'invalid image encoding or size')
    require(message.step >= message.width * stride
            and len(message.data) == message.step * message.height, 'invalid image layout')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--timeout', type=float, default=45.0, help='Wall-clock deadline in seconds')
    parser.add_argument('--observe-seconds', type=float, default=3.0,
                        help='Minimum wall and simulation observation span')
    parser.add_argument('--output', type=Path, help='Optional JSON evidence file')
    args = parser.parse_args()
    if not (0 < args.observe_seconds < args.timeout and math.isfinite(args.timeout)):
        parser.error('Require 0 < observe-seconds < timeout, both finite')

    import rclpy
    from diagnostic_msgs.msg import DiagnosticArray
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from nav_msgs.msg import OccupancyGrid, Odometry
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import CameraInfo, Image, Imu, LaserScan
    from tf2_msgs.msg import TFMessage

    rclpy.init()
    node = Node('g1_live_contract_check')
    retained = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                          reliability=ReliabilityPolicy.RELIABLE)
    # У двух плагинов датчиков независимые издатели, сохраняющие сообщения. Глубины очереди карты
    # в одно сообщение недостаточно для накопленных TF при позднем обнаружении.
    static_retained = QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                 reliability=ReliabilityPolicy.RELIABLE)
    topics = [(Clock, '/clock', qos_profile_sensor_data),
              (OccupancyGrid, '/map', retained),
              (Odometry, '/sensors/wheel_odom', qos_profile_sensor_data),
              (Imu, '/sensors/imu', qos_profile_sensor_data),
              (LaserScan, '/sensors/scan', qos_profile_sensor_data),
              (Image, '/sensors/rgb', qos_profile_sensor_data),
              (Image, '/sensors/depth', qos_profile_sensor_data),
              (CameraInfo, '/sensors/camera_info', qos_profile_sensor_data),
              (Odometry, '/state/odom', QoSProfile(depth=5)),
              (PoseWithCovarianceStamped, '/localization/pose', QoSProfile(depth=5))]
    counts, first, last = Counter(), {}, {}
    edges, reasons, errors = defaultdict(set), Counter(), set()
    static_values, edges_without_gid, metadata_modes = {}, set(), set()
    camera = {topic: deque(maxlen=256) for topic in
              ('/sensors/rgb', '/sensors/depth', '/sensors/camera_info')}
    schemas = {}
    owners, publisher_counts = {}, {}
    subscriptions = []
    started = time.monotonic()

    def inspect(message, topic):
        try:
            stamp = timestamp(message.clock if topic == '/clock' else message.header.stamp)
            require(topic not in last or stamp >= last[topic], f'{topic}: timestamp regressed')
            if topic in FRAMES:
                require(message.header.frame_id == FRAMES[topic], f'{topic}: incorrect frame')
            if topic == '/map':
                validate_map(message)
            elif topic == '/sensors/scan':
                validate_scan(message)
            elif topic in ('/state/odom', '/localization/pose'):
                covariance(message.pose.covariance)
                pose = message.pose.pose
                require(all(map(math.isfinite, (pose.position.x, pose.position.y, pose.position.z,
                                               pose.orientation.x, pose.orientation.y,
                                               pose.orientation.z, pose.orientation.w))),
                        f'{topic}: nonfinite pose')
            if isinstance(message, Odometry):
                require(message.child_frame_id == 'base_link', f'{topic}: incorrect child frame')
                require(all(map(math.isfinite, (message.twist.twist.linear.x,
                                               message.twist.twist.angular.z))),
                        f'{topic}: nonfinite velocity')
            if isinstance(message, Imu):
                require(all(map(math.isfinite, (message.angular_velocity.x, message.angular_velocity.y,
                                               message.angular_velocity.z,
                                               *message.angular_velocity_covariance))), 'invalid IMU')
            if isinstance(message, Image):
                encoding, stride = ('rgb8', 3) if topic.endswith('/rgb') else ('32FC1', 4)
                validate_image(message, encoding, stride)
            if isinstance(message, CameraInfo):
                require(message.width > 0 and message.height > 0
                        and all(map(math.isfinite, message.k))
                        and message.k[0] > 0 and message.k[4] > 0, 'invalid camera intrinsics')
            if topic in camera:
                camera[topic].append(stamp)
                schemas[topic] = (message.width, message.height)
            first.setdefault(topic, stamp)
            last[topic] = stamp
            counts[topic] += 1
        except ValueError as error:
            errors.add(f'{topic}: {error}')

    def inspect_tf(message, info, allowed):
        try:
            gid = publisher_gid(info)
        except ValueError as error:
            errors.add(str(error))
            return
        metadata_modes.add('publisher_gid' if gid is not None else 'no_publisher_gid')
        for transform in message.transforms:
            edge = (transform.header.frame_id, transform.child_frame_id)
            if edge not in allowed:
                errors.add(f'unexpected TF edge {edge}')
            if gid is None:
                edges_without_gid.add(edge)
                edges[edge]  # Записываем связь, даже если rclpy не передал идентификатор издателя.
            else:
                edges[edge].add(gid)
            if len(edges[edge]) > 1:
                errors.add(f'duplicate TF publishers for {edge}')
            position, rotation = transform.transform.translation, transform.transform.rotation
            values = (position.x, position.y, position.z, rotation.x, rotation.y, rotation.z, rotation.w)
            try:
                timestamp(transform.header.stamp)
                require(all(map(math.isfinite, values)), 'nonfinite TF')
                if edge in STATIC:
                    if edge in static_values:
                        consistent_static_transform(static_values[edge], values)
                    static_values.setdefault(edge, values)
            except ValueError as error:
                errors.add(f'{edge}: {error}')

    def inspect_diagnostics(message):
        for status in message.status:
            if status.name == 'g1_localization':
                reasons[status.message] += 1

    for kind, topic, qos in topics:
        subscriptions.append(node.create_subscription(kind, topic,
                             lambda message, name=topic: inspect(message, name), qos))
    subscriptions.append(node.create_subscription(TFMessage, '/tf',
                         lambda message, info: inspect_tf(message, info, DYNAMIC), 10))
    subscriptions.append(node.create_subscription(TFMessage, '/tf_static',
                         lambda message, info: inspect_tf(message, info, STATIC), static_retained))
    subscriptions.append(node.create_subscription(DiagnosticArray, '/diagnostics', inspect_diagnostics, 10))

    def audit_graph():
        localizers = set()
        for _, topic, _ in topics:
            publishers = node.get_publishers_info_by_topic(topic)
            publisher_counts[topic] = len(publishers)
            if len(publishers) != 1:
                return False
            endpoint = publishers[0]
            owners[topic] = endpoint.node_namespace.rstrip('/') + '/' + endpoint.node_name
            if topic == '/map':
                require(endpoint.qos_profile.durability == DurabilityPolicy.TRANSIENT_LOCAL
                        and endpoint.qos_profile.reliability == ReliabilityPolicy.RELIABLE,
                        '/map publisher must be reliable/transient-local')
            if topic in ('/state/odom', '/localization/pose'):
                require(endpoint.qos_profile.reliability == ReliabilityPolicy.RELIABLE,
                        f'{topic} publisher must be reliable')
                localizers.add((endpoint.node_name, endpoint.node_namespace))
        require(len(localizers) == 1, 'G1 outputs have different owners')
        dynamic_publishers = node.get_publishers_info_by_topic('/tf')
        publisher_counts['/tf'] = len(dynamic_publishers)
        if publisher_counts['/tf'] != 1:
            return False
        endpoint = dynamic_publishers[0]
        dynamic_owner = (endpoint.node_name, endpoint.node_namespace)
        require(dynamic_owner in localizers, 'dynamic TF publisher is not the G1 output owner')
        owners['/tf'] = endpoint.node_namespace.rstrip('/') + '/' + endpoint.node_name
        static_publishers = node.get_publishers_info_by_topic('/tf_static')
        publisher_counts['/tf_static'] = len(static_publishers)
        # В этой сцене один статический издатель обслуживает датчики G1, а другой —
        # RGB-D. Оба относятся к драйверу робота, а не к узлу локализации.
        if len(static_publishers) != 2:
            return False
        static_owners = {endpoint.node_namespace.rstrip('/') + '/' + endpoint.node_name
                         for endpoint in static_publishers}
        require(static_owners == {owners['/sensors/wheel_odom']}
                and static_owners == {owners['/sensors/rgb']},
                'static TF publishers are not the simulator sensor owner')
        owners['/tf_static'] = sorted(static_owners)
        for name, namespace in localizers:
            inputs = node.get_subscriber_names_and_types_by_node(name, namespace)
            require(not any(topic.startswith('/evaluation/') for topic, _ in inputs),
                    'localizer subscribes to ground truth/evaluation data')
        return True

    passed = False
    try:
        while time.monotonic() - started < args.timeout:
            rclpy.spin_once(node, timeout_sec=0.05)
            if errors:
                break
            observed = all(topic in counts for _, topic, _ in topics)
            spans = all(last.get(topic, 0) - first.get(topic, 0) >= args.observe_seconds * 1e9
                        for topic in ('/clock', '/sensors/wheel_odom', '/state/odom', '/localization/pose'))
            aligned = set.intersection(*(set(stamps) for stamps in camera.values()))
            complete = observed and spans and set(edges) == STATIC | DYNAMIC and len(aligned) >= 3
            if complete and reasons['accepted'] + reasons['accepted_fixed_fallback'] > 0:
                require(len(set(schemas.values())) == 1, 'RGB-D and CameraInfo dimensions disagree')
                if time.monotonic() - started >= args.observe_seconds and audit_graph():
                    passed = True
                    break
    except Exception as error:
        # При ошибке графа или API обратного вызова сохраняем отчёт об отказе ограниченного объёма.
        errors.add(f'{type(error).__name__}: {error}')
    finally:
        report = {'passed': passed, 'wall_seconds': time.monotonic() - started,
                  'message_counts': dict(counts), 'diagnostics': dict(reasons),
                  'tf_publishers_by_edge': {' -> '.join(edge): None if edge in edges_without_gid else len(gids)
                                            for edge, gids in edges.items()},
                  'publisher_gid_available': metadata_modes == {'publisher_gid'},
                  'tf_ownership_validation': ('graph+consistent_transform' if edges_without_gid
                                              else 'publisher_gid+graph'),
                  'tf_ownership_limitations': (['rclpy omits callback publisher GID; individual static '
                                               'edges cannot be attributed to one of the two driver '
                                               'broadcasters'] if edges_without_gid else []),
                  'owners': owners, 'publisher_counts': publisher_counts, 'errors': sorted(errors),
                  'missing_topics': sorted({topic for _, topic, _ in topics} - counts.keys()),
                  'missing_tf': sorted(' -> '.join(edge) for edge in STATIC | DYNAMIC if edge not in edges),
                  'synchronized_camera_frames': len(set.intersection(*(set(v) for v in camera.values())))}
        if args.output:
            args.output.parent.mkdir(parents=True, exist_ok=True)
            args.output.write_text(json.dumps(report, indent=2) + '\n', encoding='utf-8')
        print(('PASS' if passed else 'FAIL') + ' G1 live warehouse: ' + json.dumps(report, sort_keys=True))
        node.destroy_node()
        rclpy.try_shutdown()
    return 0 if passed else 1


if __name__ == '__main__':
    raise SystemExit(main())
