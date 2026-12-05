"""Закрываем только два процесса записи rosbag для карты через их штатные сервисы Stop."""
import argparse
from collections import Counter
import hashlib
import json
import os
from pathlib import Path
import signal
import subprocess
import time

import rclpy
from rclpy.node import Node
from rosbag2_interfaces.srv import Stop
import rosbag2_py
import yaml


NODES = ('g1_mapping_input_recorder', 'g1_mapping_evaluation_recorder')
INPUT_TOPICS = {'/clock', '/tf_static', '/sensors/wheel_odom', '/sensors/imu', '/sensors/scan'}
MCAP_MAGIC = b'\x89MCAP0\r\n'


def is_expected_recorder(command):
    """Сопоставляем целые аргументы argv из /proc, включая переназначение ROS вида __node:=."""
    names = {name.encode() for name in NODES}
    node_tokens = names | {b'__node:='+name for name in names}
    return b'bag' in command and b'record' in command and any(arg in node_tokens for arg in command)


def counts_match_metadata(observed, expected):
    # ROS может зарегистрировать необязательный топик оценки, не получив ни одного сообщения.
    # Сохраняем его нулевой счётчик в метаданных, но отвергаем прочитанный незарегистрированный топик.
    return not (set(observed)-set(expected)) and all(
        observed.get(topic, 0) == count for topic, count in expected.items())


def atomic_json(path, value):
    temporary = path.with_suffix(path.suffix+'.tmp')
    temporary.write_text(json.dumps(value, indent=2)+'\n')
    temporary.replace(path)


def artifact(path):
    digest = hashlib.sha256()
    with path.open('rb') as stream:
        for data in iter(lambda: stream.read(1 << 20), b''):
            digest.update(data)
    return {'path': str(path), 'bytes': path.stat().st_size, 'sha256': digest.hexdigest()}


def validate_bag(path, inputs):
    metadata_path = path/'metadata.yaml'
    metadata = yaml.safe_load(metadata_path.read_text())['rosbag2_bagfile_information']
    if metadata['storage_identifier'] != 'mcap':
        raise ValueError('unexpected storage')
    topic_counts = {item['topic_metadata']['name']: item['message_count']
                    for item in metadata['topics_with_message_count']}
    if inputs and set(topic_counts) != INPUT_TOPICS:
        raise ValueError(f'input topics violate separation contract: {set(topic_counts)}')
    if not inputs and '/evaluation/ground_truth' not in topic_counts:
        raise ValueError('evaluation GT topic is missing')
    if any(topic_counts[topic] <= 0 for topic in (INPUT_TOPICS if inputs else {'/evaluation/ground_truth'})):
        raise ValueError('required recorded topic is empty')
    artifacts = [artifact(metadata_path)]
    for name in metadata['relative_file_paths']:
        file = path/name
        with file.open('rb') as stream:
            if stream.read(8) != MCAP_MAGIC:
                raise ValueError('invalid MCAP header')
            stream.seek(-8, 2)
            if stream.read(8) != MCAP_MAGIC:
                raise ValueError('MCAP footer was not finalized')
        artifacts.append(artifact(file))
    # Полное чтение проверяет записи сообщений, а не только наличие метаданных.
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(path), storage_id='mcap'),
                rosbag2_py.ConverterOptions('', ''))
    observed = Counter()
    first_ns = last_ns = None
    while reader.has_next():
        topic, _, stamp = reader.read_next()
        observed[topic] += 1
        first_ns = stamp if first_ns is None else min(first_ns, stamp)
        last_ns = stamp if last_ns is None else max(last_ns, stamp)
    if not counts_match_metadata(observed, topic_counts):
        raise ValueError(f'metadata/read message counts differ: {observed} vs {topic_counts}')
    if sum(observed.values()) != metadata['message_count']:
        raise ValueError('metadata total count differs')
    info = subprocess.run(['ros2', 'bag', 'info', str(path)], capture_output=True, text=True,
                          timeout=30, check=True)
    (path.parent/f'{path.name}-info.txt').write_text(info.stdout+info.stderr)
    return {'status': 'valid_closed_mcap', 'bag_role': 'inputs_without_gt' if inputs else 'evaluation_with_gt',
            'topic_counts': topic_counts, 'observed_nonempty_topic_counts': dict(observed),
            'message_count': sum(observed.values()), 'first_bag_stamp_ns': first_ns,
            'last_bag_stamp_ns': last_ns, 'artifacts': artifacts,
            'expected_role_topic_contract_verified': True}


def run(session, wait, expected_domain):
    if expected_domain is not None and os.environ.get('ROS_DOMAIN_ID', '0') != str(expected_domain):
        raise ValueError('ROS_DOMAIN_ID differs from --expected-domain; no recorder was stopped')
    result_path = session/'recorder-stop-result.json'
    result = {'schema': 1, 'status': 'waiting_for_stop_request' if wait else 'stopping',
              'domain': os.environ.get('ROS_DOMAIN_ID'), 'created_wall_ns': time.time_ns(),
              'method': 'ROS rosbag2_interfaces/srv/Stop; metadata/footer/full sequential read validation; only verified recorder PIDs may be terminated afterwards',
              'helper_sha256': hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
              'scope': 'Only recorder services/processes; no scene/controller/process shutdown'}
    atomic_json(result_path, result)
    rclpy.init()
    node = Node('g1_mapping_recorder_closer')
    clients = [node.create_client(Stop, f'/{name}/stop') for name in NODES]
    try:
        ready = all(client.wait_for_service(timeout_sec=15) for client in clients)
        if not ready:
            raise RuntimeError('one or both native recorder stop services unavailable')
        if wait:
            (session/'recorder-closer-ready').write_text('native Stop services discovered\n')
            while not (session/'recorders-stop.request').exists():
                rclpy.spin_once(node, timeout_sec=.2)
        result['stop_requested_wall_ns'] = time.time_ns()
        futures = [client.call_async(Stop.Request()) for client in clients]
        deadline = time.monotonic()+30
        while not all(future.done() for future in futures) and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.1)
        if not all(future.done() and future.exception() is None for future in futures):
            raise RuntimeError('native Stop service did not finish within 30 seconds')
        result['services_stopped'] = list(NODES)
        result['services_completed_wall_ns'] = time.time_ns()
        # Сервис возвращает ответ после закрытия записи в Recorder::stop(). В некоторых
        # версиях CLI исполнитель продолжает работать; нельзя полагаться на игнорируемый SIGINT.
        result['bags'] = {
            'inputs': validate_bag(session/'bags/inputs', True),
            'evaluation': validate_bag(session/'bags/evaluation', False),
        }
        pids_file = session/'recorder-pids.txt'
        signalled = []
        if pids_file.exists():
            for pid in map(int, pids_file.read_text().split()):
                command_path = Path(f'/proc/{pid}/cmdline')
                if not command_path.exists():
                    continue
                command = command_path.read_bytes().split(b'\0')
                if is_expected_recorder(command):
                    os.kill(pid, signal.SIGTERM)
                    signalled.append(pid)
        result['verified_recorder_pids_sent_term_after_valid_close'] = signalled
        result['status'] = 'pass_both_bags_closed_and_fully_readable'
        result['finished_wall_ns'] = time.time_ns()
        atomic_json(result_path, result)
        (session/'recorders-closed.ok').write_text('PASS both finalized MCAP bags and input/GT separation\n')
    except Exception as error:
        result['status'] = 'failed'
        result['error'] = repr(error)
        atomic_json(result_path, result)
        raise
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('session', type=Path)
    parser.add_argument('--wait-for-request', action='store_true')
    parser.add_argument('--expected-domain', type=int)
    parser.add_argument('--validate-only', action='store_true',
                        help='Read closed bags and write validation JSON; call no ROS service or signal')
    args = parser.parse_args()
    if args.validate_only:
        result = {'schema': 1, 'status': 'pass_closed_bags_validation',
                  'method': 'Read-only MCAP/metadata verification; no Stop service or process signal',
                  'helper_sha256': hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
                  'bags': {'inputs': validate_bag(args.session/'bags/inputs', True),
                           'evaluation': validate_bag(args.session/'bags/evaluation', False)}}
        atomic_json(args.session/'recorder-validation-result.json', result)
    else:
        run(args.session, args.wait_for_request, args.expected_domain)
