"""Готовим ограниченное окно времени выполнения без отбора удачных строк; все метрики считает C++."""
import argparse
from collections import Counter
import hashlib
import io
import json
from pathlib import Path
import subprocess
import time

HEADER = b'event,source_stamp_ns,received_sim_ns,steady_ns,duration_us,budget_us,outcome,accepted,fallback'
FILES = ('source.csv', 'A.csv', 'A-observer.csv', 'B.csv', 'B-observer.csv')
REQUIRED = {
    'source.csv': ('wheel_source_publish', 'scan_source_publish'),
    'A.csv': ('wheel_callback', 'scan_callback'),
    'B.csv': ('wheel_callback', 'scan_callback'),
    'A-observer.csv': ('odom_receive', 'pose_receive'),
    'B-observer.csv': ('odom_receive', 'pose_receive'),
}
PATHS = {
    'wheel_to_callback': ('wheel_source_publish', 'wheel_callback', 'node'),
    'scan_to_callback': ('scan_source_publish', 'scan_callback', 'node'),
    'wheel_to_odom_receive': ('wheel_source_publish', 'odom_receive', 'observer'),
    'wheel_to_pose_receive': ('wheel_source_publish', 'pose_receive', 'observer'),
}


def sha(data):
    return hashlib.sha256(data).hexdigest()


def rows(data):
    stream = io.BytesIO(data)
    if stream.readline().rstrip(b'\r\n') != HEADER:
        raise ValueError('unsupported CSV header')
    for line in stream:
        fields = line.rstrip(b'\r\n').split(b',')
        if len(fields) != 9:
            raise ValueError('corrupt complete CSV row')
        yield fields[0].decode(), int(fields[1]), int(fields[3]), line


def aggregate(executable, directory, method):
    command = [str(executable), str(directory/'source.csv'), str(directory/f'{method}.csv'),
               str(directory/f'{method}-observer.csv')]
    result = subprocess.run(command, capture_output=True, text=True, check=True)
    (directory/f'{method}.json').write_text(result.stdout)
    return json.loads(result.stdout), command


def capture(live, output, executable, completion_ns, postroll_ns, context=None,
            episode_status='unverified', episode_note=''):
    output.mkdir(parents=True, exist_ok=False)
    for name in ('raw', 'raw-complete', 'cut'):
        (output/name).mkdir()
    manifest = {
        'schema': 1, 'kind': 'bounded_live_webots_runtime_capture', 'status': 'copying',
        'episode_status': episode_status, 'episode_note': episode_note,
        'preparation_helper_sha256': sha(Path(__file__).read_bytes()),
        'metrics_implementation': 'C++17 localization_runtime_metrics; Python only copies data and cuts by the common source-stamp watermark.',
        'captured_wall_ns': time.time_ns(), 'input': str(live),
        'completion_source_sim_ns': completion_ns, 'minimum_postroll_sim_ns': postroll_ns,
        'selection_rule': 'Require every required stream to pass completion+postroll. Cut at the minimum last source stamp across all ten required streams. Retain every complete row from capture start through that stamp, regardless of latency, outcome, acceptance, fallback, movement, failure or idle phase.',
        'limits': 'Processes stay alive. Raw files preserve the exact read bytes, including any partial last line. Raw-complete removes only incomplete trailing bytes. Cut relies on monotonic source stamps and independent stream watermarks; it does not prove the absence of late DDS samples. All unmatched counts remain visible. This capture makes no route success claim.',
        'copies': [],
    }
    executable = executable.resolve()
    binaries = [executable.parent/name for name in ('localization_node', 'localization_runtime_observer', 'localization_runtime_metrics')]
    manifest['binary_sha256_before'] = {str(path): sha(path.read_bytes()) for path in binaries}
    captures = {}
    try:
        # Ограничиваем чтение предварительно измеренным размером, сохраняя исходный префикс дописываемого файла.
        for name in FILES:
            path = live/name
            size_before = path.stat().st_size
            with path.open('rb') as stream:
                raw = stream.read(size_before)
            size_after = path.stat().st_size
            if len(raw) != size_before or size_after < size_before:
                raise ValueError(f'{name}: live file was truncated while copying')
            end = raw.rfind(b'\n')
            if end < 0:
                raise ValueError(f'{name}: missing complete header')
            complete = raw[:end+1]
            (output/'raw'/name).write_bytes(raw)
            (output/'raw-complete'/name).write_bytes(complete)
            events = {}
            for event, stamp, steady, _ in rows(complete):
                stats = events.setdefault(event, {'rows': 0, 'first_source_stamp_ns': stamp,
                                                  'first_steady_ns': steady})
                if stats['rows'] and stamp < stats['last_source_stamp_ns']:
                    raise ValueError(f'{name}/{event}: source clock rewind; a single simulation cutoff is ambiguous')
                stats['rows'] += 1
                stats['last_source_stamp_ns'], stats['last_steady_ns'] = stamp, steady
            item = {
                'name': name, 'source_size_before': size_before, 'source_size_after': size_after,
                'raw_bytes': len(raw), 'raw_sha256': sha(raw),
                'incomplete_trailing_bytes': len(raw)-len(complete),
                'complete_sha256': sha(complete), 'events': events,
            }
            manifest['copies'].append(item)
            captures[name] = (complete, item)
        watermark = completion_ns + postroll_ns
        last_stamps = {}
        for name, required in REQUIRED.items():
            for event in required:
                stats = captures[name][1]['events'].get(event)
                if not stats or stats['last_source_stamp_ns'] < watermark:
                    raise ValueError(f'not ready: {name}/{event} has not passed {watermark} ns')
                last_stamps[f'{name}:{event}'] = stats['last_source_stamp_ns']
        cutoff = min(last_stamps.values())
        manifest['required_stream_last_source_stamps_ns'] = last_stamps
        manifest['common_cutoff_source_sim_ns'] = cutoff
        manifest['actual_postroll_sim_ns'] = cutoff-completion_ns
        for name, (complete, item) in captures.items():
            kept, tail = Counter(), Counter()
            with (output/'cut'/name).open('wb') as stream:
                stream.write(complete.split(b'\n', 1)[0]+b'\n')
                for event, stamp, _, line in rows(complete):
                    if stamp <= cutoff:
                        stream.write(line)
                        kept[event] += 1
                    else:
                        tail[event] += 1
            item['cut_kept_rows_by_event'] = dict(kept)
            item['cut_removed_tail_rows_by_event'] = dict(tail)
            item['cut_sha256'] = sha((output/'cut'/name).read_bytes())
        source_stamps = {event: set() for event in REQUIRED['source.csv']}
        for event, stamp, _, _ in rows(captures['source.csv'][0]):
            source_stamps[event].add(stamp)
        for method in ('A', 'B'):
            raw_report, raw_command = aggregate(executable, output/'raw-complete', method)
            cut_report, cut_command = aggregate(executable, output/'cut', method)
            classification = {}
            for name, (source_event, target_event, target_file) in PATHS.items():
                sources = source_stamps[source_event]
                first_source, last_source = min(sources), max(sources)
                counts = Counter()
                filename = f'{method}.csv' if target_file == 'node' else f'{method}-observer.csv'
                for event, stamp, _, _ in rows(captures[filename][0]):
                    if event != target_event or stamp in sources:
                        continue
                    reason = 'beyond_source_buffer_tail' if stamp > last_source else (
                        'before_source_buffer_head' if stamp < first_source else 'inside_source_span_missing_stamp')
                    counts[reason] += 1
                cpp_missing = raw_report['one_host_paths']['paths'][name]['unmatched_missing_source_stamp']
                if sum(counts.values()) != cpp_missing:
                    raise ValueError('raw missing-source classification disagrees with C++ result')
                classification[name] = dict(counts)
            manifest[method] = {
                'raw_command': raw_command, 'cut_command': cut_command,
                'raw_unmatched_missing_stamp_classification': classification,
                'raw_report_sha256': sha((output/'raw-complete'/f'{method}.json').read_bytes()),
                'cut_report_sha256': sha((output/'cut'/f'{method}.json').read_bytes()),
                'cut_one_host_paths': cut_report['one_host_paths'],
            }
        manifest['binary_sha256_after'] = {str(path): sha(path.read_bytes()) for path in binaries}
        if manifest['binary_sha256_before'] != manifest['binary_sha256_after']:
            raise ValueError('runtime binaries changed during capture')
        if context:
            context_bytes = context.read_bytes()
            (output/'context-provenance.json').write_bytes(context_bytes)
            manifest['context_provenance_sha256'] = sha(context_bytes)
        manifest['status'] = 'complete_bounded_window'
    except Exception as error:
        manifest['status'] = 'capture_not_accepted'
        manifest['error'] = str(error)
        raise
    finally:
        (output/'manifest.json').write_text(json.dumps(manifest, indent=2)+'\n')
    return manifest


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('live', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('cpp_metrics', type=Path)
    parser.add_argument('--completion-sim-ns', type=int, required=True)
    parser.add_argument('--postroll-sim-ns', type=int, default=2_000_000_000)
    parser.add_argument('--context-provenance', type=Path)
    parser.add_argument('--episode-status', choices=('complete', 'failed', 'stopped', 'unverified'),
                        default='unverified')
    parser.add_argument('--episode-note', default='')
    args = parser.parse_args()
    if args.completion_sim_ns < 0 or args.postroll_sim_ns < 0:
        parser.error('simulation times must be nonnegative')
    result = capture(args.live, args.output, args.cpp_metrics, args.completion_sim_ns,
                     args.postroll_sim_ns, args.context_provenance, args.episode_status,
                     args.episode_note)
    print(json.dumps({'output': str(args.output), 'cutoff_source_sim_ns': result['common_cutoff_source_sim_ns']}))
