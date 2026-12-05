"""Синтетические проверки подготовки данных; эти строки нельзя смешивать с метриками живого запуска."""
import csv
import json
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
from capture_runtime_window import capture, HEADER


def write(path, data):
    with path.open('w', newline='') as stream:
        output = csv.writer(stream, lineterminator='\n')
        output.writerow(HEADER.decode().split(','))
        output.writerows(data)


def main(executable):
    with TemporaryDirectory() as directory:
        root = Path(directory)
        live = root/'synthetic'
        live.mkdir()
        source = []
        nodes = []
        observer = []
        for tick in range(1, 6):
            stamp = tick*1_000_000_000
            steady = 10_000_000_000+stamp
            source += [[event, stamp, stamp, steady, 0, budget, 'published', 1, 0]
                       for event, budget in [('wheel_source_publish', 20000), ('scan_source_publish', 100000)]]
            outcome = {1: ('no_map', 0, 0), 2: ('accepted_fixed_fallback', 1, 1),
                       3: ('scan_match_failed', 0, 0)}.get(tick, ('accepted', 1, 0))
            nodes += [
                ['wheel_callback', stamp, stamp, steady+1_000_000, 10, 20000, 'published', 1, 0],
                ['scan_callback', stamp, stamp, steady+1_000_000, 100001 if tick == 2 else 10,
                 100000, *outcome],
            ]
            observer += [[event, stamp, stamp, steady+(30_000_000 if tick == 3 else 2_000_000),
                          0, budget, 'received', 1, 0]
                         for event, budget in [('odom_receive', 20000), ('pose_receive', 100000)]]
        write(live/'source.csv', source)
        extra = ['wheel_callback', 6_000_000_000, 6_000_000_000, 16_001_000_000, 10, 20000, 'published', 1, 0]
        write(live/'A.csv', nodes+[extra])
        write(live/'B.csv', nodes)
        write(live/'A-observer.csv', observer[:-2])
        write(live/'B-observer.csv', observer)
        with (live/'A.csv').open('ab') as stream:
            stream.write(b'wheel_callback,60000')
        output = root/'bounded'
        manifest = capture(live, output, executable, 2_000_000_000, 2_000_000_000)
        assert manifest['common_cutoff_source_sim_ns'] == 4_000_000_000
        assert (output/'raw/A.csv').read_bytes() == (live/'A.csv').read_bytes()
        assert (output/'raw-complete/A.csv').read_bytes().endswith(b'\n')
        report = json.loads((output/'cut/A.json').read_text())
        scan = report['events']['scan_callback']
        assert scan['samples'] == 4 and scan['fallback'] == 1
        assert scan['outcomes']['no_map'] == 1 and scan['outcomes']['scan_match_failed'] == 1
        assert scan['callback_budget_overruns'] == 1
        assert report['one_host_paths']['paths']['wheel_to_odom_receive']['budget_overruns'] == 1
        assert manifest['A']['raw_unmatched_missing_stamp_classification']['wheel_to_callback'] == {'beyond_source_buffer_tail': 1}
        assert manifest['binary_sha256_before'] == manifest['binary_sha256_after']
        try:
            capture(live, root/'not-ready', executable, 10_000_000_000, 2_000_000_000)
            raise AssertionError('must reject an unfilled postroll')
        except ValueError as error:
            assert 'not ready' in str(error)
        write(live/'source.csv', source+[source[0]])
        try:
            capture(live, root/'rewound', executable, 2_000_000_000, 2_000_000_000)
            raise AssertionError('must reject a clock rewind')
        except ValueError as error:
            assert 'rewind' in str(error)
        assert json.loads((root/'rewound/manifest.json').read_text())['status'] == 'capture_not_accepted'
    print('PASS synthetic bounded-window preparation contracts (real C++ aggregator)')


if __name__ == '__main__':
    main(Path(sys.argv[1]))
