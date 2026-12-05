"""Проверить расчёт метрик времени, сброс часов и отклонение повреждённой телеметрии."""
import csv
import json
import math
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory


HEADER = ['event', 'source_stamp_ns', 'received_sim_ns', 'steady_ns', 'duration_us',
          'budget_us', 'outcome', 'accepted', 'fallback']


def write(path, rows):
    with path.open('w', newline='') as stream:
        writer = csv.writer(stream)
        writer.writerow(HEADER)
        writer.writerows(rows)


def main(executable):
    with TemporaryDirectory() as directory:
        path = Path(directory)/'runtime.csv'
        rows = [
            ['scan_callback', 0, 1_000_000, 1_000_000_000, 1000, 100000, 'accepted', 1, 0],
            ['scan_callback', 100_000_000, 99_000_000, 1_100_000_000, 2000, 100000, 'accepted_fixed_fallback', 1, 1],
            ['scan_callback', 300_000_000, 303_000_000, 1_400_000_000, 200001, 100000, 'accepted', 1, 0],
            ['scan_callback', 0, 0, 1_500_000_000, 500, 100000, 'invalid_scan', 0, 0],
        ]
        write(path, rows)
        result = json.loads(subprocess.check_output([executable, path], text=True))['events']['scan_callback']
        assert result['samples'] == 4
        assert math.isclose(result['callback_us']['p50'], 1500)
        assert result['callback_us']['max'] == 200001
        assert result['callback_budget_overruns'] == 1
        assert result['observed_missing_source_ticks'] == 1
        assert result['source_gaps_over_nominal_period'] == 1
        assert result['negative_source_age_samples'] == 1
        assert result['clock_rewinds'] == 1
        assert result['accepted'] == 3 and result['fallback'] == 1
        assert result['outcomes']['invalid_scan'] == 1
        # Новый процесс или файл начинает отдельный интервал наблюдения.
        second = Path(directory)/'second.csv'
        write(second, [rows[0]])
        merged = json.loads(subprocess.check_output([executable, path, second], text=True))['events']['scan_callback']
        assert merged['samples'] == 5 and merged['clock_rewinds'] == 1

        # Процессы источника и приёмника используют общую точку отсчёта монотонных часов Linux.
        # Для повторных ROS-меток после сброса выбирается последняя предшествующая публикация.
        source = Path(directory)/'source.csv'
        callback = Path(directory)/'node.csv'
        observer = Path(directory)/'observer.csv'
        write(source, [
            ['wheel_source_publish', 1_000_000_000, 1_000_000_000, 1_000_000_000, 0, 20000, 'published', 1, 0],
            ['scan_source_publish', 200_000_000, 200_000_000, 1_500_000_000, 0, 100000, 'published', 1, 0],
            ['wheel_source_publish', 1_000_000_000, 1_000_000_000, 2_000_000_000, 0, 20000, 'published', 1, 0],
            ['wheel_source_publish', 2_000_000_000, 2_000_000_000, 3_010_000_000, 0, 20000, 'published', 1, 0],
        ])
        callback_rows = [
            ['wheel_callback', 1_000_000_000, 1_000_000_000, 1_001_000_000, 10, 20000, 'published', 1, 0],
            ['wheel_callback', 1_000_000_000, 1_000_000_000, 2_025_000_000, 10, 20000, 'published', 1, 0],
            ['wheel_callback', 2_000_000_000, 2_000_000_000, 3_000_000_000, 10, 20000, 'published', 1, 0],
            ['wheel_callback', 3_000_000_000, 3_000_000_000, 4_000_000_000, 10, 20000, 'published', 1, 0],
            ['scan_callback', 200_000_000, 200_000_000, 1_502_000_000, 10, 100000, 'accepted', 1, 0],
        ]
        write(callback, callback_rows)
        write(observer, [
            ['odom_receive', 1_000_000_000, 1_000_000_000, 1_010_000_000, 0, 20000, 'received', 1, 0],
            ['odom_receive', 1_000_000_000, 1_000_000_000, 2_030_000_000, 0, 20000, 'received', 1, 0],
            ['pose_receive', 1_000_000_000, 1_000_000_000, 2_100_000_000, 0, 100000, 'received', 1, 0],
            ['wheel_to_pose_observed', 9, 9, 2_100_000_000, 0, 100000, 'sensor_not_received_before_output', 0, 0],
        ])
        report = json.loads(subprocess.check_output([executable, observer, source, callback], text=True))
        paths = report['one_host_paths']['paths']
        assert report['one_host_paths']['available']
        wheel = paths['wheel_to_callback']
        assert wheel['source_samples'] == 3 and wheel['target_samples'] == 4
        assert wheel['matched'] == 2 and wheel['source_samples_without_target'] == 1
        assert wheel['unmatched_missing_source_stamp'] == 1 and wheel['unmatched_no_causal_source'] == 1
        assert wheel['latency_us']['p50'] == 13000 and wheel['latency_us']['max'] == 25000
        assert wheel['budget_overruns'] == 1
        assert paths['scan_to_callback']['latency_us']['max'] == 2000
        assert paths['wheel_to_odom_receive']['latency_us']['max'] == 30000
        assert paths['wheel_to_odom_receive']['budget_overruns'] == 1
        assert paths['wheel_to_pose_receive']['latency_us']['max'] == 100000
        assert report['events']['wheel_to_pose_observed']['duration_samples'] == 0
        assert report['events']['wheel_to_pose_observed']['duration_us'] is None
        write(second, [callback_rows[0]])
        failed = subprocess.run([executable, source, callback, second], capture_output=True, text=True)
        assert failed.returncode != 0 and 'one method callback file' in failed.stderr
        rows[0][4] = -1
        write(path, rows)
        failed = subprocess.run([executable, path], capture_output=True, text=True)
        assert failed.returncode != 0 and 'duration' in failed.stderr
        path.write_text('wrong,header\n')
        failed = subprocess.run([executable, path], capture_output=True, text=True)
        assert failed.returncode != 0 and 'header' in failed.stderr


if __name__ == '__main__':
    main(sys.argv[1])
