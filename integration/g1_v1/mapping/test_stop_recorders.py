"""Проверяем точное сопоставление argv в инструменте завершения только заданных процессов записи."""
import unittest

from stop_recorders import counts_match_metadata, is_expected_recorder


class RecorderArgumentsTest(unittest.TestCase):
    def test_accepts_exact_cli_node_argument(self):
        self.assertTrue(is_expected_recorder([
            b'/usr/bin/python3', b'/opt/ros/jazzy/bin/ros2', b'bag', b'record',
            b'--node-name', b'g1_mapping_input_recorder']))

    def test_accepts_exact_ros_node_remap(self):
        self.assertTrue(is_expected_recorder([
            b'ros2', b'bag', b'record', b'--ros-args',
            b'-r', b'__node:=g1_mapping_evaluation_recorder']))

    def test_rejects_other_and_partial_names(self):
        for token in (b'g1_method_a', b'g1_mapping_input_recorder_backup',
                      b'__node:=g1_mapping_evaluation_recorder_backup',
                      b'/tmp/g1_mapping_input_recorder', b'--node-name=g1_mapping_input_recorder'):
            with self.subTest(token=token):
                self.assertFalse(is_expected_recorder([b'ros2', b'bag', b'record', token]))

    def test_requires_separate_bag_and_record_tokens(self):
        for args in ([b'ros2', b'bag', b'play', b'g1_mapping_input_recorder'],
                     [b'localization_node', b'g1_mapping_input_recorder'],
                     [b'python3', b'bag record', b'g1_mapping_input_recorder']):
            with self.subTest(args=args):
                self.assertFalse(is_expected_recorder(args))

    def test_accepts_optional_topic_with_zero_registered_messages(self):
        self.assertTrue(counts_match_metadata({'/evaluation/ground_truth': 5},
                                             {'/evaluation/ground_truth': 5, '/diagnostics': 0}))

    def test_rejects_wrong_counts_and_extra_read_topics(self):
        self.assertFalse(counts_match_metadata({'/evaluation/ground_truth': 4},
                                              {'/evaluation/ground_truth': 5, '/diagnostics': 0}))
        self.assertFalse(counts_match_metadata({'/unexpected': 1}, {'/diagnostics': 0}))


if __name__ == '__main__':
    unittest.main()
