"""Проверяем признаки, отличающие настоящие скан, карту и ковариацию от фиктивных данных."""
import math
from types import SimpleNamespace as Object
import unittest

from check_live import consistent_static_transform, covariance, publisher_gid, validate_map, validate_scan


class LiveValidationTest(unittest.TestCase):
    def test_callback_gid_accepts_jazzy_metadata_variants(self):
        value = bytes(range(16))
        self.assertEqual(publisher_gid({'publisher_gid': value}), value.hex())
        self.assertEqual(publisher_gid(Object(publisher_gid=list(value))), value.hex())
        self.assertIsNone(publisher_gid({'source_timestamp': 123}))
        self.assertIsNone(publisher_gid(Object()))
        for info in ({'publisher_gid': bytes(16)}, {'publisher_gid': 'invalid'}):
            with self.subTest(info=info), self.assertRaises(ValueError):
                publisher_gid(info)

    def test_conflicting_static_mount_is_detected_without_callback_gid(self):
        transform = (0.4, 0.0, 0.055, 0.0, 0.0, 0.0, 1.0)
        consistent_static_transform(transform, transform)
        consistent_static_transform(transform, (*transform[:3], 0.0, 0.0, 0.0, -1.0))
        with self.assertRaisesRegex(ValueError, 'inconsistent duplicate'):
            consistent_static_transform(transform, (0.202, 0.0, 0.22, 0.0, 0.0, 0.0, 1.0))

    def test_unknown_map_cells_remain_valid(self):
        message = Object(info=Object(width=3, height=1, resolution=0.05), data=[-1, 0, 100])
        validate_map(message)
        message.data[0] = -2
        with self.assertRaisesRegex(ValueError, 'occupancy'):
            validate_map(message)

    def test_missing_scan_returns_are_allowed_but_no_usable_scan_fails(self):
        message = Object(ranges=[1.0, math.inf, math.nan], angle_min=-1.0, angle_max=1.0,
                         angle_increment=1.0, range_min=0.05, range_max=10.0)
        validate_scan(message)
        message.ranges = [math.inf] * 3
        with self.assertRaisesRegex(ValueError, 'no usable'):
            validate_scan(message)

    def test_incorrect_scan_extent_is_rejected(self):
        message = Object(ranges=[1.0] * 3, angle_min=-1.0, angle_max=1.0,
                         angle_increment=0.5, range_min=0.05, range_max=10.0)
        with self.assertRaisesRegex(ValueError, 'ray count'):
            validate_scan(message)

    def test_positive_diagonal_does_not_hide_indefinite_covariance(self):
        values = [0.0] * 36
        values[0] = values[7] = values[35] = 1.0
        covariance(values)
        values[1] = values[6] = 2.0
        with self.assertRaisesRegex(ValueError, 'positive definite'):
            covariance(values)
        values[6] = 0.0
        with self.assertRaisesRegex(ValueError, 'asymmetric'):
            covariance(values)


if __name__ == '__main__':
    unittest.main()
