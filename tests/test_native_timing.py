"""Timing arithmetic and recorded timestamps only. No ROS, SDK or scenes."""
import unittest

from native.obstacle_node import check_delay, remaining_ms
from native.obstacle_plan import StreamLease


class NavigationTimingTests(unittest.TestCase):
    def test_odometry_does_not_flood_checks(self):
        self.assertAlmostEqual(check_delay(0., .02, {'odom'}, ()), .08)
        self.assertAlmostEqual(check_delay(0., .02, {'metadata'}, ()), .08)

    def test_new_input_advances_check_but_rate_is_bounded(self):
        for kind in ('cloud', 'direction'):
            self.assertAlmostEqual(check_delay(0., .02, {kind}, ()), .03)
            self.assertEqual(check_delay(0., .06, {kind}, ()), 0.)
        self.assertAlmostEqual(check_delay(0., .02, (), ('floor',)), .03)
        self.assertEqual(check_delay(0., .23, (), ()), 0.)

    def test_same_frame_checks_never_renew_source_time(self):
        # Source and bridge receipt from native_lidar_20261215_174450.
        stamp, received = 1797324060.9490292, 1647.829392166
        lease = StreamLease(.5)
        self.assertIsNone(remaining_ms(lease.deadline, received))
        lease.observe(stamp, 'odom', received)
        deadline = lease.deadline
        for now in (1648.117627913, 1648.374190268, 1648.611134789):
            self.assertEqual(lease.valid(now), remaining_ms(deadline, now) > 0)
            self.assertEqual(lease.deadline, deadline)
        self.assertFalse(lease.valid(1648.611134789))
        self.assertLess(remaining_ms(deadline, 1648.611134789), 0.)

    def test_repeat_invalidates_instead_of_extending(self):
        lease = StreamLease(.5)
        lease.observe(1797324060.9490292, 'odom', 1647.829392166)
        with self.assertRaisesRegex(ValueError, 'source_repeated_or_backlogged'):
            lease.observe(1797324060.9490292, 'odom', 1647.829392166)
        self.assertIsNone(remaining_ms(lease.deadline, 1647.829392166))
