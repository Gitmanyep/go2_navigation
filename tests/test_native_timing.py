"""Timing arithmetic and recorded diagnostics only. No ROS, SDK or scenes."""
import json
import unittest

from native.obstacle_node import check_delay, remaining_ms, sweep_failure
from native.obstacle_plan import StreamLease


class NavigationTimingTests(unittest.TestCase):
    def test_block_log_after_zone_release(self):
        # 230715, mono 1335.654235837. This is AFTER handback, not the stop frame.
        # At sample zero the measured and sampled centres coincide.
        xy=[.977527916431427,1.5266103744506836]
        hit=dict(kind='unknown',sample_s=0.,centre_xy=xy,cell_xy=[.95,1.45],declared=False)
        sweep=dict(state='blocked',mode='arc',first_block=hit,
                   requested_candidate=[.3836393989660629,.8])
        snap=dict(frame='odom',resolution=.1,pose=dict(position=xy),sweep=sweep,
                  start_zone_radius_m=.8,start_zone_centre_xy=None,start_zone_pressed_at=None)
        result=json.loads(json.dumps(sweep_failure(snap),allow_nan=False))
        block=result['first_block']
        self.assertEqual(block['kind'],'unknown')
        self.assertFalse(block['declared'])
        self.assertAlmostEqual(block['robot_distance_m'],.0814,places=3)
        self.assertEqual(block['sample_distance_m'],block['robot_distance_m'])
        self.assertIsNone(block['zone_distance_m'])
        self.assertIsNone(block['whole_cell_in_zone'])
        self.assertNotIn('robot_distance_m',hit)

    def test_no_block_record_when_unchecked_or_clear(self):
        for state in ('not_checked','circle_mode','clear'):
            self.assertIsNone(sweep_failure(dict(sweep=dict(state=state))))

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
