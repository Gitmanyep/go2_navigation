"""Timing arithmetic and recorded diagnostics only. No ROS, SDK or scenes."""
import json
from pathlib import Path
import unittest

import numpy as np

from native.obstacle_node import check_delay, remaining_ms, sweep_failure
from native.obstacle_plan import ObstaclePreview, StreamLease


class WindowTimingTests(unittest.TestCase):
    """Window bookkeeping only, using the recorded 231445 stop boundary."""
    def setUp(self):
        cfg=json.loads((Path(__file__).resolve().parents[1]/'config/native_obstacle_plan.json').read_text())
        self.e=ObstaclePreview(dict(cfg,input_timeout_s=.5))
        self.old=np.array([-.3153497874736786,1.5350325107574463])
        self.new=np.array([-.5362772345542908,1.6966322660446167])
        self.e.floor_pose=self.old.copy()
        self.e.area_centre=self.old.copy()
        self.e.start_zone_centre=np.array([-.34958741068840027,1.5535680055618286])
        self.e.voxel_clock.observe(1797342781.222332,'odom',1825.011967319)
        # First direction record with the changed centre, not a fabricated pose.
        self.crossed=1825.050581145
        self.stamp=1797342781.361665
        self.received=1825.169470513

    def test_motion_does_not_revoke_or_extend_snapshot(self):
        e=self.e
        deadline=e.voxel_clock.deadline
        e._window_motion(self.new,False,self.crossed)
        e._window_motion(self.new,False,1825.148212857)
        self.assertEqual(e.roll_since,self.crossed)
        self.assertEqual(e.voxel_clock.deadline,deadline)
        self.assertTrue(e.voxel_clock.valid(1825.148212857))
        self.assertFalse(e.voxel_clock.valid(1826.409461404))
        np.testing.assert_array_equal(e.area_centre,self.old)
        e._window_motion(self.old,False,self.received)
        self.assertIsNone(e.roll_since)

    def test_roll_requires_new_paired_data_and_keeps_fixed_zone(self):
        e=self.e
        zone=e.start_zone_centre.copy()
        e._window_motion(self.new,False,self.crossed)
        # Check only timestamp gating, without odometry or cloud construction.
        e.pose=dict(position=self.new,stamp=1797342781.222332)
        e.pose_clock.deadline=1825.148212857+.24668
        self.assertIsNone(e._roll_target(self.stamp,1825.011967319))
        self.assertIsNone(e._roll_target(1797342780.2315228,self.received))
        self.assertIsNone(e._roll_target(self.stamp,1826.409461404))
        target=e._roll_target(self.stamp,self.received)
        self.assertIs(target,self.new)
        with self.assertRaisesRegex(ValueError,'rolling_ground_'):
            e._commit_roll(target,None,5.5,self.stamp)
        self.assertEqual(e.roll_count,0)
        np.testing.assert_array_equal(e.area_centre,self.old)
        e.voxel_clock.observe(self.stamp,'odom',self.received)
        e.ground_fit=dict(state='connected')
        anchor=np.array([-.35,1.55,-.0416666679084301])
        e._commit_roll(target,anchor,5.5,self.stamp)
        self.assertEqual(e.roll_count,1)
        self.assertIsNone(e.roll_since)
        self.assertEqual(e.last_roll_stamp,self.stamp)
        np.testing.assert_array_equal(e.area_centre,self.new)
        np.testing.assert_array_equal(e.start_zone_centre,zone)
        np.testing.assert_array_equal(e.ground_anchor,anchor)

    def test_hard_reset_cancels_pending_roll(self):
        e=self.e
        e._window_motion(self.new,False,self.crossed)
        e._reset_evidence(self.received)
        self.assertIsNone(e.roll_since)
        self.assertFalse(e.voxel_clock.valid(self.received))
        self.assertEqual(e.reset_mono,self.received)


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
