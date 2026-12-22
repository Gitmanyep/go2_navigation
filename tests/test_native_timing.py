"""Timing arithmetic and recorded diagnostics only. No ROS, SDK or scenes."""
import json
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np

from native.deskewed import height_masks
from native.obstacle_node import tracking_delay, take_cloud, encode_plan, refresh_delay, direction_receipt, check_delay, remaining_ms, sweep_failure
from native.footprint_sweep import refinement_tiers
from native.obstacle_plan import ObstaclePreview, StreamLease, Reference, RoutePlanner


class ObservationPolicyTests(unittest.TestCase):
    """Scalar conditions and recorded offsets only. No maps or cloud generation."""
    def setUp(self):
        self.cfg=json.loads((Path(__file__).resolve().parents[1]/'config/native_obstacle_plan.json').read_text())

    def test_common_height_limits(self):
        for dz, expected in ((.174,False),(.176,True),(.774,True),(.776,False)):
            collision,ground,low,above=height_masks(np.float64(dz),self.cfg,.05)
            self.assertEqual(bool(collision),expected)
            self.assertFalse(low)
            self.assertFalse(ground and collision)

    def test_tracking_wakes_for_new_scan_or_short_lease(self):
        self.assertEqual(tracking_delay(2444.84,2444.85,.04,2444.88919,.021,True),0.)
        self.assertLess(tracking_delay(2444.84,2444.85,.04,2444.88919,.021,False),.02)
        self.assertAlmostEqual(tracking_delay(1.,1.01,.09,1.25,.030,False),.04)
        self.assertEqual(tracking_delay(1.,1.01,0.,1.25,.030,False),0.)

    def test_latest_cloud_keeps_receipt_and_metadata(self):
        batch={'cloud': ('cloud',None,1.)}
        latest={'cloud': ('cloud',None,1.131),'metadata': ('metadata',None,1.13),'direction':9}
        drops={}
        take_cloud(latest,batch,drops,True)
        self.assertEqual(batch['cloud'][2],1.)
        self.assertIn('metadata',latest)
        take_cloud(latest,batch,drops,False)
        self.assertEqual(batch['cloud'][2],1.131)
        self.assertEqual(batch['metadata'][2],1.13)
        self.assertEqual(latest,{'direction':9})
        self.assertEqual(drops,{'cloud':1})

    def test_recorded_first_blocks_get_near_field_priority(self):
        # 232348. Recover measured yaw from the logged sample yaw and twist.
        for dx,dy,angle,t,w,tier in (
                (.57092,-.43910,-.51271,.8,-.8,1),
                (.06335,.62148,1.14591,.72727,.54562,1),
                (.87044,-.22133,-.32664,.8,-.18652,1),
                (-.30668,.01942,-3.10463,0.,-.34730,0)):
            self.assertEqual(int(refinement_tiers(self.cfg,dx,dy,angle-t*w,.05)),tier)

    def test_reference_lifetime_and_handoff_barrier(self):
        planner=RoutePlanner(None)
        key=(4,2233.,None,.05,planner.epoch)
        ref=Reference(key,2233.797578968,0.,None,(),'desired')
        planner.reference=ref
        self.assertIs(planner.poll(key,2233.87782112),ref)
        self.assertIsNone(planner.poll(key,2234.1))
        self.assertFalse(ref.matches(key,2233.7))
        planner.reference=ref
        planner.invalidate()
        self.assertIsNone(planner.poll(key,2233.88))
        self.assertFalse(ref.matches((*key[:-1],planner.epoch),2233.88))

    def test_inflation_scale(self):
        self.assertEqual(self.cfg['route_inflation_scale'],.6)
        for bad in (True,0,-.1,1.1,float('nan')):
            with self.assertRaisesRegex(ValueError,'route_inflation_scale'):
                ObstaclePreview(dict(self.cfg,route_inflation_scale=bad))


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

    def test_pending_fit_cannot_publish_after_reset_or_expiry(self):
        e = self.e
        clock = StreamLease(.5)
        clock.observe(self.stamp,'odom',self.received)
        pending = SimpleNamespace(generation=e.generation, mono=self.received, clock=clock)
        self.assertFalse(e.commit_cloud(pending, 1826.409461404))
        self.assertEqual(e.last_error,'native_input_timeout')
        self.assertFalse(e.voxel_clock.valid(self.received))
        e._reset_evidence(self.crossed)
        self.assertFalse(e.commit_cloud(pending,self.received))
        self.assertFalse(e.voxel_clock.valid(self.received))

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
            e._commit_roll(target,None,self.stamp)
        self.assertEqual(e.roll_count,0)
        np.testing.assert_array_equal(e.area_centre,self.old)
        e.voxel_clock.observe(self.stamp,'odom',self.received)
        e.ground_fit=dict(state='connected')
        anchor=np.array([-.35,1.55,-.0416666679084301])
        e._commit_roll(target,anchor,self.stamp)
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

    def test_balance_cost_is_symmetric_and_bounded(self):
        from native.obstacle_plan import _midline_shift
        from native.pure_pursuit import _balance_cost
        self.assertEqual(_midline_shift(.30,.50),-.10)
        self.assertEqual(_midline_shift(.50,.30),.10)
        self.assertEqual(_midline_shift(.30,np.inf),0.)
        self.assertEqual(_balance_cost(.10,.10),0.)
        self.assertEqual(_balance_cost(np.inf,.10),0.)
        self.assertAlmostEqual(_balance_cost(.10,.30),_balance_cost(.30,.10))
        self.assertLessEqual(_balance_cost(.10,.90),.12)

    def test_225318_left_obstacle_projection(self):
        from native.pure_pursuit import _side_gaps
        # First block at mono 1779.02 in the real 225318 run.
        yaw = 3.1095119598820737
        dx,dy = -3.45+3.1015608310699463, -.85+.56194007396698
        c,s = np.cos(yaw),np.sin(yaw)
        l,r = _side_gaps(c*dx+s*dy,c*dy-s*dx,.335,.18,.075*(abs(c)+abs(s)))
        self.assertAlmostEqual(l,.042,delta=.002)
        self.assertTrue(np.isinf(r))

    def test_measured_offset_from_225318_reference(self):
        from native.obstacle_node import lateral_error
        reference=[[-1.75,-.65],[-5.05,-.35]]
        # Relative to the logged straight chord, not an inferred full path.
        pos=[-3.1015608310699463,-.56194007396698]
        self.assertAlmostEqual(lateral_error(pos,reference),.0348,delta=.001)
        self.assertAlmostEqual(lateral_error(pos,reference[::-1]),-.0348,delta=.001)
        self.assertIsNone(lateral_error(pos,[pos,pos]))

    def test_223106_expired_packet_is_not_ready(self):
        packet=dict(started=537.510558222,deadline=537.5466686499082,
                    requested_at=None,reason='ready')
        with patch('native.obstacle_node.time.monotonic',return_value=537.546744216):
            outgoing, data=encode_plan(packet)
        self.assertEqual(json.loads(data),outgoing)
        self.assertEqual(outgoing['reason'],'native_input_timeout')
        self.assertNotIn('deadline',outgoing)
        self.assertNotIn('twist',outgoing)
        with patch('native.obstacle_node.time.monotonic',return_value=537.510558222):
            self.assertEqual(encode_plan(packet)[0],packet)

    def test_223106_wait_bounded_by_previous_map(self):
        now,end=526.74915956,526.770985989
        self.assertAlmostEqual(refresh_delay(now,end,end,.03513,False),end-now)
        for previous,urgent in [(None,False),(now,False),(end,True)]:
            self.assertEqual(refresh_delay(now,end,previous,.03513,urgent),0.)
        self.assertEqual(refresh_delay(now,end,end,.01,False),0.)
        self.assertEqual(refresh_delay(end,end,end,.03513,False),0.)

    def test_queue_time_is_charged_once(self):
        # 201810 timing window. Age includes local waiting, even if the
        # direction was already queued when the ground fit started.
        received, now = 3687.294704288, 3687.436520786
        self.assertAlmostEqual(direction_receipt(received,now,now-received,.5),received)
        self.assertAlmostEqual(direction_receipt(received,now,.25,.5),now-.25)
        self.assertEqual(direction_receipt(received,now,-.01,.5),received)
        for age in (float('nan'),float('inf'),-.051,.501):
            with self.assertRaisesRegex(ValueError,'direction_timestamp_invalid'):
                direction_receipt(received,now,age,.5)

    def test_odometry_does_not_flood_checks(self):
        self.assertAlmostEqual(check_delay(0., .02, {'odom'}, ()), .08)
        self.assertAlmostEqual(check_delay(0., .02, {'metadata'}, ()), .08)

    def test_registered_scan_wakes_before_short_deadline(self):
        from native.obstacle_node import scan_delay
        self.assertEqual(scan_delay(0.,.01,.04,.06,.03,False),0.)
        self.assertEqual(scan_delay(0.,.01,.04,None,.03,True),0.)
        self.assertAlmostEqual(scan_delay(0.,.01,.04,.22,.03,False),.015)
        self.assertEqual(scan_delay(0.,.01,0.,.22,.03,False),0.)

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


class RegisteredScanTests(unittest.TestCase):
    """Lease and evidence rules only. No generated clouds or ROS."""
    def setUp(self):
        from control.plan_link import live_settings
        self.cfg=json.loads((Path(__file__).resolve().parents[1]/'config/native_obstacle_plan.json').read_text())
        self.engine=ObstaclePreview(live_settings(self.cfg),remote_start=True)

    def test_214205_centre_limit_and_scan_lease(self):
        s=self.engine.s
        self.assertEqual(s['ground_huber_delta_m'],.05)
        self.assertEqual(s['ground_centre_residual_m'],.08)
        self.assertLess(0.05535763800828209,s['ground_centre_residual_m'])
        self.assertEqual(self.engine.scan.clock.timeout,.50)
        for key,high in (('ground_centre_residual_m',.081),('deskewed_timeout_s',.501)):
            for value in (False,0,-1,high,float('nan')):
                with self.assertRaisesRegex(ValueError,key):
                    ObstaclePreview(dict(s,**{key:value}))

    def test_live_requires_both_topics(self):
        from control.plan_link import live_settings
        del self.cfg['topics']['deskewed']
        with self.assertRaises(ValueError):
            live_settings(self.cfg)

    def test_scan_is_required_and_limits_permission(self):
        from control.plan_link import plan_packet
        engine=self.engine
        engine.voxel_clock.deadline=1.6
        engine.pose_clock.deadline=1.6
        snap=dict(reason='obstacle_only_path_preview',valid=True,start_clearance_override=False,
            ground_fit=dict(state='connected'),path=[None,None],planned_distance_m=1.,
            motion_check=dict(state='clear',first_block=None,requested_candidate=[.1,0.]),candidate=[.1,0.])
        def check(now):
            return plan_packet(engine,snap,now,None)
        self.assertEqual(check(1.)['reason'],'deskewed_timeout')
        engine.scan.clock.observe(10.,'odom',1.)
        self.assertEqual(check(1.)['reason'],'deskewed_timeout')
        snap['deskewed_stamp']=10.
        self.assertEqual(check(1.)['deadline'],1.50)
        snap['sweep']=dict(state='blocked')
        self.assertEqual(check(1.40)['limit'],'deskewed')
        self.assertIn('twist',check(1.40))
        self.assertNotIn('twist',check(1.50))
        guard=snap.pop('motion_check')
        snap['sweep']=dict(state='clear')
        self.assertNotIn('twist',check(1.40))
        snap['motion_check']=guard
        self.assertEqual(check(1.26)['deadline'],1.50)
        self.assertEqual(check(1.51)['reason'],'deskewed_timeout')
        engine.pose_clock.deadline=1.24
        self.assertEqual(check(1.)['deadline'],1.24)
        self.assertEqual(check(1.)['limit'],'pose')
        engine.scan.reject('invalid_deskewed_cloud')
        self.assertEqual(check(1.)['reason'],'deskewed_timeout')

    def test_live_disallows_history_even_if_config_is_stale(self):
        from control.plan_link import live_settings
        stale = dict(self.cfg,history_ground_review=True)
        with self.assertRaises(ValueError):
            live_settings(stale)

    def test_rejection_invalidates_latest_pair(self):
        scan=self.engine.scan
        scan.reject('deskewed_timeout')
        self.assertFalse(scan.clock.valid(13.2))
        self.assertIsNone(scan.latest)
        self.assertFalse(scan.hits)
