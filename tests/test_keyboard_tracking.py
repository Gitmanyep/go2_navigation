"""Keyboard and scheduling checks without ROS, sensors or a robot."""
from concurrent.futures import Future
import json
from pathlib import Path
import unittest
import numpy as np
from unittest.mock import Mock, patch

from control.plan_link import MAX_AGE, checked_twist
from native.obstacle_plan import ObstaclePreview, Reference, RoutePlanner


class KeyboardTrackingTests(unittest.TestCase):
    def setUp(self):
        cfg = Path(__file__).resolve().parents[1]/'config/native_obstacle_plan.json'
        self.engine = ObstaclePreview(json.loads(cfg.read_text()), latch_direction_goal=True)
        self.worker = Mock()
        self.planner = RoutePlanner(self.worker)

    def test_heartbeat_holds_second_press_reanchors(self):
        e = self.engine
        e.set_direction([1,1,0],1.,command=('kbd',1))
        target = (5.138898665451681,3.9268620275621657)
        e.direction_target = target
        e.set_direction([1,1,0],1.1,command=('kbd',1))
        self.assertIs(e.direction_target,target)
        e.set_direction([1,1,0],1.2,command=('kbd',2))
        self.assertIsNone(e.direction_target)

    def test_task_retained_without_permission(self):
        e = self.engine
        e.set_direction([1,1,0],1.,command=('kbd',1))
        target = (5.138898665451681,3.9268620275621657)
        e.direction_target = target
        e.remote_start = True
        e.zone_press = 1.
        e.remote_start_zone(None)
        self.assertEqual(e.navigation_task(1.2,'preview_waiting_for_ab')['state'],'ACTIVE')
        self.assertEqual(e.navigation_task(1.8,'direction_expired')['state'],'INPUT_STALE')
        e.set_direction([1,1,0],1.81,command=('kbd',1))
        self.assertIs(e.direction_target,target)
        self.assertIsNone(e.zone_press)
        e.set_direction([0,0,0],1.82,command=('kbd',2))
        self.assertEqual(e.navigation_task(1.83,'waiting_for_goal'),dict(state='IDLE'))

    def test_clear_and_new_session(self):
        e = self.engine
        e.set_direction([1,1,0],1.,command=('kbd',1))
        e.direction_target = (5.13,3.92)
        e.set_direction([1,1,0],1.1,command=('new',1))
        self.assertIsNone(e.direction_target)
        e.set_direction([0,0,0],1.2,command=('new',2))
        self.assertIsNone(e.direction)

    def test_worker_does_not_block_or_duplicate(self):
        job = dict(key=('kbd',1))
        pending = self.worker.submit.return_value = Future()
        self.planner.request(job)
        self.planner.request(job)
        self.worker.submit.assert_called_once()
        self.assertIsNone(self.planner.poll(job['key'],1.))
        self.planner.invalidate()
        self.assertTrue(pending.cancelled())

    def test_old_result_after_retarget(self):
        pending = self.worker.submit.return_value = Future()
        self.planner.request(dict(key=('kbd',1)))
        ref = Reference(('kbd',1),1.,1.,None,((1,1),),'desired')
        pending.set_result(dict(reference=ref))
        self.assertIsNone(self.planner.poll(('kbd',2),1.05))

    def test_lease_cannot_extend_past_500_ms(self):
        self.assertEqual(MAX_AGE,.50)
        packet = dict(reason='ready',started=1.,deadline=1.50,twist=[.1,0.])
        self.assertIsNotNone(checked_twist(packet,1.499))
        self.assertIsNone(checked_twist(packet,1.50))
        self.assertIsNone(checked_twist(dict(packet,deadline=1.501),1.10))
        self.assertIsNone(checked_twist(dict(packet,tracking_started=.99),1.10))
        self.assertIsNone(checked_twist(dict(packet,tracking_started=1.01),1.10))

    def test_roll_retains_bearing_and_requires_tracking(self):
        e = self.engine
        e.set_direction([1,0,0],1.,command=('kbd',1))
        forward,left = np.eye(2)
        start = np.array([4.605652332305908,1.0814967155456543])
        first = e.direction_waypoint(start,forward,False)
        later = start+forward*2.1
        self.assertIs(first,e.direction_waypoint(later,left,False))
        advanced = e.direction_waypoint(later,left,True)
        np.testing.assert_allclose(advanced,later+4*forward)
        e.set_direction([1,0,0],1.2,command=('kbd',2))
        np.testing.assert_allclose(e.direction_waypoint(later,left,True),later+4*left)
        e.s['rolling_direction_goal'] = False
        self.assertIs(e.direction_target,e.direction_waypoint(later+3*left,left,True))

    def test_guide_cannot_chain_across_commands_or_renew_itself(self):
        p = self.planner
        key = (3,1.,((4.,0.),1),.05,0)
        p.dispatched = (Mock(key=key),1.,(.5,.36),dict(target_xy=[5.13,3.92]))
        self.assertIsNone(p.local_guide(key,1.1))
        p.tracking = True
        self.assertEqual(p.local_guide(key,1.4)[1],1.5)
        for index,value in enumerate([4,1.2,((4.,0.),2),.1,1]):
            other = list(key)
            other[index] = value
            self.assertIsNone(p.local_guide(tuple(other),1.4))
        p.sent(dict(reason='local_arc_checked',tracking_started=1.4))
        self.assertIsNone(p.local_guide(key,1.5))
        p.invalidate()
        self.assertIsNone(p.local_guide(key,1.42))

    def test_local_packet_requires_grid_motion_check_and_fresh_input(self):
        from control.plan_link import plan_packet
        e = self.engine
        e.set_direction([1,0,0],1.,command=('kbd',1))
        e.zone_press = .98
        e.voxel_clock.deadline = e.pose_clock.deadline = 1.45
        e.scan.clock.observe(10.,'odom',1.)
        snap = dict(reason='local_arc_checked',valid=True,start_clearance_override=False,
            ground_fit=dict(state='connected'),start_evidence='ground_candidate',
            arc_grid_clear=True,tracking_started=1.,guide_until=1.24,deskewed_stamp=10.,
            pursuit=dict(selected='slow'),candidate=[.2,0.],
            sweep=dict(state='blocked'),motion_check=dict(state='clear',first_block=None,requested_candidate=[.2,0.]))
        packet = plan_packet(e,snap,1.,None)
        self.assertTrue(packet['local_only'])
        self.assertEqual(packet['deadline'],1.24)
        self.assertEqual(plan_packet(e,dict(snap,guide_until=1.5),1.,None)['deadline'],1.45)
        for change in (dict(arc_grid_clear=False),dict(candidate=[.3,0.]),
                dict(motion_check=dict(snap['motion_check'],state='blocked')),dict(tracking_started=.9),
                dict(guide_until=1.),dict(deskewed_stamp=9.),dict(start_evidence='obstacle')):
            self.assertNotIn('twist',plan_packet(e,dict(snap,**change),1.,None))


class ReplanWaitTests(unittest.TestCase):
    """Recorded timings and distances only. No motion, grid or cloud input."""

    def test_wait_requires_current_ownership_request_and_budget(self):
        from native.obstacle_node import can_wait_without_renewal
        # 13:10 run, decision around 1085.97 with ~70 ms left.
        args = dict(reason='replan_check_clear',owner='PLANNER',request=1085.6,
                    previous_request=1085.6,deadline=1086.041,now=1085.971,input_deadline=1086.23)
        self.assertTrue(can_wait_without_renewal(**args))
        for change in (dict(reason='route_pending'),dict(reason='sweep_blocked'),
                       dict(reason='deskewed_timeout'),dict(owner='MANUAL'),
                       dict(request=None),dict(previous_request=None),dict(request=1085.7),
                       dict(now=1086.041),dict(now=1086.042),dict(deadline=None),
                       dict(input_deadline=1086.02)):
            self.assertFalse(can_wait_without_renewal(**dict(args,**change)),change)

    @patch('native.obstacle_plan.arc_block',return_value=None)
    def test_wait_checks_dispatched_arc_without_prefix_distance(self,arc):
        planner = RoutePlanner(None)
        planner.tracking = True
        ref = Mock(started=1.,key=(0,1,2,.05))
        ref.matches.return_value = True
        def reject(*args,report):
            report['reason'] = 'diagonal_blocked'
        ref.validated_suffix.side_effect = reject
        planner.dispatched = (ref,1.,(.5,.36),dict(bearing_rad=.2,lookahead_m=.7))
        xy = [4.605652332305908,1.0814967155456543]
        def check(key,report):
            return planner.transition(key,1.1,None,None,.1,None,None,xy,0.,
                                      dict(sweep_horizon_s=.8),report)
        report = {}
        self.assertEqual(check(ref.key,report),(.5,.36,.2))
        self.assertEqual(report['wait'],'current_arc')
        self.assertAlmostEqual(report['arc_travel_m'],.4)
        arc.assert_called_once_with(None,None,.1,xy,0.,.5,.36,.8)
        self.assertIsNone(check((0,1,3,.05),{}))
        arc.return_value = [62,53]
        self.assertIsNone(check(ref.key,report))
        self.assertEqual(report['wait'],'arc_blocked')
        ref.matches.return_value = False
        self.assertIsNone(check(ref.key,report))
        self.assertEqual(report['wait'],'reference_expired_or_reset')
