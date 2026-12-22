"""Keyboard and scheduling checks without ROS, sensors or a robot."""
from concurrent.futures import Future
import json
from pathlib import Path
import unittest
from unittest.mock import Mock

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

    def test_lease_cannot_extend_past_300_ms(self):
        self.assertEqual(MAX_AGE,.30)
        packet = dict(reason='ready',started=1.,deadline=1.30,twist=[.1,0.])
        self.assertIsNotNone(checked_twist(packet,1.299))
        self.assertIsNone(checked_twist(packet,1.30))
        self.assertIsNone(checked_twist(dict(packet,deadline=1.301),1.10))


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

    def test_only_distant_grid_changes_can_use_prefix(self):
        from native.obstacle_plan import prefix_covers_motion
        # openfield_20261221_1849/017.zip at monotonic 584.384833742
        xy = [4.605652332305908,1.0814967155456543]
        review = dict(reason='diagonal_blocked',cell_xy=[7.15,1.05],prefix_end_xy=[7.15,.95])
        self.assertTrue(prefix_covers_motion(review,xy,1.236))
        self.assertFalse(prefix_covers_motion(review,xy,2.6))
        self.assertFalse(prefix_covers_motion(review,xy,2.546))
        for failure in ('at_route_end','start_off_route','route_outside_grid'):
            self.assertFalse(prefix_covers_motion(dict(review,reason=failure),xy,1.236))
        del review['prefix_end_xy']
        self.assertFalse(prefix_covers_motion(review,xy,1.236))
