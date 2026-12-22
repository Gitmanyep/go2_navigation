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
