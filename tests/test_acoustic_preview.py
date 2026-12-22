"""Message and analytic direction checks only. No ROS, maps or device access."""
import json
import math
from pathlib import Path
import unittest

import numpy as np

from native.acoustic import Bearing, decode, MAX_AGE
from native.obstacle_plan import ObstaclePreview

ROOT = Path(__file__).resolve().parents[1]
# Native odometry from openfield_20261221_1849 / 004.zip, row 0.
POSE = dict(position=np.array([2.4104366302490234,1.0020469427108765,.30595800280570984]),
            quaternion=np.array([-.02010265924036503,.005488138645887375,.01736125536262989,.9996320009231567]))
STAMP = 1797879024.505


def xyz(seq, vector, **overrides):
    msg = dict(kind='direction',source_id='acoustic',session_id='test',seq=seq,
               frame_id='body',stamp_sec=STAMP+.256*seq,vector=vector,
               confidence=.9,valid=True)
    msg.update(overrides)
    return json.dumps(msg)


class AcousticPreviewTests(unittest.TestCase):
    def setUp(self):
        self.b = Bearing(4.)

    def feed(self, seq, vector, **kw):
        t = 517.903809777+.256*seq
        self.b.pose(t,POSE)
        self.b.receive(xyz(seq,vector,**kw),STAMP+.256*seq,t)

    def test_demo_degrees_and_end(self):
        for degrees in (45,-45):
            raw=dict(frame='base_link',azimuth_deg=degrees,valid=True,timestamp_ms=1797879024505)
            v = decode(json.dumps(raw))[3]
            self.assertAlmostEqual(math.degrees(math.atan2(v[1],v[0])),degrees)
        raw.update(azimuth_deg=None,valid=False)
        self.assertIsNone(decode(json.dumps(raw))[3])

    def test_body_only_without_pose(self):
        self.b.receive(xyz(0,[1,-1,.2]),STAMP,10.)
        self.assertIsNotNone(self.b.body)
        self.assertIsNone(self.b.target)
        self.b.expire(10.+MAX_AGE)
        self.assertIsNone(self.b.body)

    def test_xyz_target_is_horizontal_and_in_odom(self):
        self.feed(0,[1,-1,.2])
        delta = self.b.target-POSE['position'][:2]
        self.assertAlmostEqual(np.linalg.norm(delta),4.)
        self.assertLess(delta[1],0.)
        self.assertGreater(delta[0],0.)
        self.assertFalse(np.allclose(delta,[math.sqrt(8),-math.sqrt(8)]))

    def test_jitter_and_two_distinct_observations(self):
        self.feed(0,[1,0,0])
        original = self.b.target.copy()
        self.feed(1,[1,.01,0])
        self.feed(2,[0,1,0])
        self.feed(2,[0,1,0])
        np.testing.assert_array_equal(self.b.target, original)
        self.feed(3,[0,1,0])
        self.assertFalse(np.allclose(self.b.target,original))

    def test_opposite_direction_and_roll(self):
        origin = POSE['position'][:2]
        forward = np.array([1.,0.])
        self.b.update(forward,origin)
        self.b.update(forward,origin+2.01*forward)
        np.testing.assert_allclose(self.b.target,origin+6.01*forward)
        for _ in range(2):
            self.b.update(-forward,origin)
        np.testing.assert_allclose(self.b.target,origin-4.*forward)

    def test_stale_invalid_low_confidence_and_replay(self):
        self.feed(0,[1,0,0])
        deadline = self.b.deadline
        self.b.receive(xyz(0,[1,0,0]),STAMP+.1,518.1)
        self.assertEqual(self.b.deadline,deadline)
        self.feed(1,None,valid=False)
        self.assertIsNone(self.b.target)
        self.feed(2,[1,0,0],confidence=.1)
        self.assertEqual(self.b.reason,'low_confidence')
        self.b.receive(xyz(3,[1,0,0]),STAMP+2.,520.)
        self.assertIsNone(self.b.body)
        self.assertEqual(self.b.reason,'stale_or_future_timestamp')

    def test_bad_frame_and_bad_vectors(self):
        for v in ([0,0,0],[1,2],[float('nan'),1,0]):
            with self.assertRaises(ValueError):
                decode(xyz(0,v))
        with self.assertRaisesRegex(ValueError,'mic_rotation_required'):
            decode(xyz(0,[1,0,0],frame_id='mic_array'))
        self.feed(1,[0,0,1])
        self.assertEqual(self.b.reason,'nearly_vertical')

    def test_cannot_inject_into_handoff(self):
        cfg=json.loads((ROOT/'config/native_obstacle_plan.json').read_text())
        with self.assertRaisesRegex(ValueError,'exclusive_preview_target_required'):
            ObstaclePreview(cfg, remote_start=True).snapshot(1.,preview_target_xy=[1.,0.])


if __name__ == '__main__':
    unittest.main()
