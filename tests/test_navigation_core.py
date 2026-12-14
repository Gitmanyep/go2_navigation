"""Behavioral checks for interfaces, 2.5D terrain and fail-closed navigation."""
import copy
import math
from pathlib import Path
import tempfile
import unittest
import numpy as np
from navigation.core import config,Pose,Navigator,DirectionManager,TerrainMap,astar,integrate_twist,segment_clear
from navigation.inspect_pcd import pcd_xyz


class FrameworkTests(unittest.TestCase):
    def setUp(self):
        self.cfg = config()
        self.now = 100.
        self.pose = Pose(100.,np.array([0.,0.,.3]),np.array([0.,0.,0.,1.]))

    def message(self,seq=1,stamp=100.,vector=None):
        return dict(seq=seq,stamp_sec=stamp,frame_id='body',kind='direction',
                    vector=[1,0,.3] if vector is None else vector,confidence=.9,valid=True)

    def test_left_right_coordinates(self):
        for sign in [-1,1]:
            manager = DirectionManager(self.cfg)
            self.assertTrue(manager.accept(self.message(vector=[1,sign,.2]),self.pose,100,0))
            self.assertGreater(sign*manager.goal[1],0)
            self.assertAlmostEqual(manager.goal[2],self.pose.position[2])

    def test_yaw_rotation(self):
        self.pose.quaternion = np.array([0.,0.,math.sin(math.pi/4),math.cos(math.pi/4)])
        m = DirectionManager(self.cfg)
        self.assertTrue(m.accept(self.message(),self.pose,100,0))
        self.assertAlmostEqual(m.goal[0],0,places=6);self.assertGreater(m.goal[1],1.9)

    def test_replay_direction_invalidates_previous_goal(self):
        m = DirectionManager(self.cfg)
        self.assertTrue(m.accept(self.message(),self.pose,100,0))
        self.assertFalse(m.accept(self.message(),self.pose,100,0))
        self.assertIsNone(m.goal)

    def test_invalid_directions(self):
        edits = [dict(vector=[0,0,0]),dict(vector=[0,0,1]),dict(vector=[float('nan'),0,1]),
                 dict(vector=[1,2]),dict(stamp_sec=99.),dict(stamp_sec=101.),
                 dict(confidence=.1),dict(confidence=float('nan')),dict(valid=False),
                 dict(seq=True),dict(seq=-1),dict(frame_id='map'),dict(frame_id='mic_array')]
        for edit in edits:
            with self.subTest(edit=edit):
                m = DirectionManager(self.cfg);msg = self.message();msg.update(edit)
                self.assertFalse(m.accept(msg,self.pose,100,0));self.assertIsNone(m.goal)

    def test_mic_rotation_validation(self):
        for r in [np.zeros((3,3)),np.diag([1,1,-1]),np.full((3,3),np.nan)]:
            with self.assertRaises(ValueError):DirectionManager(self.cfg,r)
        m = DirectionManager(self.cfg,np.eye(3));msg = self.message();msg['frame_id']='mic_array'
        self.assertTrue(m.accept(msg,self.pose,100,0))

    def test_clock_rollback_does_not_extend_direction(self):
        m = DirectionManager(self.cfg)
        self.assertTrue(m.accept(self.message(),self.pose,100,0))
        self.assertFalse(m.valid(99.98,.51))

    def test_source_age_consumes_direction_lease(self):
        self.pose.stamp = 99.6
        m = DirectionManager(self.cfg)
        self.assertTrue(m.accept(self.message(stamp=99.6),self.pose,100,0))
        self.assertTrue(m.valid(100.05,.05));self.assertFalse(m.valid(100.15,.15))

    def test_jitter_holds_anchored_goal(self):
        m = DirectionManager(self.cfg)
        for i in range(50):
            t = 100+i*.05;self.pose.stamp=t
            a = math.radians(8 if i%2 else -8)
            self.assertTrue(m.accept(self.message(i+1,t,[math.cos(a),math.sin(a),.2]),self.pose,t,i*.05))
        self.assertEqual(m.updates,1)

    def test_astar_cannot_cut_diagonal(self):
        blocked=np.array([[False,True],[True,False]])
        zero=np.zeros((2,2));t=dict(blocked=blocked,gx=zero,gy=zero,slope=zero,clearance=zero+1)
        self.assertEqual(astar(t,(0,0),(1,1),self.cfg),[])

    def test_astar_rejects_cross_slope(self):
        zero=np.zeros((8,8));t=dict(blocked=zero.astype(bool),gx=zero,gy=zero+math.tan(math.radians(13)),slope=zero+13,clearance=zero+2)
        t['blocked'][:]=True;t['blocked'][3,:]=False
        self.assertEqual(astar(t,(0,3),(7,3),self.cfg),[])

    def test_no_sensors_zero(self):
        self.assertEqual(Navigator(self.cfg).step(100,0)['candidate'],[0.,0.])

    def test_turn_integrator(self):
        xy,a=integrate_twist([0,0],0,1,1,math.pi/2)
        np.testing.assert_allclose(xy,[1,1],atol=1e-7);self.assertAlmostEqual(a,math.pi/2)

    def test_ascii_and_binary_pcd(self):
        with tempfile.TemporaryDirectory() as d:
            for mode in ['ascii','binary']:
                p=Path(d)/'map.pcd';header=f'FIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nWIDTH 2\nHEIGHT 1\nPOINTS 2\nDATA {mode}\n'.encode()
                values=np.array([[1,2,3],[4,5,6]],dtype='<f4')
                p.write_bytes(header+(b'1 2 3\n4 5 6\n' if mode=='ascii' else values.tobytes()))
                np.testing.assert_allclose(pcd_xyz(p),values)

    def test_lookahead_checks_tiny_corner_intervals(self):
        m=TerrainMap(self.cfg,[0,0]);blocked=np.zeros((m.n,m.n),bool)
        a=m.origin+np.array([10.9,10.9])*m.res
        b=m.origin+np.array([12.1,12.09])*m.res
        blocked[10,11]=True
        self.assertFalse(segment_clear(a,b,m,blocked))


if __name__=='__main__':
    unittest.main(verbosity=2)
