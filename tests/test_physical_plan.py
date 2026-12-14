import unittest
import numpy as np
from perception.physical_plan import keypad_direction, plan


class PlanTests(unittest.TestCase):
    def test_keypad_uses_map_yaw_and_monotonic_expiry(self):
        snap = dict(valid=True,body_pose=dict(quaternion=[0,0,2**-.5,2**-.5]))
        sample = ([1,0,0],100.,100.5,20.5)
        direction = keypad_direction(snap,sample,100.1,20.1)
        np.testing.assert_allclose(direction[0],[0,1],atol=1e-8)
        self.assertIsNone(keypad_direction(snap,sample,100.1,20.5))
        self.assertIsNone(keypad_direction(snap,sample,100.5,20.1))

    def test_front_detour_and_expiry(self):
        y,x=np.indices((61,61))
        ground=np.column_stack([x.ravel()*.1-3,y.ravel()*.1-3,np.zeros(x.size)])
        snap=dict(valid=True,support_valid=True,body_pose=dict(position=[0,0,.3],quaternion=[0,0,0,1]),
                  resolution=.1,origin=np.array([-3.05,-3.05]),traversability=np.zeros(x.shape),
                  elevation_points=ground,obstacle_points=np.array([[1.,0.,.4]]))
        cfg=dict(goal_distance_m=2.,footprint_radius_m=.35,planner_budget_s=.5,max_speed_mps=.1,max_yaw_rate_rps=.3)
        direction=(np.array([1.,0.]),100.,100.5)
        route=plan(snap,direction,cfg,100.1)
        self.assertEqual(route['reason'],'path_preview')
        path=np.asarray(route['path'])
        self.assertGreater(np.min(np.linalg.norm(path[:,:2]-[1.,0.],axis=1)),.35)
        for stamp in (99.,101.):
            self.assertEqual(plan(snap,direction,cfg,stamp)['path'],[])
        snap['valid']=False
        self.assertEqual(plan(snap,direction,cfg,100.1)['candidate'],[0.,0.])
        snap['valid']=True
        snap['traversability'][:,40]=-1
        self.assertEqual(plan(snap,direction,cfg,100.1)['path'],[])
        snap['traversability'][30,30]=-1
        blocked=plan(snap,direction,cfg,100.1)
        self.assertEqual(blocked['reason'],'start_ground_unobserved')
        self.assertEqual(blocked['candidate'],[0.,0.])
