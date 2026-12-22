import json
import math
from pathlib import Path
import unittest
import numpy as np
from native.obstacle_plan import (ObstaclePreview, astar, route_diagnostics, start_zone_contains,
                                  reachable_direction_goal, _departure_eligible)
from native.footprint_sweep import _overlap, initial_body_overlap, sweep_schedule
from native.local_ground import _gradient, _huber_weights, _isolated_join, _rejection_metrics
ROOT=Path(__file__).resolve().parents[1]


class DeparturePolicyTests(unittest.TestCase):
    """Scalar rules and configuration only. No generated maps or clouds."""
    def test_ab_review_only_while_declared(self):
        # 20261221_215643, mono 1750.309: the same cell observed at
        # 1746.171 was now awaiting_ground_observation with zero votes.
        settings=json.loads((ROOT/'config/native_obstacle_plan.json').read_text())
        e=ObstaclePreview(settings,remote_start=True)
        centre=np.array([4.916236877441406, .9515847563743591])
        cell=(51,9)
        self.assertTrue(start_zone_contains(5.15-centre[0],.95-centre[1],
                                           settings['grid_resolution_m'],e.start_zone_radius))
        e.ground_fit['state']='connected'
        e.ground.add(cell)
        e.scan.unverified.add(cell)
        self.assertIsNone(e._start_review_cells())
        e.zone_press=1750.112041016
        e.start_zone_centre=centre
        self.assertEqual(e._start_review_cells(),{cell})
        self.assertIn(cell,e.scan.unverified)
        self.assertNotIn(cell,e.scan.support)
        e.remote_start_zone(None)
        self.assertIsNone(e._start_review_cells())
        self.assertIn(cell,e.scan.unverified)

    def test_remote_start_uses_pre_press_position_once(self):
        # Pure rotation centres and unknown cell recorded on 20261215_182455.
        s=json.loads((ROOT/'config/native_obstacle_plan.json').read_text())
        engine=ObstaclePreview(s, remote_start=True)
        old=np.array([-.16630521416664124,3.1940274238586426])
        a=np.array([-.24047137796878815,2.886387348175049])
        b=np.array([-.24039170145988464,2.8864357471466064])
        engine.set_floor(.002000093460083008,'odom',old)
        self.assertIsNone(engine.start_zone_centre)
        # Two accepted pose records straddling the button timestamp.
        engine.pose_history.extend([(1.,1.3,a),(1.2,1.5,b)])
        engine.pose={'position':b}
        engine.remote_start_zone(1.1)
        np.testing.assert_array_equal(engine.start_zone_centre,a)
        self.assertFalse(start_zone_contains(-.35-old[0],2.45-old[1],.1,.8))
        self.assertTrue(start_zone_contains(-.35-a[0],2.45-a[1],.1,.8))
        engine.pose_history.popleft()
        engine.remote_start_zone(1.1)
        np.testing.assert_array_equal(engine.start_zone_centre,a)
        engine.remote_start_zone(None)
        self.assertIsNone(engine.start_zone_centre)
        engine.remote_start_zone(1.25)
        np.testing.assert_array_equal(engine.start_zone_centre,b)
        engine.remote_start_zone(1.6)
        self.assertIsNone(engine.start_zone_centre)
        self.assertEqual(engine.zone_error,'fresh_odometry_required_for_start_zone')
        engine.remote_start_zone(1.7)
        engine.set_floor(.002000093460083008,'odom',old)
        self.assertEqual(engine.zone_error,'floor_changed_reconfirm_start')

    def test_preview_packet_cannot_authorize(self):
        from control.plan_link import plan_packet
        snap = dict(preview_start_xy=[2.3937,1.7680], valid=True,
                    reason='obstacle_only_path_preview')
        packet = plan_packet(None, snap, 1267.57, None)
        self.assertEqual(packet['reason'], 'preview_waiting_for_ab')
        self.assertNotIn('twist', packet)

    def test_pursuit_geometry_and_limits(self):
        from native.pure_pursuit import pursuit_geometry
        # Scalar geometry only. No generated terrain or trajectory execution.
        for x,y in ((.7,0.), (.4,.4), (.2,-.5), (.01,.05)):
            angle,k,v = pursuit_geometry(x,y,.5,.8,.8)
            self.assertAlmostEqual(angle,math.atan2(y,x))
            self.assertAlmostEqual(k, 2*y/(x*x+y*y))
            self.assertGreater(v,0.)
            self.assertLessEqual(v,.5)
            self.assertLessEqual(abs(v*k),.8+1e-12)
            self.assertLessEqual(v*.8,math.hypot(x,y)+1e-12)
        for x,y in ((0.,0.),(-.5,.1),(0.,.5)):
            self.assertEqual(pursuit_geometry(x,y,.5,.8,.8)[2],0.)

    def test_pursuit_from_recorded_arc_sample(self):
        # Scalar consistency check using the two logged centres, not a map.
        # obstacle_only_20261219_193703, plan_timing mono 1269.055875397
        from native.pure_pursuit import _rank_arcs
        v,w=.45366651400876457,-.6942400645975212
        a=np.array([2.458336114883423,1.7862545251846313])
        b=np.array([2.7810593828301786,1.7217454788260245])
        yaw=-.4518441579194947-w*.7333333333333334
        cfg=json.loads((ROOT/'config/native_obstacle_plan.json').read_text())
        info,arcs=_rank_arcs(cfg,[a,b],a,yaw,np.array([[3.05,1.35]]))
        self.assertAlmostEqual(info['curvature'],w/v)
        np.testing.assert_allclose(info['target_xy'],b)
        self.assertGreater(len(arcs),6)
        self.assertGreaterEqual(len({round(v,4) for _,v,w in arcs}),4)
        self.assertTrue(all(0 < speed <= .5 and abs(rate)<=.8 for _,speed,rate in arcs))
        json.dumps([info,arcs],allow_nan=False)

    def test_ranked_check_preserves_verified_twist(self):
        from native.pure_pursuit import _check_ranked
        # Exercise the result selector only, with no map, ROS or robot.
        options=[('pursuit',.45,.5),('right',.36,.04)]
        def check(v,w,error):
            hit = dict(kind='obstacle',sample_s=.73) if v==.45 else None
            return dict(state='blocked' if hit else 'clear',first_block=hit,
                        requested_candidate=[v,w]), (v,w)
        result,visual,info=_check_ranked(options,dict(bearing_rad=.4),check,math.inf)
        self.assertEqual(info['selected'],'right')
        self.assertEqual(result['requested_candidate'],[.36,.04])
        self.assertEqual(visual,(.36,.04))
        self.assertEqual(info['attempts'][0]['block'],'obstacle')
        json.dumps(info,allow_nan=False)

    def test_ranked_check_fail_closed(self):
        from native.pure_pursuit import _check_ranked
        options=[('pursuit',.45,.5),('slow',.18,.2)]
        for stamp,deadline,count in ((0.,math.inf,1),(.73,math.inf,2),(.73,0.,1)):
            def blocked(v,w,error):
                return dict(state='blocked',first_block=dict(kind='unknown',sample_s=stamp),
                            requested_candidate=[v,w]), None
            result,_,info=_check_ranked(options,dict(bearing_rad=.4),blocked,deadline)
            self.assertEqual(result['state'],'blocked')
            self.assertIsNone(info['selected'])
            self.assertEqual(len(info['attempts']),count)
        def wrong(v,w,error):
            return dict(state='clear',first_block=None,requested_candidate=[v,-w]), None
        result,_,info=_check_ranked(options,dict(bearing_rad=.4),wrong,math.inf)
        self.assertEqual(result['state'],'invalid_check')
        self.assertIsNone(info['selected'])

    def test_route_clearance_scalar_limits(self):
        from native.obstacle_plan import route_hazard_kernel
        s=json.loads((ROOT/'config/native_obstacle_plan.json').read_text())
        # Along an axis: .18 half-width + .05 margin + .10 cell and voxel.
        for dx,dy in ((.32,0.),(0.,-.32)):
            self.assertTrue(route_hazard_kernel(s,dx,dy,.1))
            self.assertFalse(route_hazard_kernel(s,dx*1.1,dy*1.1,.1))
            self.assertTrue(route_hazard_kernel(s,dx*1.1,dy*1.1,.2))

    def test_edt_penalty_decreases_toward_clearance_ridge(self):
        from native.obstacle_plan import _soft_penalty
        s = ObstaclePreview(json.loads((ROOT/'config/native_obstacle_plan.json').read_text())).s
        # Scalar distances only. Hold the best neighbouring distance constant.
        self.assertGreater(_soft_penalty(.10,.30,s),_soft_penalty(.20,.30,s))
        self.assertGreater(_soft_penalty(.20,.30,s),_soft_penalty(.30,.30,s))
        self.assertGreater(_soft_penalty(.20,.30,s),_soft_penalty(.20,.20,s))
        self.assertEqual(_soft_penalty(.60,.80,s),0.)
        self.assertEqual(_soft_penalty(.10,.30,dict(s,edt_clearance_weight=0.,
                                                      edt_center_weight=0.)),0.)

    def test_short_route_preference_and_saturation(self):
        from native.obstacle_plan import _soft_penalty, _direction_cost
        s = ObstaclePreview(json.loads((ROOT/'config/native_obstacle_plan.json').read_text())).s
        self.assertEqual(_soft_penalty(.30,.55,s),0.)
        weight = s['route_direction_weight']
        self.assertEqual(_direction_cost(0.,weight),0.)
        self.assertEqual(_direction_cost(.5,weight),_direction_cost(-1.,weight))
        self.assertGreater(_direction_cost(.4,weight),_direction_cost(.1,weight))
        worst = _soft_penalty(0.,.30,s) + _direction_cost(1.,weight)
        self.assertLessEqual(worst,.16)
        self.assertLess(3.*(1.+worst),3.5)

    def test_local_goal_edt_preference_is_bounded(self):
        from native.obstacle_plan import _goal_score
        self.assertGreater(_goal_score(3.,.1,.1), _goal_score(3.,.1,.8))
        self.assertGreater(_goal_score(3.,.1,2.), _goal_score(2.75,.1,0.))
        self.assertAlmostEqual(_goal_score(3.,.1,0.),2.9)

    def test_edt_settings_reject_invalid_costs(self):
        s=json.loads((ROOT/'config/native_obstacle_plan.json').read_text())
        for key in ('edt_center_radius_m','edt_soft_range_m','edt_clearance_weight','edt_center_weight'):
            for bad in (-.1,True,float('inf'),float('nan')):
                with self.assertRaisesRegex(ValueError,key):
                    ObstaclePreview(dict(s,**{key:bad}))
        for key in ('edt_center_radius_m','edt_soft_range_m'):
            with self.assertRaisesRegex(ValueError,key):
                ObstaclePreview(dict(s,**{key:0.}))

    def test_start_zone_bounds_and_disable(self):
        s=json.loads((ROOT/'config/native_obstacle_plan.json').read_text())
        self.assertEqual(ObstaclePreview(s).start_zone_radius, .8)
        self.assertEqual(ObstaclePreview(dict(s,start_assumed_safe=False)).start_zone_radius, 0.)
        self.assertIsNone(ObstaclePreview(dict(s,floor_z_m=0.)).start_zone_centre)
        for bad in (-.1,True,.81,float('nan'),float('inf')):
            with self.assertRaisesRegex(ValueError,'start_zone_radius_m'):
                ObstaclePreview(dict(s,start_zone_radius_m=bad))

    def test_whole_cell_required_and_previous_block_inside(self):
        # Onboard 20261215_132754, selected robot centre and first blocked cell.
        x,y=.19071269035339355,-1.6281732320785522
        self.assertTrue(start_zone_contains(.05-x,-1.85-y,.1,.8))
        self.assertFalse(start_zone_contains(.75,0.,.1,.8))
        self.assertFalse(start_zone_contains(-.55,-.55,.1,.8))
        self.assertFalse(start_zone_contains(0.,0.,.1,0.))

    def test_only_declared_interior_clearance_is_eligible(self):
        self.assertTrue(_departure_eligible(50, True, True, 2., .7))
        for value in (-1, 0, 100):
            self.assertFalse(_departure_eligible(value, True, True, 2., .7))
        self.assertFalse(_departure_eligible(50, False, True, 2., .7))
        self.assertFalse(_departure_eligible(50, True, False, 2., .7))
        self.assertFalse(_departure_eligible(50, True, True, .7, .7))

    def test_start_declaration_requires_boolean(self):
        settings=json.loads((ROOT/'config/native_obstacle_plan.json').read_text())
        self.assertIs(ObstaclePreview(settings).s['start_assumed_safe'], True)
        ObstaclePreview(dict(settings,start_assumed_safe=False))
        for value in ('false',1,None):
            with self.assertRaisesRegex(ValueError,'start_assumed_safe'):
                ObstaclePreview(dict(settings,start_assumed_safe=value))


class GroundParameterTests(unittest.TestCase):
    """Algebra and input validation only, without constructing a map."""
    def setUp(self):
        self.s=json.loads((ROOT/'config/native_obstacle_plan.json').read_text())

    def test_multiscale_profile_and_limits(self):
        self.assertTrue(ObstaclePreview(self.s).s['ground_multiscale'])
        self.assertFalse(ObstaclePreview(dict(self.s,ground_multiscale=False)).s['ground_multiscale'])
        for key, invalid in [('ground_multiscale',[1,'true']),
                             ('ground_huber_delta_m',[True,0.,-.05,.051,float('nan')]),
                             ('ground_refine_max_cells',[True,0,3.5,2049])]:
            for value in invalid:
                with self.assertRaisesRegex(ValueError,key):
                    ObstaclePreview(dict(self.s,**{key:value}))

    def test_huber_bounds_influence_for_either_sign(self):
        delta=self.s['ground_huber_delta_m']
        for residual in (0.,.025,-.05,.05,-.075,.10,-.20):
            weight=_huber_weights(residual,delta)
            self.assertGreater(weight,0.)
            self.assertLessEqual(weight,1.)
            self.assertAlmostEqual(abs(residual*weight),min(delta,abs(residual)))

    def test_isolated_edge_requires_two_verified_sides_and_no_step(self):
        # Observed opposing +/- 5 cm levels on flat ground; scalar policy only.
        jump=.1*math.tan(math.radians(30))
        for dz in (.10,-.10):
            self.assertTrue(_isolated_join(dz,0.,jump,True,False))
            self.assertFalse(_isolated_join(dz,0.,jump,False,False))
            self.assertFalse(_isolated_join(dz,0.,jump,True,True))
            self.assertFalse(_isolated_join(dz,.08,jump,True,False))
            self.assertFalse(_isolated_join(dz,float('nan'),jump,True,False))
        self.assertFalse(_isolated_join(.125,.03,jump,True,False))

    def test_auto_floor_is_only_for_unset_local_ground(self):
        self.assertEqual(ObstaclePreview(self.s).floor_source,'searching')
        self.assertEqual(ObstaclePreview(dict(self.s,floor_z_m=0.)).floor_source,'preset')
        for config in (dict(self.s,ground_model='fixed'),dict(self.s,auto_floor=False)):
            self.assertEqual(ObstaclePreview(config).floor_source,'manual_required')
        with self.assertRaisesRegex(ValueError,'auto_floor'):
            ObstaclePreview(dict(self.s,auto_floor='false'))

    def test_floor_confirmation_requires_consistent_estimates(self):
        # Pure confirmation arithmetic on anchor coordinates, no voxel input.
        engine=ObstaclePreview(self.s)
        xy=[-.35199666023254395,5.304425239562988]
        for z in (-.05,0.):
            self.assertIsNone(engine._confirm_floor(np.r_[xy,z]))
        self.assertIsNone(engine._confirm_floor(np.r_[xy,.05]))
        self.assertEqual(len(engine.floor_samples),1)
        self.assertIsNone(engine._confirm_floor(None))
        self.assertFalse(engine.floor_samples)
        engine._confirm_floor(np.r_[xy,.05])
        engine._confirm_floor(np.r_[xy,0.])
        anchor=engine._confirm_floor(np.r_[xy,0.])
        self.assertEqual(anchor[2],0.)
        self.assertIsNone(engine.start_zone_centre)

    def test_manual_floor_cancels_pending_confirmation(self):
        engine=ObstaclePreview(self.s, remote_start=True)
        engine._confirm_floor(np.array([-.35,5.30,.002]))
        engine._confirm_floor(np.array([-.05,3.15,.002]))
        self.assertEqual(len(engine.floor_samples),1)
        engine.set_floor(.002,'odom',[-.05,3.15],mono=2927.286772065)
        self.assertFalse(engine.floor_samples)
        self.assertEqual(engine.floor_source,'manual')
        self.assertIsNone(engine.start_zone_centre)
        self.assertFalse(engine.voxel_clock.valid(engine.reset_mono))

    def test_auto_floor_never_declares_a_safe_zone(self):
        for live in (False,True):
            engine=ObstaclePreview(self.s, remote_start=live)
            engine.set_floor(.002,'odom',[-.05,3.15],mono=2927.286772065,automatic=True)
            self.assertEqual(engine.floor_source,'auto')
            self.assertIsNone(engine.start_zone_centre)
            self.assertFalse(engine.voxel_clock.valid(engine.reset_mono))

    def test_early_remote_request_cannot_carry_over_floor_initialization(self):
        engine=ObstaclePreview(self.s,remote_start=True)
        engine.remote_start_zone(3083.296767805)
        self.assertEqual(engine.zone_error,'auto_floor_not_ready')
        engine.set_floor(.002,'odom',[-.05,3.15],automatic=True)
        engine.remote_start_zone(3083.296767805)
        self.assertEqual(engine.zone_error,'floor_changed_reconfirm_start')
        self.assertIsNone(engine.start_zone_centre)

    def test_ground_profile(self):
        self.assertEqual(ObstaclePreview(self.s).s['ground_model'],'local')
        ObstaclePreview(dict(self.s,ground_model='fixed'))
        for value in (0,-1,True,46,float('nan'),float('inf')):
            with self.assertRaisesRegex(ValueError,'ground_fit_max_slope_deg'):
                ObstaclePreview(dict(self.s,ground_fit_max_slope_deg=value))
        with self.assertRaisesRegex(ValueError,'ground_model'):
            ObstaclePreview(dict(self.s,ground_model='invalid'))

    def test_gradient_sign_and_rank(self):
        # Normal equations with nonzero cross covariance, in both directions.
        for a,b in ((.03,-.02),(-.03,.02),(0.,0.)):
            gx,gy,valid=_gradient(8,2.,3.,.5,2*a+.5*b,.5*a+3*b)
            self.assertTrue(valid)
            self.assertAlmostEqual(gx,a)
            self.assertAlmostEqual(gy,b)
        self.assertFalse(_gradient(5,1.,1.,0.,0.,0.)[2])
        self.assertFalse(_gradient(10,1.,1.,1.,0.,0.)[2])

    def test_fit_geometry_trace_preserves_strict_spread_check(self):
        geometry=[]
        args=(6,.2,.2,0.,0.,0.)
        original=_gradient(*args)
        traced=_gradient(*args,geometry=geometry)
        self.assertEqual(original,traced)
        self.assertFalse(traced[2])
        count,det,limit=geometry[0]
        self.assertEqual(count,6)
        self.assertEqual(det,limit)

    def test_rejection_metrics_keep_all_failures(self):
        # Numeric fit results from the archived 161607 first frame.
        stages=[(23,24.89488,1.02004),(23,25.47156,1.03232),
                (23,25.54593,1.034),(5,.48,.152)]
        audit=dict(geometry=[([n],[det],[limit]) for n,det,limit in stages],
                   failures=dict(core_inliers=[True],slope=[False],
                                 centre_residual=[True],scale_conflict=[True]),
                   eligible=[23],inliers=[20],slope=[.010283263869980921],res=.1,
                   gradient=math.tan(math.radians(30)),centre_error=[.051932136],
                   residual_limit=.050001,gap=[.081932136],gap_limit=.039433757)
        detail=json.loads(json.dumps(_rejection_metrics(audit,0),allow_nan=False))
        self.assertEqual(detail['reasons'],['core_inliers','centre_residual','scale_conflict'])
        self.assertEqual(detail['geometry_failures']['core_5x5']['cells'],5)
        self.assertTrue(detail['plane_valid'])
        self.assertAlmostEqual(detail['inlier_ratio'],20/23)
        self.assertAlmostEqual(detail['slope_deg'],5.871239,places=5)
        self.assertEqual(detail['max_slope_deg'],30)
        audit.update(eligible=[0],inliers=[0],gap=[float('nan')])
        unavailable=_rejection_metrics(audit,0)
        self.assertIsNone(unavailable['inlier_ratio'])
        self.assertIsNone(unavailable['scale_gap_m'])
        json.dumps(unavailable,allow_nan=False)

    def test_anchor_requires_valid_coordinates(self):
        engine=ObstaclePreview(self.s)
        with self.assertRaises(ValueError):
            engine.set_floor(float('nan'),'odom')
        with self.assertRaises(ValueError):
            engine.set_floor(0.,'odom',[float('inf'),0.])
        self.assertIsNone(engine.ground_anchor)


class SweepParameterTests(unittest.TestCase):
    """Configuration and analytic bounds only. No point clouds or maps."""
    def setUp(self):
        self.s=json.loads((ROOT/'config/native_obstacle_plan.json').read_text())
        self.radius=math.hypot(self.s['robot_length_m'],self.s['robot_width_m'])/2

    def test_rectangle_requires_bounded_positive_horizon(self):
        self.assertEqual(self.s['footprint_shape'],'rectangle')
        ObstaclePreview(self.s)
        for bad in (0, -1, True, float('nan'), float('inf'), 6):
            with self.assertRaisesRegex(ValueError,'sweep_horizon_s'):
                ObstaclePreview(dict(self.s,sweep_horizon_s=bad))

    def test_initial_body_includes_recorded_edge_contact(self):
        # Onboard first_block at source_stamp 1797306890.7031176, t=0.
        dx = .95 - 1.1454263925552368
        dy = -1.95 - (-1.8165347576141357)
        yaw = -1.0224036862424417
        lateral = dy*math.cos(yaw) - dx*math.sin(yaw)
        self.assertGreater(abs(lateral), self.s['robot_width_m']/2)
        self.assertTrue(initial_body_overlap(self.s, dx, dy, yaw))

    def test_initial_body_excludes_motion_padding(self):
        edge = (self.s['robot_width_m'] + self.s['grid_resolution_m'])/2
        self.assertTrue(initial_body_overlap(self.s, 0., edge, 0.))
        self.assertFalse(initial_body_overlap(self.s, 0., np.nextafter(edge, math.inf), 0.))

    def test_full_rotation_and_corner_motion_bounds(self):
        cfg=self.s
        v,w=cfg['candidate_max_speed_mps'],cfg['candidate_max_yaw_rps']
        for speed,rate in ((0,w),(0,-w),(v,w),(v,-w),(v,0)):
            angle=math.copysign(math.pi,rate)
            duration,n,pad=sweep_schedule(speed,rate,angle,cfg['sweep_horizon_s'],
                                          self.radius,cfg['grid_resolution_m'])
            if speed==0:
                self.assertAlmostEqual(rate*duration,angle)
            else:
                self.assertEqual(duration,cfg['sweep_horizon_s'])
            self.assertLessEqual(abs(rate)*duration/n,math.radians(5)+1e-12)
            self.assertAlmostEqual(2*pad*n,(speed+self.radius*abs(rate))*duration)
            self.assertLessEqual(pad,cfg['grid_resolution_m']/4+1e-12)
            self.assertLessEqual(n,256)

    def test_rotated_rectangle_extrema(self):
        # Analytic cross-section: the corner is farther from the centre
        # than either face. Use zero cell width to isolate this identity.
        a,b=self.s['robot_length_m']/2,self.s['robot_width_m']/2
        c,s=a/self.radius,b/self.radius
        r=self.radius-1e-9
        self.assertFalse(_overlap(r,0.,1.,0.,a,b,0.,0.))
        self.assertFalse(_overlap(r,0.,0.,1.,a,b,0.,0.))
        self.assertTrue(_overlap(r,0.,c,s,a,b,0.,0.))
        self.assertTrue(_overlap(r,0.,c,-s,a,b,0.,0.))
        self.assertFalse(_overlap(self.radius+1e-9,0.,c,s,a,b,0.,0.))
        self.assertTrue(_overlap(a+.01,0.,1.,0.,a,b,0.,.01))


class ObstacleOnlyTests(unittest.TestCase):
    def setUp(self):
        self.s=json.loads((ROOT/'config/native_obstacle_plan.json').read_text())
        self.s['floor_z_m']=0.
        self.s.update(footprint_shape='circle',start_assumed_safe=False,use_latest_voxel_snapshot=False,reset_map_on_pose_change=False)
        self.s.update(floor_exclusion_m=.08,ground_tolerance_m=.05)
        self.s['preview_assumed_self_radius_m']=0.
        self.s['planning_budget_s']=.3
        self.e=ObstaclePreview(self.s)
    def pose(self, stamp=1000., mono=10., position=(0.,0.,.3)):
        return self.e.pose_input(stamp,position,[0.,0.,0.,1.],'odom','base_link',mono)
    def cloud(self, xyz=(), stamp=1000., mono=10., frame='odom', size=None):
        return self.e.cloud_input(stamp,np.asarray(xyz,float).reshape(-1,3),frame,mono,size)
    def ready(self, xyz=()):
        self.assertTrue(self.pose());self.assertTrue(self.cloud(xyz))
        self.e.set_goal([2.5,0.],'odom')
        return self.e.snapshot(10.)

    @staticmethod
    def floor():
        # Shared floor from the corridor test. Both snapshot modes require support.
        return [[x,y,0.] for x in np.arange(-3,3,.05) for y in np.arange(-3,3,.05)]

    def test_empty_voxels_never_supply_ground_even_in_accumulation_mode(self):
        s=self.ready()
        self.assertTrue(s['valid']);self.assertFalse(s['path'])
        self.assertEqual(s['ground_observed_cells'],0)
        self.assertTrue((s['grid']==-1).all())
        self.assertFalse(s['free_space_verified']);self.assertFalse(s['terrain_analysis_enabled'])
        self.assertFalse(s['traversability_suitable_for_control'])
        self.assertEqual(s['motion_commands_sent'],0)

    def test_box_forces_detour_with_body_clearance(self):
        box=np.array([[x,y,.4] for x in np.arange(.9,1.21,.1) for y in np.arange(-.2,.21,.1)])
        s=self.ready(self.floor()+box.tolist())
        self.assertEqual(s['reason'],'obstacle_only_path_preview')
        self.assertGreater(s['ground_obstacle_overlap_cells'],0)
        path=np.asarray(s['path'])
        self.assertGreater(np.max(abs(path[:,1])),.7)
        distances=np.linalg.norm(path[:,:2,None]-box[:,:2].T[None,:,:],axis=1)
        self.assertGreater(distances.min(),self.s['robot_radius_m']+self.s['collision_margin_m'])

    def test_floor_and_high_ceiling_are_not_projected_as_body_obstacles(self):
        floor=np.asarray(self.floor())
        roof=floor+np.array([0,0,2.])
        roof_only=self.ready(roof)
        self.assertEqual(roof_only['ground_observed_cells'],0)
        self.assertFalse(roof_only['path'])
        self.setUp()
        s=self.ready(np.r_[floor,roof])
        self.assertGreater(len(s['path']),10)
        self.assertTrue(all(abs(p[2]-(self.s['voxel_size_m']*.5+.04))<1e-8 for p in s['path']))
        self.assertEqual(self.e.ground_points,len(floor))
        self.assertEqual(self.e.out_of_envelope_points,len(roof))
        self.assertEqual(s['obstacle_cells'],0)

    def test_branch_in_envelope_blocks_direct_route(self):
        s=self.ready(self.floor()+[[1.,0.,.65]])
        self.assertGreater(max(abs(p[1]) for p in s['path']),.5)

    def test_narrow_passage_and_goal_in_box_are_rejected(self):
        walls=self.floor()+[[x,y,.4] for x in np.arange(-2.,3.,.1) for y in (-.4,.4)]
        s=self.ready(walls);self.assertEqual(s['path'],[])
        self.assertIn('start_in_collision',s['reason'])
        self.setUp();s=self.ready(self.floor()+[[2.5,0.,.4]])
        self.assertEqual(s['path'],[]);self.assertIn('goal_in_collision',s['reason'])

    def test_outside_declared_area_is_not_assumed_usable(self):
        self.ready(self.floor());self.e.set_goal([7.,0.],'odom');s=self.e.snapshot(10.)
        self.assertFalse(s['path']);self.assertTrue((s['grid']<0).any())

    def test_input_timeout_clears_path_and_candidate_and_recovers(self):
        self.ready(self.floor());s=self.e.snapshot(11.1)
        self.assertFalse(s['valid']);self.assertEqual(s['path'],[])
        self.assertEqual(s['candidate'],[0.,0.]);self.assertTrue((s['grid']==-1).all())
        self.pose(1001.2,11.2);self.cloud(self.floor(),stamp=1001.2,mono=11.2)
        self.assertTrue(self.e.snapshot(11.2)['path'])

    def test_absent_voxels_do_not_erase_obstacle_evidence(self):
        self.ready(self.floor()+[[1.,0.,.4]]);count=len(self.e.obstacles)
        self.assertGreater(count,0)
        self.pose(1000.1,10.1);self.cloud(self.floor(),stamp=1000.1,mono=10.1)
        self.assertEqual(len(self.e.obstacles),count)
        self.assertGreater(max(abs(p[1]) for p in self.e.snapshot(10.1)['path']),.5)

    def test_new_floor_reset_requires_new_cloud_before_any_route(self):
        self.ready(self.floor()+[[1.,0.,.4]])
        self.e.set_floor(0.,'odom',mono=10.05);self.e.set_goal([2.5,0.],'odom')
        self.assertFalse(self.cloud(stamp=1000.01,mono=10.01))
        self.assertFalse(self.e.snapshot(10.)['valid'])
        self.assertFalse(self.e.hazard_stamps)
        self.pose(1000.1,10.1);self.cloud(self.floor(),stamp=1000.1,mono=10.1)
        self.assertTrue(self.e.snapshot(10.1)['path'])
        self.assertEqual(self.e.snapshot(10.1)['obstacle_cells'],0)

    def test_source_jump_or_pose_jump_requires_restart(self):
        self.ready();self.assertFalse(self.cloud(stamp=999.,mono=10.1))
        self.assertFalse(self.e.snapshot(10.1)['valid'])
        self.setUp();self.ready();self.assertFalse(self.pose(1000.1,10.1,(2.,0.,.3)))
        self.assertEqual(self.e.snapshot(10.1)['path'],[])

    def test_wrong_frame_invalid_points_and_skew_fail_closed(self):
        self.ready();self.assertFalse(self.cloud([[1.,0.,.4]],1000.1,10.1,'camera_init'))
        self.assertFalse(self.e.snapshot(10.1)['valid'])
        self.assertFalse(self.cloud([[float('nan'),0.,.4]],1000.1,10.1))
        self.setUp();self.ready();self.pose(1000.8,10.8)
        s=self.e.snapshot(10.8);self.assertFalse(s['valid']);self.assertEqual(s['reason'],'voxel_odometry_time_mismatch')

    def test_floor_must_be_selected_or_configured_without_terrain_estimation(self):
        self.s.update(floor_z_m=None,auto_floor=False);self.e=ObstaclePreview(self.s)
        self.pose();self.assertFalse(self.cloud([[1.,0.,.4]]))
        self.assertEqual(self.e.snapshot(10.)['reason'],'click_floor_to_declare_flat_test_area')
        self.e.set_floor(0.,'odom');self.pose(1000.1,10.1);self.cloud(self.floor()+[[1.,0.,.4]],1000.1,10.1)
        self.e.set_goal([2.5,0.],'odom')
        self.assertTrue(self.e.snapshot(10.1)['path'])

    def test_direction_transform_and_focus_clear_expiry(self):
        self.ready(self.floor());self.e.set_direction([0.,1.,0.],10.)
        s=self.e.snapshot(10.);self.assertAlmostEqual(s['desired_goal'][1],self.s['goal_distance_m'])
        self.assertEqual(s['requested_goal_evidence'],'unknown')
        self.assertEqual(s['goal_selection'],'reachable_local')
        self.assertLess(s['planned_distance_m'],self.s['goal_distance_m'])
        self.assertEqual(self.e.snapshot(10.6)['candidate'],[0.,0.])
        self.e.set_direction([0,0,0],10.2);self.assertIsNone(self.e.direction)
        with self.assertRaises(ValueError):self.e.set_direction([1,0,1],10.2)

    def test_voxel_volume_and_metadata_can_only_enlarge_retained_clearance(self):
        self.ready([[1.,0.,.4]]);a=self.e.snapshot(10.)['footprint_inflation_m']
        self.pose(1000.1,10.1);self.cloud([[1.,0.,.4]],1000.1,10.1,size=.2)
        self.assertGreater(self.e.snapshot(10.1)['footprint_inflation_m'],a)
        self.pose(1000.2,10.2);self.cloud([[1.,0.,.4]],1000.2,10.2,size=.05)
        self.assertEqual(self.e.voxel_size,.2)

    def test_obstacle_and_clearance_are_distinguished(self):
        snap=self.ready(self.floor()+[[1.,0.,.4]])
        self.assertGreater((snap['grid']==100).sum(),0)
        self.assertGreater((snap['grid']==50).sum(),0)
        self.assertTrue(snap['path'])

    def test_motion_after_floor_selection_locks_preview(self):
        self.ready();self.assertFalse(self.pose(1000.1,10.1,(.3,0,.3)))
        snap=self.e.snapshot(10.1)
        self.assertFalse(snap['valid']);self.assertEqual(snap['candidate'],[0.,0.])

    def test_first_verified_voxel_size_overrides_conservative_fallback(self):
        self.pose()
        sample=[[0.3,0.,.025]]
        self.assertTrue(self.cloud(sample,size=.05))
        self.assertEqual(self.e.voxel_size,.05)
        self.assertEqual(len(self.e.obstacles),0)
        self.assertFalse(self.e.ground)
        self.assertEqual(self.e.ground_fit['state'],'insufficient_support')
        # Only the explicit fixed-height profile accepts a solitary return.
        self.s.update(ground_model='fixed')
        self.e=ObstaclePreview(self.s)
        self.pose();self.cloud(sample,size=.05)
        self.assertEqual(len(self.e.ground),1)
        self.pose(1000.1,10.1)
        self.assertTrue(self.cloud([[1.,0.,.4]],1000.1,10.1,size=.05))
        self.assertGreater(len(self.e.obstacles),0)
        self.assertFalse(self.e.ground)

        # The same return outside a narrower ground band must be withheld.
        self.s.update(ground_tolerance_m=.01, start_assumed_safe=True, use_latest_voxel_snapshot=True)
        self.e=ObstaclePreview(self.s)
        self.pose();self.cloud(sample,size=.05)
        snap=self.e.snapshot(10.)
        self.assertEqual(snap['ground_observed_cells'],0)
        self.assertEqual(snap['low_return_cells'],1)
        self.assertEqual(snap['assumed_start_cells'],0)

    def test_assumed_self_mask_is_explicit_and_does_not_authorize_control(self):
        self.s['preview_assumed_self_radius_m']=.5
        self.s['ground_model']='fixed'
        self.e=ObstaclePreview(self.s)
        s=self.ready(self.floor()+[[.34,0.,.4],[1.1,0.,.4]])
        self.assertEqual(s['assumed_self_mask_radius_m'],.5)
        self.assertFalse(s['traversability_suitable_for_control'])
        self.assertEqual(len(self.e.obstacles),1)
        self.assertFalse(s['path'])
        self.assertEqual(s['route_diagnostic']['start_type'],'unknown')

    def test_rectangle_current_snapshot_and_manual_start(self):
        self.s['ground_model']='fixed'
        self.s.update(footprint_shape='rectangle',start_assumed_safe=True,use_latest_voxel_snapshot=True,reset_map_on_pose_change=True)
        self.e=ObstaclePreview(self.s)
        self.pose();self.cloud([[0,0,.4],[1,0,.4]])
        snap=self.e.snapshot(10.)
        start=np.floor((np.array([0,0])-snap['origin'])/snap['resolution']).astype(int)
        self.assertEqual(snap['grid'][start[1],start[0]],100)
        self.assertEqual(snap['ground_observed_cells'],0)
        self.assertFalse(snap['assumed_start'][start[1],start[0]])
        self.assertTrue(snap['start_assumed_safe']);self.assertFalse(snap['traversability_suitable_for_control'])
        self.pose(1000.1,10.1);self.cloud([[0,0,0],[1,0,0]],1000.1,10.1)
        self.assertEqual(len(self.e.obstacles),0)
        changed=self.e.snapshot(10.1)
        self.assertEqual(changed['unresolved_cells'],2)
        self.assertAlmostEqual(changed['oldest_unresolved_snapshot_gap_s'],.1)
        self.assertEqual(changed['ground_observed_cells'],2)
        self.assertTrue(changed['uncertain'][start[1],start[0]])
        self.assertEqual(changed['grid'][start[1],start[0]],-1)
        self.assertTrue(self.pose(1000.2,10.2,(.3,0,.3)))
        self.assertFalse(self.e.snapshot(10.2)['valid'])
        self.assertFalse(self.e.hazard_stamps)
        self.assertFalse(self.e.ground)

    def test_rectangle_fits_corridor_and_rotates_with_body(self):
        for rotated in (False,True):
            self.setUp()
            self.s.update(footprint_shape='rectangle',start_assumed_safe=True,use_latest_voxel_snapshot=True)
            self.e=ObstaclePreview(self.s)
            q=[0,0,2**-.5,2**-.5] if rotated else [0,0,0,1]
            self.e.pose_input(1000,[0,0,.3],q,'odom','base_link',10)
            floor=self.floor()
            walls=[[x,y,.4] for x in np.arange(-3,3,.05) for y in (-.55,.55)]
            if rotated:walls=[[y,x,z] for x,y,z in walls]
            self.e.cloud_input(1000,np.asarray(floor+walls),'odom',10,.05)
            self.e.set_goal([0,2.] if rotated else [2.,0],'odom')
            result=self.e.snapshot(10)
            self.assertTrue(result['path'],result['reason'])

    def test_failure_diagnostic_distinguishes_unknown_and_clearance(self):
        for value,name in [(-1,'allow_unknown'),(50,'allow_clearance'),(100,'obstacles_only')]:
            g=np.zeros((5,5),np.int8);g[:,2]=value
            d=route_diagnostics(g,(0,2),(4,2),np.zeros(2),.1)
            self.assertEqual(d['reachable_cells'],10)
            self.assertEqual(d['frontier_counts'][{-1:'unknown',50:'clearance',100:'obstacle'}[value]],5)
            self.assertEqual(d[name]['route_exists'],value!=100)

    def test_operator_safe_start_covers_unknown_under_body_only(self):
        self.s.update(footprint_shape='rectangle',start_assumed_safe=True,start_zone_radius_m=0.,use_latest_voxel_snapshot=True)
        self.e=ObstaclePreview(self.s);self.pose();self.cloud([])
        snap=self.e.snapshot(10.)
        yy,xx=np.indices(snap['grid'].shape);xy=snap['origin']+np.stack((xx+.5,yy+.5),axis=-1)*snap['resolution']
        half_cell=snap['resolution']/2
        body=(abs(xy[:,:,0])<=.335+half_cell)&(abs(xy[:,:,1])<=.18+half_cell)
        np.testing.assert_array_equal(snap['assumed_start'], body)
        self.assertTrue((snap['grid'][body]==0).all())
        self.assertEqual(snap['ground_observed_cells'],0)
        self.assertEqual(snap['assumed_start_cells'],int(body.sum()))
        self.e.set_goal([0.,0.],'odom')
        self.assertEqual(self.e.snapshot(10.)['reason'],'goal_ground_unobserved')
        self.assertEqual(snap['grid'][40,48],-1)

    def test_four_metre_direction_horizon_all_eight_directions(self):
        settings=json.loads((ROOT/'config/native_obstacle_plan.json').read_text())
        settings.update(floor_z_m=0.,planning_budget_s=.3)
        self.assertEqual(settings['goal_distance_m'],4.)
        self.assertEqual(settings['candidate_max_speed_mps'],.8)
        self.assertEqual(settings['candidate_max_yaw_rps'],2.)
        # Fully observed flat fixture; missing cells must not be silently filled.
        floor=np.array([[x,y,0.] for x in np.arange(-5.,5.01,.1)
                        for y in np.arange(-5.,5.01,.1)])
        for x,y in ((1,0),(1,1),(0,1),(-1,1),(-1,0),(-1,-1),(0,-1),(1,-1)):
            e=ObstaclePreview(settings)
            e.pose_input(1000,[0,0,.3],[0,0,0,1],'odom','base_link',10)
            e.cloud_input(1000,floor,'odom',10,.05)
            e.set_direction([x,y,0],10)
            snap=e.snapshot(10)
            self.assertAlmostEqual(np.linalg.norm(snap['goal']),4.)
            self.assertTrue(snap['path'],snap['reason'])
            self.assertEqual(snap['sweep']['state'],'clear')
            self.assertIsNone(snap['sweep']['first_block'])
            self.assertEqual(snap['candidate'],snap['sweep']['requested_candidate'])
            self.assertTrue(snap['sweep_visual']['outlines'])
            expired=e.snapshot(11.1)
            self.assertIsNone(expired['sweep_visual'])
            self.assertEqual(expired['candidate'],[0.,0.])
            self.assertLessEqual(abs(snap['candidate'][0]),.8)
            self.assertLessEqual(abs(snap['candidate'][1]),2.)
            self.assertEqual(snap['motion_commands_sent'],0)
            self.assertFalse(snap['traversability_suitable_for_control'])

    def test_four_metre_goal_uses_body_yaw_and_unknown_goal_blocks(self):
        self.s.update(footprint_shape='rectangle',start_assumed_safe=True,use_latest_voxel_snapshot=True)
        e=ObstaclePreview(self.s)
        e.pose_input(1000,[.2,-.3,.3],[0,0,2**-.5,2**-.5],'odom','base_link',10)
        e.cloud_input(1000,np.empty((0,3)),'odom',10,.05)
        e.set_direction([1,0,0],10)
        snap=e.snapshot(10)
        np.testing.assert_allclose(snap['desired_goal'],[.2,3.7],atol=1e-8)
        self.assertFalse(snap['path']);self.assertEqual(snap['candidate'],[0.,0.])
        self.assertIsNone(snap['goal'])
        self.assertEqual(snap['reason'],'no_reachable_forward_goal')

    def test_fallback_avoids_unknown_and_blocked_and_makes_progress(self):
        grid=np.full((21,61),-1,np.int8)
        grid[8:13,0:27]=0
        start=(2,10);origin=np.array([-.25,-1.05]);pos=np.array([0.,0.]);axis=np.array([1.,0.])
        route,goal,reason=reachable_direction_goal(grid,start,origin,.1,pos,axis,4.,.3)
        self.assertEqual(reason,'obstacle_only_path_preview')
        self.assertGreater(goal[0],20)
        self.assertTrue(all(grid[y,x]==0 for x,y in route))
        grid[:,15]=100
        route,goal,_=reachable_direction_goal(grid,start,origin,.1,pos,axis,4.,.3)
        self.assertLess(goal[0],15)
        grid[:]= -1;grid[10,2]=0
        route,goal,reason=reachable_direction_goal(grid,start,origin,.1,pos,axis,4.,.3)
        self.assertEqual(reason,'no_reachable_forward_goal');self.assertIsNone(goal)

    def test_direction_horizon_cannot_touch_inflated_map_boundary(self):
        self.s.update(goal_distance_m=4.,preview_radius_m=4.)
        with self.assertRaisesRegex(ValueError,'direction_horizon_exceeds_usable_window'):
            ObstaclePreview(self.s)

    def test_astar_does_not_cut_diagonal_corners(self):
        blocked=np.array([[False,True],[True,False]])
        route,reason=astar(blocked,(0,0),(1,1),.1)
        self.assertEqual(route,[]);self.assertEqual(reason,'no_collision_free_route')


if __name__=='__main__':unittest.main()
