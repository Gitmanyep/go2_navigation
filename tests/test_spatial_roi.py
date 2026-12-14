"""Sector/near-ring boundaries, voxel selection and frame validation."""
import math
from pathlib import Path
import sys
import unittest
import numpy as np
from scipy.spatial.transform import Rotation
ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))
from perception.spatial_roi import SpatialROI
from navigation.core import Pose


def config(frame='body'):
    return dict(frame=frame, front_angle_deg=130., front_range_m=3., near_radius_m=1.5,
                fine_voxel_m=.04, near_voxel_m=.12)


def pose(yaw=0., position=(0., 0., 0.), pitch=0.):
    return Pose(100., np.asarray(position, float),
                Rotation.from_euler('ZY', [yaw, pitch]).as_quat(), 'odom')


def polar(degrees, radius=2., z=0.):
    a=np.radians(degrees)
    return np.column_stack([radius*np.cos(a), radius*np.sin(a), np.full(len(a), z)])


class SpatialROITests(unittest.TestCase):
    def setUp(self):
        self.roi=SpatialROI(config())

    def test_130_degree_boundary_and_rear_near_ring(self):
        points=np.r_[polar([-66.,-65.,0.,65.,66.]),polar([90.,180.,-90.],1.5),
                     polar([180.],1.5001),polar([0.],3.0001)]
        selected,report=self.roi.select(points,pose(),downsample=False)
        np.testing.assert_allclose(selected,points[[1,2,3,5,6,7]])
        self.assertEqual(report['fine_points'],3);self.assertEqual(report['near_points'],3)
        self.assertFalse(report['cropped_regions_are_free'])
        self.assertEqual(report['frame'], 'body')

    def test_extended_front_uses_coarse_voxels_and_keeps_rear_limit(self):
        roi=SpatialROI(dict(config(), front_range_m=6., fine_range_m=3.))
        points=np.array([[4.,0.,0.],[4.01,0.,0.],[5.99,0.,0.],[6.01,0.,0.],[-2.,0.,0.]])
        selected,report=roi.select(points,pose())
        np.testing.assert_array_equal(selected,points[[0,2]])
        self.assertEqual(report['fine_points'],0)

    def test_world_heading_and_origin_follow_translation_and_rotation(self):
        local=np.r_[polar([0.,60.,80.,180.]),polar([180.],1.)]
        p=pose(math.pi/2,position=(5.,-2.,.4))
        world=local@p.rotation.T+p.position
        selected,_=self.roi.select(world,p,downsample=False)
        np.testing.assert_allclose(selected,world[[0,1,4]])

    def test_sector_is_horizontal_on_a_slope_and_preserves_overhead_returns(self):
        points=np.array([[2.,0.,-2.],[2.,0.,3.],[-1.,0.,-1.],[-1.,0.,2.],[0.,2.,.5]])
        selected,_=self.roi.select(points,pose(pitch=.4),downsample=False)
        np.testing.assert_allclose(selected,points[:4])

    def test_vertical_reference_heading_fails_instead_of_guessing(self):
        with self.assertRaisesRegex(ValueError,'heading'):
            self.roi.select([[0.,0.,0.]],pose(pitch=math.pi/2))

    def test_near_voxels_keep_original_3d_returns_without_filling_space(self):
        points=np.array([[-1.01,.01,.01],[-1.02,.02,.02],[-1.01,.01,.3],
                         [2.01,.01,.01],[2.06,.01,.01]])
        selected,report=self.roi.select(points,pose())
        self.assertEqual(report['near_points'],2);self.assertEqual(report['fine_points'],2)
        np.testing.assert_allclose(selected,points[[0,2,3,4]])
        self.assertTrue(all(any(np.array_equal(p,q) for q in points) for p in selected))

    def test_empty_and_disabled_selection_do_not_invent_returns(self):
        selected,report=self.roi.select([],pose())
        self.assertEqual(selected.shape,(0,3));self.assertEqual(report['output_points'],0)
        points=polar([0.,180.],20.)
        result,_=SpatialROI().select(points,pose())
        np.testing.assert_array_equal(points,result)

    def test_fast_voxels_preserve_the_same_original_representative_per_cell(self):
        rng=np.random.default_rng(130)
        points=np.r_[rng.uniform(-3.,3.,(2000,3)),np.repeat([[1.01,.01,.01]],20,axis=0)]
        indexes=rng.permutation(len(points))
        for voxel in (.04,.12):
            _,expected=np.unique(np.floor(points[indexes]/voxel).astype(np.int64),axis=0,return_index=True)
            actual=SpatialROI.representatives(points,indexes,voxel)
            np.testing.assert_array_equal(np.sort(actual),np.sort(indexes[expected]))

    def test_large_voxel_key_span_falls_back_without_integer_overflow(self):
        points=np.array([[-1e6,-1e6,-1e6],[1e6,1e6,1e6],[0.,0.,0.],[1e6,1e6,1e6]])
        indexes=np.arange(len(points))
        with np.errstate(over='raise',invalid='raise'):
            result=SpatialROI.representatives(points,indexes,.005)
        np.testing.assert_array_equal(np.sort(result),[0,1,2])

    def test_invalid_schema_values_and_coordinate_scope_are_rejected(self):
        for value in ([],False,'130'):
            with self.assertRaises(ValueError):SpatialROI(value)
        for key,value in [('front_angle_deg',0.),('front_angle_deg',361.),('front_angle_deg',True),
                          ('front_range_m',1.),('near_radius_m',float('nan')),
                          ('near_voxel_m',.5),('fine_voxel_m',.2),('frame','world')]:
            bad=config();bad[key]=value
            with self.assertRaises(ValueError):SpatialROI(bad)
        bad=config();bad['typo']=1
        with self.assertRaises(ValueError):SpatialROI(bad)
        with self.assertRaisesRegex(ValueError,'frame'):
            SpatialROI(config('pointlio_reference'))

    def test_invalid_coordinates_cannot_be_voxelized(self):
        for points in ([[float('nan'),0.,0.]], [[1e30,0.,0.]]):
            with self.assertRaises(ValueError):self.roi.select(points,pose())
