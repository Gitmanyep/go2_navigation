import importlib.util
import json
from pathlib import Path
import struct
import sys
import tempfile
from types import ModuleType, SimpleNamespace as NS
import unittest
from unittest.mock import patch

import numpy as np
from native.voxel import (bitfield_points, decode_message, decompress_block,
                          height_colors, VoxelFreshness, MAX_BYTES)
from native.voxel_audit import summarize
from native.voxel_ros import cloud_message, voxel_marker
from perception.ros_messages import pointcloud_xyz


def literal_block(raw):
    """Independent LZ4 fixture producer: one terminal literal run, no matches."""
    n = len(raw) - 15
    extra = bytearray()
    while n >= 255:
        extra.append(255)
        n -= 255
    extra.append(n)
    return b'\xf0' + bytes(extra) + bytes(raw)


def fixture():
    raw = bytearray(4096)
    for address, value in [(0, 129), (15, 1), (16, 128), (2047, 1), (2048, 64)]:
        raw[address] = value
    return raw, NS(stamp=1000.125, frame_id='odom', resolution=.05,
                   origin=[-1., -2., -.2], width=[128, 128, 2],
                   src_size=len(raw), data=literal_block(raw))


class NativeVoxelTests(unittest.TestCase):
    def test_lz4_msb_xy_z_boundaries_and_origin_match_known_fixture(self):
        raw, m = fixture()
        self.assertEqual(decompress_block(m.data, m.src_size), raw)
        points, info = decode_message(m)
        grid = np.array([[0,0,0], [7,0,0], [127,0,0], [0,1,0], [127,127,0], [1,0,1]])
        np.testing.assert_allclose(points, grid*.05 + m.origin, atol=1e-14)
        self.assertEqual(info['points'], 6)
        self.assertEqual(info['source_stamp'], m.stamp)
        self.assertEqual(info['frame'], 'odom')

    def test_empty_occupancy_is_empty_not_a_fake_origin_point(self):
        points = bitfield_points(bytes(2048), [3, 4, 5], .1)
        self.assertEqual(points.shape, (0, 3))
        self.assertEqual(height_colors(points).shape, (0, 3))

    def test_all_set_bits_keep_one_point_per_occupied_cell(self):
        points = bitfield_points(b'\xff'*2048, [0,0,0], .1)
        self.assertEqual(len(points), 128*128)
        self.assertEqual(len(np.unique(points, axis=0)), len(points))

    def test_size_limits_corrupt_lz4_and_wrong_output_length(self):
        raw, m = fixture()
        for payload, size in [(b'bad', 2048), (m.data[:-4], 4096), (m.data, 2048),
                              (b'', 2048), (m.data, MAX_BYTES+2048), (m.data, 1),
                              (m.data, -1), (m.data, 0)]:
            with self.subTest(size=size, length=len(payload)), self.assertRaises(ValueError):
                decompress_block(payload, size)
        with self.assertRaises(ValueError):
            bitfield_points(b'\xff'*128000, [0,0,0], .1)

    def test_invalid_geometry_frame_and_stamp_rejected(self):
        for key, value in [('origin',[float('nan'),0,0]), ('origin',[1,2]),
                           ('resolution',0), ('resolution',float('inf')),
                           ('stamp',0), ('stamp',float('nan')), ('frame_id',''),
                           ('width',[64,128,2]), ('width',[128,128,3])]:
            _, m=fixture()
            setattr(m,key,value)
            with self.subTest(key=key,value=value), self.assertRaises(ValueError):
                decode_message(m)

    def test_large_dense_bitfield_is_rejected_before_geometry_expansion(self):
        with self.assertRaisesRegex(ValueError,'too_many_voxels'):
            bitfield_points(b'\xff'*(2048*64), [0,0,0], .05)

    def test_freshness_ignores_epoch_offset_but_expires_and_recovers(self):
        c=VoxelFreshness()
        self.assertFalse(c.valid(10))
        c.observe(10000,'odom',10)
        self.assertTrue(c.valid(10.9))
        self.assertFalse(c.valid(11.01))
        c.observe(10001.1,'odom',11.1)
        self.assertTrue(c.valid(11.1))

    def test_repeat_and_backlog_invalidate_without_resetting_anchor(self):
        c=VoxelFreshness()
        c.observe(1000,'odom',10)
        for stamp,mono in [(1000,10.1),(1000.1,11.)]:
            with self.assertRaises(ValueError):c.observe(stamp,'odom',mono)
            self.assertFalse(c.valid(mono))
        self.assertEqual(c.anchor,(1000,10))
        c.observe(1001.2,'odom',11.2)
        self.assertTrue(c.valid(11.2))

    def test_source_jump_or_frame_change_requires_restart(self):
        for stamp,frame in [(2000,'odom'),(999,'odom'),(1000.1,'map')]:
            c=VoxelFreshness()
            c.observe(1000,'odom',10)
            with self.assertRaises(ValueError):c.observe(stamp,frame,10.1)
            with self.assertRaises(ValueError):c.observe(1000.2,'odom',10.2)
            self.assertFalse(c.valid(10.2))

    def test_ros_pointcloud_and_cubes_preserve_geometry_and_clear_on_timeout(self):
        class Marker:
            CUBE_LIST,ADD,DELETE=6,0,2
            def __init__(self):
                self.pose=NS(orientation=NS(w=0.))
                self.scale=NS()
                self.color=NS()
                self.points=[]
                self.colors=[]
        modules={}
        def module(name,**attrs):
            mod=ModuleType(name)
            vars(mod).update(attrs)
            modules[name]=mod
        module('rospy',Duration=lambda seconds:seconds)
        for package in ('geometry_msgs','std_msgs','sensor_msgs','visualization_msgs'):module(package)
        module('geometry_msgs.msg',Point=lambda *p:p)
        module('std_msgs.msg',ColorRGBA=lambda *c:c)
        module('sensor_msgs.msg',PointCloud2=lambda **kw:NS(**kw),PointField=lambda **kw:NS(**kw))
        module('visualization_msgs.msg',Marker=Marker)
        _,m=fixture()
        points,_=decode_message(m)
        header=NS(stamp=m.stamp,frame_id=m.frame_id)
        with patch.dict(sys.modules,modules):
            cloud=cloud_message(points,header)
            np.testing.assert_allclose(pointcloud_xyz(cloud),points,atol=1e-6)
            self.assertIs(cloud.header,header)
            marker=voxel_marker(points,header,m.resolution)
            np.testing.assert_allclose(marker.points,points)
            self.assertEqual(len(marker.colors),len(points))
            self.assertAlmostEqual(marker.scale.x,.048)
            self.assertEqual(marker.lifetime,1.)
            self.assertEqual(voxel_marker([],header,.1,valid=False).action,Marker.DELETE)
            self.assertEqual(cloud_message([],header).width,0)

    def test_audit_does_not_claim_live_acceptance_for_empty_or_partial_logs(self):
        with tempfile.TemporaryDirectory() as folder:
            report=summarize(folder)
            self.assertFalse(report['live_transport_samples_available'])
            self.assertFalse(report['traversability_suitable_for_control'])
            _,m=fixture()
            _,info=decode_message(m)
            info.update(receive_monotonic_s=10.,processing_ms=1.)
            info2=dict(info,receive_monotonic_s=10.2,source_stamp=1000.325)
            Path(folder,'voxel_samples.jsonl').write_text(json.dumps(info)+'\n'+json.dumps(info2)+'\n{"partial":')
            report=summarize(folder)
            self.assertEqual(report['accepted_voxel_frames'],2)
            self.assertAlmostEqual(report['receive_hz'],5.)
            self.assertEqual(report['median_voxels'],6)

    @unittest.skipUnless(importlib.util.find_spec('cyclonedds'), 'DDS test dependency not installed')
    def test_dds_schema_matches_independently_packed_official_cdr_layout(self):
        from native.voxel_message import VoxelMapCompressed_
        _,m=fixture()
        body=bytearray()
        def pack(fmt,*values):
            alignment=struct.calcsize('<'+fmt[0])
            body.extend(b'\0'*((-len(body))%alignment))
            body.extend(struct.pack('<'+fmt,*values))
        pack('d',m.stamp)
        text=m.frame_id.encode()+b'\0'
        pack('I',len(text));body.extend(text)
        pack('d',m.resolution)
        pack('ddd',*m.origin)
        pack('HHH',*m.width)
        pack('Q',m.src_size)
        pack('I',len(m.data));body.extend(m.data)
        wire=b'\x00\x01\x00\x00'+bytes(body)
        decoded=VoxelMapCompressed_.deserialize(wire)
        for key in vars(m):
            if key=='data':self.assertEqual(bytes(decoded.data),m.data)
            else:self.assertEqual(getattr(decoded,key),getattr(m,key))
        self.assertEqual(decoded.serialize(use_version_2=False),wire)


if __name__=='__main__':unittest.main()
