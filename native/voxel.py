"""Decode the Go2 App's LZ4 occupancy bitfield; no ROS or robot control.

Protocol reference (not a copy of the upstream implementation):
https://github.com/legion1581/unitree_webrtc_connect/blob/master/unitree_webrtc_connect/lidar/lidar_decoder_native.py
X is MSB-first within each byte; each Z slice is 128 x 128 bits.
Coordinates follow the upstream grid * resolution + origin convention exactly.
"""
import ctypes
import ctypes.util
import math
import operator

import numpy as np

MAX_BYTES = 1024 * 1024
MAX_POINTS = 1000000
_lz4 = None


def decompress_block(payload, size):
    """Use Ubuntu's liblz4 without adding packages to the robot's Python env."""
    global _lz4
    size = operator.index(size)
    if not 0 < size <= MAX_BYTES or size % 2048:
        raise ValueError('unsupported_voxel_bitfield_size')
    if not 0 < len(payload) <= MAX_BYTES + MAX_BYTES // 255 + 32:
        raise ValueError('invalid_voxel_compressed_size')
    if _lz4 is None:
        name = ctypes.util.find_library('lz4')
        if not name:
            raise ValueError('liblz4_missing: install liblz4-1 or use uncompressed voxel_cloud')
        try:
            _lz4 = ctypes.CDLL(name)
        except OSError as exc:
            raise ValueError('liblz4_unavailable: '+str(exc)) from exc
        _lz4.LZ4_decompress_safe.argtypes = [ctypes.c_void_p, ctypes.c_void_p,
                                            ctypes.c_int, ctypes.c_int]
        _lz4.LZ4_decompress_safe.restype = ctypes.c_int
    src = ctypes.create_string_buffer(bytes(payload))
    dst = ctypes.create_string_buffer(size)
    count = _lz4.LZ4_decompress_safe(src, dst, len(payload), size)
    if count != size:
        raise ValueError('invalid_or_truncated_voxel_lz4')
    return dst.raw


def bitfield_points(raw, origin, resolution):
    origin = np.asarray(origin, dtype=float)
    if origin.shape != (3,) or not np.isfinite(origin).all() or (np.abs(origin) > 1e5).any():
        raise ValueError('invalid_voxel_origin')
    if not math.isfinite(resolution) or not .005 <= resolution <= 1.:
        raise ValueError('invalid_voxel_resolution')
    if not 0 < len(raw) <= MAX_BYTES or len(raw) % 2048:
        raise ValueError('unsupported_voxel_bitfield_size')
    values = np.frombuffer(raw, dtype=np.uint8)
    indices = np.flatnonzero(values)
    bits = np.unpackbits(values[indices]).reshape(-1, 8)
    count = int(bits.sum())
    if count > MAX_POINTS:
        raise ValueError('too_many_voxels')
    row, bit = np.nonzero(bits)
    address = indices[row]
    grid = np.column_stack(((address % 16) * 8 + bit,
                            (address % 2048) // 16, address // 2048))
    return grid * resolution + origin


def decode_message(message):
    stamp = float(message.stamp)
    if not math.isfinite(stamp) or not 0 < stamp < 2**32 - 1:
        raise ValueError('invalid_voxel_stamp')
    if not isinstance(message.frame_id, str) or not message.frame_id.strip():
        raise ValueError('missing_voxel_frame')
    width = [operator.index(v) for v in message.width]
    if len(width) != 3 or width[:2] != [128, 128] or width[2]*2048 != message.src_size:
        raise ValueError('unsupported_voxel_dimensions: expected 128x128xZ bitfield')
    raw = decompress_block(message.data, message.src_size)
    points = bitfield_points(raw, message.origin, message.resolution)
    return points, dict(points=len(points), frame=message.frame_id, source_stamp=stamp,
                        resolution_m=message.resolution, origin=list(message.origin),
                        wire_width=list(message.width), decoded_shape=[128, 128, len(raw)//2048],
                        compressed_bytes=len(message.data), bitfield_bytes=len(raw),
                        coloring='height_only_not_traversability')


def height_colors(points):
    """Fixed height palette: green -> yellow -> magenta, for display only."""
    z = np.clip(np.asarray(points)[:, 2], 0., 2.)
    return np.column_stack((np.clip(z * 2, 0, 1),
                            np.clip(2 - z * 2, 0, 1), np.clip(z - 1, 0, 1)))


class VoxelFreshness:
    """Track advancing source time against monotonic reception, never wall time.

    A fixed initial anchor detects later backlog, not pre-existing transport lag.
    A source/frame jump requires a restart rather than silently reanchoring.
    """
    def __init__(self, timeout=1., max_lag=.6):
        self.timeout, self.max_lag = timeout, max_lag
        self.anchor = None
        self.last = None
        self.frame = None
        self.deadline = -math.inf
        self.error = 'waiting_for_voxel_map'
        self.restart_required = False

    def observe(self, stamp, frame, mono):
        if self.restart_required:
            raise ValueError('voxel_source_jump_restart_required')
        if not np.isfinite([stamp, mono]).all() or stamp <= 0:
            self.invalidate('invalid_voxel_stamp')
            raise ValueError(self.error)
        if self.anchor is None:
            self.anchor = (stamp, mono)
            self.frame = frame
        lag = self.anchor[0] + mono - self.anchor[1] - stamp
        if frame != self.frame or lag < -.2 or (self.last is not None and stamp < self.last):
            self.restart_required = True
            self.invalidate('voxel_source_jump_restart_required')
        elif self.last is not None and stamp == self.last:
            self.invalidate('voxel_source_stamp_repeated')
        elif lag > self.max_lag:
            self.invalidate('voxel_source_backlog')
        else:
            self.last = stamp
            self.deadline = mono + self.timeout - max(0., lag)
            self.error = None
            return
        raise ValueError(self.error)

    def invalidate(self, reason):
        self.deadline = -math.inf
        self.error = reason

    def valid(self, mono):
        return mono <= self.deadline
