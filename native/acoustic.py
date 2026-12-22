"""Receive-only acoustic bearings. No ROS, motion or SDK dependencies."""
from collections import deque
import json
import math
import socket
import time

import numpy as np
from scipy.spatial.transform import Rotation

MAX_AGE = .50
MAX_POSE_SKEW = .12
MIN_CONFIDENCE = .6
ALPHA = .4
DEADBAND = math.radians(5)
CHANGE = math.radians(10)
ROLL_M = 2.


def number(v):
    if type(v) not in (int, float) or not math.isfinite(v):
        raise ValueError('invalid_number')
    return float(v)


def angle(a, b):
    return math.atan2(a[0]*b[1]-a[1]*b[0], a @ b)


def decode(payload, mic_rotation=None):
    """Support the original angle demo and timestamped direction vectors."""
    msg = json.loads(payload)
    if not isinstance(msg, dict) or type(msg.get('valid')) is not bool:
        raise ValueError('invalid_packet')
    if 'azimuth_deg' in msg:
        if msg.get('frame') != 'base_link':
            raise ValueError('expected_base_link')
        stamp = number(msg['timestamp_ms']) / 1000
        if not msg['valid']:
            return 'angle_demo', stamp, stamp, None, None
        degrees = number(msg['azimuth_deg'])
        if abs(degrees) > 180:
            raise ValueError('invalid_angle')
        a = math.radians(degrees)
        return 'angle_demo', stamp, stamp, np.array([math.cos(a), math.sin(a), 0.]), None
    if (msg.get('kind'), msg.get('source_id')) != ('direction', 'acoustic'):
        raise ValueError('expected_acoustic_direction')
    stamp = number(msg['stamp_sec'])
    seq, session = msg['seq'], msg['session_id']
    if not isinstance(session, str) or not 0 < len(session) <= 128 or type(seq) is not int or seq < 0:
        raise ValueError('invalid_session_or_seq')
    source = 'xyz:' + session
    if not msg['valid']:
        return source, seq, stamp, None, None
    confidence = number(msg['confidence'])
    if not 0 <= confidence <= 1:
        raise ValueError('invalid_confidence')
    if not isinstance(msg['vector'], list) or len(msg['vector']) != 3:
        raise ValueError('expected_xyz')
    v = np.array([number(x) for x in msg['vector']])
    length = math.hypot(*v)
    if not math.isfinite(length) or length < 1e-8:
        raise ValueError('zero_or_invalid_vector')
    v /= length
    if msg['frame_id'] == 'mic_array':
        if mic_rotation is None:
            raise ValueError('mic_rotation_required')
        v = mic_rotation @ v
    elif msg['frame_id'] != 'body':
        raise ValueError('expected_body_or_mic_array')
    return source, seq, stamp, v, confidence


class Bearing:
    """Filter horizontal bearings in odom. Only fresh measurements renew the target."""
    def __init__(self, distance, mic_rotation=None):
        self.distance = distance
        self.rotation = None
        if mic_rotation is not None:
            r = np.asarray(mic_rotation, dtype=float)
            if (r.shape != (3,3) or not np.allclose(r.T @ r, np.eye(3), atol=1e-5)
                    or not np.isclose(np.linalg.det(r), 1., atol=1e-5)):
                raise ValueError('invalid_mic_rotation')
            self.rotation = r
        self.source = self.seq = self.stamp = None
        self.poses = deque(maxlen=256)
        self.clear('waiting_for_sound')

    def clear(self, reason):
        self.body = self.filtered = self.committed = self.pending = None
        self.target = self.origin = self.skew = self.confidence = None
        self.deadline = -math.inf
        self.reason = reason

    def pose(self, mono, pose):
        # Native odom stamps need not use the acoustic computer's Unix epoch.
        # Pair on local receipt time, not on the raw robot wall clock.
        if self.poses and (mono-self.poses[-1][0] > MAX_AGE or
                           np.linalg.norm(self.poses[-1][1]['position']-pose['position']) > 1.):
            self.poses.clear()
            self.clear('pose_discontinuity')
        self.poses.append((mono, pose))

    def expire(self, now):
        if self.body is not None and now >= self.deadline:
            self.clear('sound_timeout')

    def receive(self, payload, wall, mono):
        self.expire(mono)
        try:
            source, seq, stamp, v, confidence = decode(payload, self.rotation)
        except (ValueError, TypeError, KeyError, OverflowError, RecursionError) as exc:
            self.clear('bad_packet: '+str(exc)[:80])
            return
        age = wall-stamp
        if not -.05 <= age < MAX_AGE:
            self.clear('stale_or_future_timestamp')
            return
        if self.stamp is not None and (stamp <= self.stamp or
                (source == self.source and seq <= self.seq)):
            return  # Duplicates never refresh the lease or vote for a turn.
        if source != self.source:
            self.clear('new_source')
        self.source, self.seq, self.stamp = source, seq, stamp
        if v is None:
            self.clear('source_invalid')
            return
        if confidence is not None and confidence < MIN_CONFIDENCE:
            self.clear('low_confidence')
            return
        captured = mono - max(0., age)
        self.project(v, captured, confidence)

    def project(self, v, captured, confidence=None):
        self.body, self.confidence, self.deadline = v, confidence, captured+MAX_AGE
        pair = min(self.poses, key=lambda p: abs(p[0]-captured), default=None)
        if pair is None or abs(pair[0]-captured) > MAX_POSE_SKEW:
            self.clear('body_only_waiting_for_matched_odom')
            self.body, self.confidence, self.deadline = v, confidence, captured+MAX_AGE
            return
        self.skew = pair[0]-captured
        pose = pair[1]
        raw = Rotation.from_quat(pose['quaternion']).apply(v)[:2]
        if np.linalg.norm(raw) < .1:
            self.clear('nearly_vertical')
            return
        self.update(raw / np.linalg.norm(raw), pose['position'][:2])

    def update(self, raw, position):
        # Confirm changes on distinct readings. Two consistent opposite
        # directions must also escape a 180-degree vector EMA cancellation.
        if self.filtered is None:
            self.filtered = raw.copy()
        else:
            mixed = (1-ALPHA)*self.filtered + ALPHA*raw
            self.filtered = mixed / np.linalg.norm(mixed)
        refresh = self.target is None
        if not refresh:
            delta = abs(angle(self.committed, raw))
            consistent = self.pending is not None and abs(angle(self.pending, raw)) <= DEADBAND
            self.pending = raw.copy() if delta >= CHANGE else None
            if consistent and delta >= CHANGE:
                if self.filtered @ raw < 0:
                    self.filtered = raw.copy()
                refresh = abs(angle(self.committed, self.filtered)) >= CHANGE
                # At steady bearings near the threshold EMA converges slowly.
                if not refresh and abs(angle(self.filtered, raw)) <= DEADBAND:
                    self.filtered = raw.copy()
                    refresh = True
            if not refresh and delta < CHANGE:
                refresh = (position-self.origin) @ self.committed >= ROLL_M
        if refresh:
            self.origin = position.copy()
            self.committed = self.filtered.copy()
            self.target = self.origin + self.distance*self.committed
            self.pending = None
        self.reason = 'target_updated' if refresh else 'target_held'

    def poll(self, sock, peer):
        # No backlog of steering requests: process at most one latest sample.
        packet = None
        for _ in range(64):
            try:
                data, addr = sock.recvfrom(4097)
            except BlockingIOError:
                break
            if addr[0] == peer:
                packet = data
        if packet is not None:
            if len(packet) > 4096:
                self.clear('oversized_packet')
            else:
                self.receive(packet, time.time(), time.monotonic())
        self.expire(time.monotonic())

    def status(self, now):
        return dict(state=self.reason, source=self.source, seq=self.seq, stamp_sec=self.stamp,
                    confidence=self.confidence, pose_skew_s=self.skew,
                    body_unit=self.body.tolist() if self.body is not None else None,
                    filtered_odom=self.filtered.tolist() if self.filtered is not None else None,
                    target_xy=self.target.tolist() if self.target is not None else None,
                    remaining_ms=round(max(0., self.deadline-now)*1000, 1))
