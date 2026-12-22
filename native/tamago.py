"""Exclusive local TAMAGO stream. No UDP, ROS command topics or motion APIs."""
import json
import math
import socket
import time

import numpy as np

from native.acoustic import Bearing, CHANGE, DEADBAND, MAX_AGE, angle, number


class TamagoBearing(Bearing):
    def __init__(self, distance, fd):
        super().__init__(distance)
        self.source = 'tamago'
        self.version = 0
        self.link = socket.socket(fileno=fd)
        if self.link.family != socket.AF_UNIX or self.link.type != socket.SOCK_SEQPACKET:
            raise ValueError('private_tamago_socket_required')
        self.link.setblocking(False)

    def clear(self, reason):
        super().clear(reason)
        self.confirmed_at = None
        self.first = None

    def update(self, raw, position):
        # A new bearing after loss or a sudden change requires a fresh chord.
        if self.committed is not None and abs(angle(self.committed, raw)) >= CHANGE:
            self.clear('bearing_changed')
            return
        if self.target is None:
            if self.first is None or abs(angle(self.first, raw)) > DEADBAND:
                self.first = raw
                self.reason = 'confirming_bird'
                return
            self.confirmed_at = time.monotonic()
        old = self.target
        super().update(raw, position)
        if self.target is not old:
            self.version += 1

    def drain(self):
        # Read in order. Never coalesce an invalidation into a later positive.
        for _ in range(64):
            try:
                data = self.link.recv(4097)
            except BlockingIOError:
                break
            if not data or len(data) > 4096:
                raise ConnectionError('tamago_stream_lost')
            msg = json.loads(data)
            now = time.monotonic()
            self.expire(now)
            seq, stamp = msg['seq'], number(msg['capture_mono'])
            if (type(seq) is not int or seq != (0 if self.seq is None else self.seq+1)
                    or type(msg['valid']) is not bool):
                raise ValueError('invalid_tamago_record')
            self.seq = seq
            if self.stamp is not None and stamp <= self.stamp:
                self.clear('capture_clock_regression')
                continue
            self.stamp = stamp
            if not 0 <= now-stamp < MAX_AGE:
                self.clear('stale_audio')
            elif not msg['valid']:
                self.clear(msg['reason'])
            else:
                classified = number(msg['classified_end_mono'])
                if not 0 <= now-classified < MAX_AGE:
                    self.clear('stale_bird_classification')
                    continue
                deg = number(msg['azimuth_deg'])
                if not -180 <= deg <= 180:
                    raise ValueError('invalid_tamago_angle')
                a = math.radians(deg)
                self.project(np.array([math.cos(a), math.sin(a), 0.]), stamp)
                self.deadline = min(self.deadline, classified + MAX_AGE)
        else:
            raise RuntimeError('tamago_backlog')
        self.expire(time.monotonic())

    def status(self, now):
        report = super().status(now)
        report['capture_mono'] = report.pop('stamp_sec')
        report['confirmed_at'] = self.confirmed_at
        return report

    def veto(self, pressed_at):
        if self.target is None:
            return 'tamago_' + self.reason
        if pressed_at is not None and self.confirmed_at > pressed_at:
            return 'tamago_reconfirm_ab'
        return None
