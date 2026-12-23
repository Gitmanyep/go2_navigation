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
        self.ready_since = None
        self.faults = 0
        self.after = -math.inf
        self.version = 0
        self.link = socket.socket(fileno=fd)
        if self.link.family != socket.AF_UNIX or self.link.type != socket.SOCK_SEQPACKET:
            raise ValueError('private_tamago_socket_required')
        self.link.setblocking(False)

    def clear(self, reason):
        if reason in ('pose_discontinuity','invalid_odom','odom_timeout','sound_timeout',
                      'capture_clock_regression','stale_audio','stale_bird_classification',
                      'missing_or_duplicate_channel','body_only_waiting_for_matched_odom'):
            self.faults = getattr(self,'faults',0) + 1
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
            # Never treat a disconnect or calibration as ordinary bird silence.
            # A chord pressed before the first usable frame cannot arm recovery.
            if msg.get('reason') in ('mic_disconnected', 'calibrating'):
                self.ready_since = None
                self.stamp = stamp
                self.faults += 1
                self.clear(msg['reason'])
                continue
            if self.stamp is not None and stamp <= self.stamp:
                self.clear('capture_clock_regression')
                continue
            self.stamp = stamp
            if not 0 <= now-stamp < MAX_AGE:
                self.clear('stale_audio')
                continue
            if self.ready_since is None:
                self.ready_since = now
            if not msg['valid']:
                self.clear(msg['reason'])
            else:
                classified = number(msg['classified_end_mono'])
                if not 0 <= now-classified < MAX_AGE:
                    self.clear('stale_bird_classification')
                    continue
                if min(stamp,classified) <= self.after:
                    self.clear('waiting_for_sound')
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

    def input_veto(self, pressed_at):
        if self.ready_since is None:
            return 'tamago_mic_not_ready'
        if pressed_at is not None and pressed_at < self.ready_since:
            return 'tamago_reconfirm_ab'
        return None

    def veto(self, pressed_at):
        fault = self.input_veto(pressed_at)
        if fault:
            return fault
        if self.target is None:
            return 'tamago_' + self.reason
        if pressed_at is not None and self.confirmed_at > pressed_at:
            return 'tamago_reconfirm_ab'
        return None


class BirdSession:
    """One A+B session. A checked local endpoint survives silence, never a twist."""

    def __init__(self):
        self.request = self.endpoint = None
        self.faults = 0
        self.state = 'MANUAL'
        self.until = 0.

    def prepare(self, engine, bird, request):
        from control.plan_link import BIRD_SESSION_S
        if request != self.request:
            self.request = request
            self.endpoint = None
            self.faults = bird.faults
            self.until = 0. if request is None else request + BIRD_SESSION_S
            bird.after = -math.inf if request is None else request
            bird.clear('waiting_for_sound')
        self.version = bird.version
        if request is None or self.endpoint is None:
            engine.set_tamago_target(bird)
            self.state = 'MANUAL' if request is None else (
                'LISTENING' if bird.target is None else 'PLANNING')
            return
        # Keep the first checked endpoint, including a reachable local substitute.
        # Only live microphone heartbeats can keep the task enabled. These are
        # independent of the pose, map, scan and fresh swept-command leases.
        self.state = 'FIXED GOAL'
        engine.direction = (self.body, min(self.until, bird.stamp + MAX_AGE))
        engine.direction_axis = engine.goal = None
        engine.direction_target = self.endpoint.copy()
        engine.direction_command = self.command

    def review(self, engine, bird, snap, now):
        if self.request is None:
            return bird.veto(None)
        fault = bird.input_veto(engine.zone_press)
        if fault:
            self.endpoint = None
            self.state = 'MIC RESET'
            return fault
        if now >= self.until:
            return 'bird_session_expired'
        if (bird.faults != self.faults or bird.stamp is None
                or not 0 <= now - bird.stamp < MAX_AGE):
            return 'tamago_stream_invalid'
        if not snap['valid']:
            return None  # Preserve the planner's specific veto or bounded pause.
        if self.endpoint is not None:
            if snap['reason'] == 'direction_goal_reached':
                self.endpoint = None
                bird.after = now + .975  # require a new full classification window
                bird.clear('waiting_for_sound')
                self.state = 'ARRIVED'
                return 'tamago_arrived'
            return None
        if snap['reason'] == 'waiting_for_goal':
            if snap['ground_fit']['state'] != 'connected':
                return 'tamago_ground_unavailable'
            return 'tamago_waiting'
        if bird.target is None or bird.version != self.version:
            if snap['reason'] in ('route_pending','obstacle_only_path_preview'):
                return 'tamago_waiting'
            return 'tamago_unconfirmed'
        return None

    def commit(self, engine, snap):
        if self.endpoint is None:
            self.endpoint = np.asarray(snap['goal'], dtype=float).copy()
            self.body = engine.direction[0].copy()
            self.command = engine.direction_command

    def status(self, now):
        return dict(session_state=self.state, seconds_left=round(max(0.,self.until-now),2),
                    locked_goal_xy=None if self.endpoint is None else self.endpoint.tolist())
