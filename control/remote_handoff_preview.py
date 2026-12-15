#!/usr/bin/env python3
"""Read the Go2 remote and preview handoff decisions without commanding motion."""
import argparse
from dataclasses import dataclass
import json
import math
import operator
import signal
import struct
import threading
import time


REMOTE_TOPIC = 'rt/lowstate'
BUTTONS = ('R1', 'L1', 'START', 'SELECT', 'R2', 'L2', 'F1', 'F2',
           'A', 'B', 'X', 'Y', 'UP', 'RIGHT', 'DOWN', 'LEFT')
AXES = ('lx', 'ly', 'rx', 'ry')


def decode_remote(message):
    data = bytes(message.wireless_remote)
    if len(data) != 40:
        raise ValueError('invalid_remote_input')
    axes = tuple(struct.unpack_from('<f', data, offset)[0] for offset in (4, 20, 8, 12))
    return axes, int.from_bytes(data[2:4], 'little')


@dataclass
class RemoteHandoff:
    enable_button: str = 'A+B'
    deadzone: float = .08
    timeout_s: float = .3
    hold_s: float = 0.  # One fresh A+B sample suffices. Arm on full release.
    tracking_requested: bool = False
    reason: str = 'waiting_for_remote'
    last_sample: float = None
    neutral_seen: bool = False
    press_started: float = None
    enable_ready: bool = False
    last_tick: int = None
    observed_tick: int = None
    last_keys: int = None
    sample_status: str = 'waiting'
    duplicate_ticks: int = 0
    confirmed_at: float = None
    requested_at: float = None

    def cancel(self, reason):
        self.tracking_requested = False
        self.confirmed_at = None
        self.requested_at = None
        self.reason = reason
        self.neutral_seen = False
        self.press_started = None
        self.enable_ready = False

    def tick(self, now):
        if self.last_sample is not None and now - self.last_sample > self.timeout_s:
            self.cancel('remote_timeout')
            self.last_sample = None

    def observe_lowstate(self, message, now):
        self.observed_tick = None
        self.sample_status = 'invalid_tick'
        try:
            tick = operator.index(message.tick)
            self.observed_tick = tick
            if isinstance(message.tick, bool) or not 0 <= tick < 1 << 32:
                raise ValueError('invalid_tick')
            self.sample_status = 'invalid_remote_payload'
            axes, keys = decode_remote(message)
        except (ValueError, TypeError, AttributeError, OverflowError):
            self.cancel('invalid_remote_input')
            self.last_sample = None
            return None, 0
        delta = (tick-self.last_tick) % (1 << 32) if self.last_tick is not None else 1
        if delta >= 1 << 31:
            self.sample_status = 'backward_tick'
            self.cancel('invalid_remote_input')
            self.last_sample = None
            return None, keys
        if delta == 0:
            self.duplicate_ticks += 1
        else:
            self.last_tick = tick
        self.observe(axes, keys, now, duplicate=(delta == 0))
        return (axes if self.last_sample is not None else None), keys

    def observe(self, axes, keys, now, *, duplicate=False):
        self.tick(now)
        if (len(axes) != len(AXES) or any(not math.isfinite(v) or abs(v) > 1.05 for v in axes)
                or type(keys) is not int or not 0 <= keys <= 0xffff):
            self.sample_status = 'invalid_axes_or_keys'
            self.cancel('invalid_remote_input')
            self.last_sample = None
            return
        self.sample_status = 'duplicate_tick' if duplicate else 'fresh'
        if not duplicate:
            self.last_sample = now
            self.last_keys = keys
        enable_mask = (1 << BUTTONS.index('A')) | (1 << BUTTONS.index('B'))
        if any(abs(v) > self.deadzone for v in axes):
            self.cancel('manual_input')
            return
        if self.tracking_requested and keys:
            self.cancel('manual_input')
            return
        if keys & ~enable_mask:
            self.cancel('manual_input')
            return
        if duplicate:
            # A repeated tick can veto motion, never establish neutrality,
            # advance a hold, confirm release or renew the input timeout.
            if keys != self.last_keys:
                self.sample_status = 'duplicate_tick_key_change'
                self.cancel('manual_input')
            return
        if keys == enable_mask and self.neutral_seen:
            if self.press_started is None:
                self.press_started = now
            self.enable_ready = now - self.press_started >= self.hold_s
            if self.enable_ready:
                # Preserve the first overlap through partial and full release.
                self.confirmed_at = self.press_started
            self.reason = 'enable_buttons_held'
            return
        if keys:
            # A and B do not arrive at exactly the same instant. Losing either
            # during the hold resets the timer, not the neutral prerequisite.
            if not self.enable_ready:
                self.press_started = None
            self.reason = 'waiting_for_both_buttons'
            return
        if self.press_started is not None:
            self.tracking_requested = self.enable_ready
            self.requested_at = now if self.tracking_requested else None
            self.reason = 'tracking_requested' if self.tracking_requested else 'enable_press_too_short'
            self.press_started = None
            self.enable_ready = False
        elif self.reason in ('waiting_for_remote', 'remote_timeout', 'invalid_remote_input', 'manual_input', 'waiting_for_both_buttons'):
            self.reason = 'manual_ready'
        self.neutral_seen = True



def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--iface', default='eth0')
    parser.add_argument('--seconds', type=float)
    args = parser.parse_args()
    if args.seconds is not None and (not math.isfinite(args.seconds) or args.seconds <= 0):
        parser.error('--seconds must be positive and finite')

    from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelSubscriber
    from unitree_sdk2py.idl.unitree_go.msg.dds_ import LowState_

    gate = RemoteHandoff()
    lock = threading.Lock()
    finished = threading.Event()
    latest_axes = None
    latest_keys = 0
    pending = []
    last_event = None

    def record_change():
        nonlocal last_event
        moving = latest_axes is not None and any(abs(v) > gate.deadzone for v in latest_axes)
        event = (gate.reason, gate.tracking_requested, latest_keys, moving, gate.sample_status)
        if event == last_event:
            return
        last_event = event
        pending.append(dict(reason=gate.reason, tracking_requested=gate.tracking_requested,
                            observed_monotonic_s=time.monotonic(), sample_status=gate.sample_status,
                            tick=gate.observed_tick, last_tick=gate.last_tick, duplicate_ticks=gate.duplicate_ticks,
                            axes=dict(zip(AXES, latest_axes)) if latest_axes is not None else None,
                            buttons=[name for bit, name in enumerate(BUTTONS) if latest_keys & (1 << bit)],
                            received_monotonic_s=gate.last_sample, motion_commands_sent=0))

    def observe(message):
        nonlocal latest_axes, latest_keys
        with lock:
            latest_axes, latest_keys = gate.observe_lowstate(message, time.monotonic())
            record_change()

    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, lambda *_: finished.set())
    ChannelFactoryInitialize(0, args.iface)
    subscriber = ChannelSubscriber(REMOTE_TOPIC, LowState_)
    subscriber.Init(observe)
    print(json.dumps(dict(mode='remote_handoff_preview', topic=REMOTE_TOPIC,
                          enable_button="A+B", hold_s=gate.hold_s,
                          deadzone=gate.deadzone, receipt_timeout_s=gate.timeout_s)), flush=True)
    start = time.monotonic()
    try:
        while not finished.is_set():
            now = time.monotonic()
            with lock:
                gate.tick(now)
                if gate.last_sample is None:
                    latest_axes, latest_keys = None, 0
                record_change()
                events = pending[:]
                pending.clear()
            for event in events:
                print(json.dumps(event), flush=True)
            if args.seconds is not None and now - start >= args.seconds:
                break
            finished.wait(.05)
    finally:
        subscriber.Close()
        print(json.dumps(dict(reason='monitor_stopped', tracking_requested=False,
                              duplicate_ticks=gate.duplicate_ticks, motion_commands_sent=0)), flush=True)


if __name__ == '__main__':
    main()
