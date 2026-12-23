"""Explicit live worker. Only the paired launcher can supply a planner socket."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import fcntl
import json
import os
from pathlib import Path
import select
import signal
import socket
import threading
import time

from factory_backend import ModeUnconfirmed, AvoidanceUnconfirmed, read_avoidance
from manual_panel import real_client
from plan_link import checked_twist, MAX_AGE, PAUSE_REASONS
from remote_handoff_preview import REMOTE_TOPIC, RemoteHandoff


PLAN_WAIT_S = 1.
# Two control periods of headroom on acquisition only. Never extend a lease
# or apply this threshold to renewals after the operator has handed over.
ACQUIRE_RESERVE_S = .10
# One additional command period for the ownership RPC. This is a
# precondition, never added to a packet deadline or the gesture window.
TRANSFER_BUDGET_S = .05
# Only missing/late data can be waited out. An explicit stop, a blocked
# sweep or an invalid goal cancels the pending gesture.
WAITABLE = {'route_pending', 'waiting_for_deskewed', 'deskewed_timeout', 'deskewed_time_mismatch',
            'deskewed_backlog', 'waiting_for_native_inputs', 'native_input_timeout',
            'source_repeated_or_backlogged', 'voxel_odometry_time_mismatch'}


# Only transient planning gaps may retain the operator's bird request.
REPLAN = frozenset(('route_pending', 'planning_timeout', 'plan_expired',
                     'local_without_tracking', 'tamago_waiting', 'tamago_arrived'))


def acquisition_state(packet, requested_at, now, bird_session=False):
    """Only ordinary handoffs have a fixed acquisition window."""
    if not bird_session and now >= requested_at + PLAN_WAIT_S:
        return 'plan_wait_timeout'
    # A plan can have started after release but before the planner received
    # this gesture. Never authorize or veto a new request with that old zone.
    if (not packet or packet.get('requested_at') != requested_at
            or packet['started'] < requested_at):
        return 'waiting_for_plan'
    if packet.get('local_only'):
        return 'waiting_for_plan'
    reason = packet['reason']
    if bird_session:
        if reason in REPLAN:
            return 'waiting_for_plan'
        if reason in WAITABLE:
            return reason
    if reason in WAITABLE or (reason == 'ready' and packet['deadline'] <= now):
        return 'waiting_for_plan'
    if reason != 'ready':
        return reason
    if checked_twist(packet,now) is None:
        return 'invalid_plan'
    return 'ready' if packet['deadline']-now >= ACQUIRE_RESERVE_S else 'waiting_for_plan'


def release(client):
    """Attempt all stop/release steps, including after a failed zero send."""
    if not (client.armed or client.api_owned):
        return
    try:
        if client.Move(0., 0., 0.) != 0:
            raise RuntimeError('zero_velocity_failed')
    finally:
        if client.StopMove() != 0 or client.api_owned:
            raise RuntimeError('stop_or_release_unconfirmed')


class Handoff:
    def __init__(self, client, link, shutdown, bird_session=False):
        self.bird_session = bird_session
        self.released_at = -1.
        self.wait_s = None if bird_session else PLAN_WAIT_S
        self.client, self.link, self.shutdown = client, link, shutdown
        self.gate = RemoteHandoff()
        self.lock = threading.Lock()
        self._notify = None
        self.received_at = None
        self.stop_detail = None
        self.packet = {}
        self.next_send = 0.
        self.last_status = None
        self.cancel_reason = None
        self.active_request = None
        self.active_limit = None
        self.pause = None
        self.resumed = None
        self.avoidance_error = None if client.avoidance_enabled is True else 'awaiting_avoidance_check'
        self.probe = None
        self.next_probe = 0.
        self.reader_pool = ThreadPoolExecutor(max_workers=1,thread_name_prefix='avoidance')

    def retry_avoidance(self):
        """Manual only. Keep draining planner packets while a read is pending."""
        if self.client.armed or self.client.api_owned or self.active_request is not None:
            raise RuntimeError('cannot probe during ownership')
        if self.probe is None:
            if time.monotonic() >= self.next_probe:
                self.probe = self.reader_pool.submit(read_avoidance,self.client.avoidance,
                                                     expected=True,check_version=True)
            return
        if not self.probe.done():
            return
        future,self.probe = self.probe,None
        try:
            future.result()
        except AvoidanceUnconfirmed as exc:
            self.avoidance_error = str(exc)
            self.next_probe = time.monotonic()+1.
            return
        # Never use a gesture made while the query was pending. Require
        # fresh neutral input followed by a new A+B and normal arm checks.
        with self.lock:
            self.gate.cancel('waiting_for_remote')
            self.client.avoidance_enabled = True
            self.avoidance_error = None
        # Keep the replay watermark. No old request may authorize a new gesture.
        self.packet = dict(started=self.packet.get('started',-1))

    def observe(self, msg):
        # Never wait for an SDK RPC in the DDS callback. A short press remains
        # latched as a cancellation even if released between control cycles.
        with self.lock:
            if self.avoidance_error is not None:
                return
            was_requested = self.gate.tracking_requested
            self.gate.observe_lowstate(msg, time.monotonic())
            if was_requested != self.gate.tracking_requested:
                self.cancel_reason = None if self.gate.tracking_requested else self.gate.reason
                if self._notify is not None:
                    try:
                        self._notify.send(b'!')
                    except BlockingIOError:
                        pass  # An unread notification already wakes select.

    def request_time(self):
        with self.lock:
            now = time.monotonic()
            self.gate.tick(now)
            if (self.bird_session and self.gate.requested_at is not None
                    and now - max(self.gate.requested_at, self.packet.get('started', -1)) >= MAX_AGE):
                self.cancel_reason = 'bird_planner_timeout'
                self.gate.cancel(self.cancel_reason)
            if self.avoidance_error is None and self.gate.tracking_requested and not self.shutdown():
                return self.gate.requested_at
            return None

    def replan(self, request, reason):
        # Never recreate a gesture. The remote callback can revoke it during
        # release. A failed stop propagates to the worker shutdown path.
        if (not self.bird_session or request is None or self.request_time() != request
                or self.packet.get('requested_at') != request or not self.client.api_owned):
            self.cancel(reason)
            return
        self.cancel(reason, keep_request=True)

    def cancel(self, reason, *, keep_request=False):
        # Freeze both deadlines BEFORE zero/stop/ownership RPCs. Do no I/O
        # until the stop has been attempted.
        decision = time.monotonic()
        old_deadline = self.client.arm_deadline if self.client.armed else None
        if not keep_request:
            with self.lock:
                self.gate.cancel(reason)
        release(self.client)
        released = time.monotonic()
        if keep_request:
            self.released_at = released
        self.stop_detail = dict(reason=reason, decision=decision, released=released,
                                active_deadline=old_deadline, packet_deadline=self.packet.get('deadline'),
                                received=self.received_at, packet_started=self.packet.get('started'),
                                packet_reason=self.packet.get('reason'))
        self.stop_detail['packet_limit'] = self.packet.get('limit')
        self.stop_detail['active_limit'] = self.active_limit
        dispatch = self.packet.get('dispatch')
        if self.received_at is not None and dispatch is not None:
            self.stop_detail['dispatch_to_read_ms'] = round((self.received_at-dispatch)*1000,3)
        if old_deadline is not None:
            self.stop_detail['active_left_ms'] = round((old_deadline-decision)*1000,3)
        if self.pause is not None:
            self.stop_detail['pause'] = self.pause
        self.pause = self.resumed = None
        # Reject new gestures during release, including a cancel + re-arm.
        if keep_request:
            with self.lock:
                if self.gate.requested_at != self.packet.get('requested_at'):
                    self.gate.cancel('request_changed')
        else:
            with self.lock:
                self.gate.cancel(reason)
        self.next_send = 0.
        self.active_request = None
        self.active_limit = None

    def pause_motion(self, request):
        """Stop now. Neither entering nor repeating a pause can renew motion."""
        now = time.monotonic()
        p = self.packet
        until = p.get('pause_until')
        if (not self.client.armed or not self.client.api_owned or request != self.active_request
                or type(until) not in (int,float) or 'twist' in p or 'deadline' in p
                or not request <= p['started'] <= now < until <= p['started']+MAX_AGE
                or self.client.needs_release()):
            self.cancel(p['reason'])
            return
        end = min(self.client.arm_deadline,until)
        if self.pause is None:
            if self.client.Move(0.,0.,0.) != 0:
                self.cancel('pause_zero_failed')
                return
            ack = time.monotonic()
            self.pause = dict(reason=p['reason'],since=now,zero_ack=ack,deadline=end)
            self.next_send = ack+.05
        else:
            self.pause['deadline'] = min(self.pause['deadline'],end)
        if self.request_time()!=request:
            self.cancel(self.cancel_reason or 'request_changed')
        elif time.monotonic() >= self.pause['deadline']:
            self.cancel('pause_expired')

    def acquisition(self, packet, request, now):
        # The packet already cached when a lease expired also predates stop.
        if (self.bird_session and packet and packet.get('reason') == 'ready'
                and packet.get('tracking_started', packet['started']) <= self.released_at):
            return 'waiting_for_plan'
        return acquisition_state(packet, request, now, self.bird_session)

    def receive(self):
        # SOCK_SEQPACKET preserves boundaries. Never skip a stop between
        # two valid packets, or let a backlog extend an expired lease.
        while True:
            try:
                data = self.link.recv(4096)
            except BlockingIOError:
                return
            if not data:
                raise ConnectionError('planner_disconnected')
            self.received_at = time.monotonic()
            packet = json.loads(data)
            if packet['started'] <= self.packet.get('started', -1):
                raise ValueError('planner_replay')
            if (packet['reason']=='ready' and min(packet['started'], packet.get('tracking_started', packet['started']))
                    <= self.released_at):
                packet = dict(started=packet['started'], reason='tamago_waiting',
                              requested_at=packet.get('requested_at'))
            self.packet = packet
            if self.client.armed or self.client.api_owned:
                request = self.request_time()
                if request is None or packet.get('requested_at') != request:
                    self.cancel(self.cancel_reason or 'plan_request_mismatch')
                elif self.bird_session and packet['reason'] in REPLAN:
                    self.replan(request, packet['reason'])
                elif packet.get('local_only') and (self.pause is not None
                        or self.active_request != request or not self.client.armed
                        or not self.client.api_owned or self.client.needs_release()):
                    self.replan(request, 'local_without_tracking')
                elif packet['reason'] in PAUSE_REASONS and self.active_request is not None:
                    self.pause_motion(request)
                elif checked_twist(packet, time.monotonic()) is None:
                    if packet['reason'] == 'ready' and packet['deadline'] <= time.monotonic():
                        self.replan(request, 'plan_expired')
                    else:
                        self.cancel(packet['reason'] if packet['reason'] != 'ready' else 'invalid_plan')
            else:
                request = self.request_time()
                if request is not None:
                    state = self.acquisition(packet, request, time.monotonic())
                    if state not in ('waiting_for_plan', 'ready'):
                        self.cancel(state)

    def permit_acquisition(self, request):
        self.receive()
        return self.request_time() == request and self.transfer_ready(request)

    def transfer_ready(self, request):
        now = time.monotonic()
        return (self.acquisition(self.packet, request, now) == 'ready'
                and self.packet['deadline']-now >= ACQUIRE_RESERVE_S+TRANSFER_BUDGET_S)

    def finish_transfer(self, request):
        """The backend has confirmed ownership and zero. No motion yet."""
        now = time.monotonic()
        if checked_twist(self.packet, now) is None:
            return False
        # Only bridge a short headroom dip, never a gap in permission.
        # Do not use the backend's generic five-second arm deadline.
        end = min(now+TRANSFER_BUDGET_S,
                  self.packet['deadline'], self.client.arm_deadline)
        if not self.bird_session:
            end = min(end, request+self.wait_s)
        for _ in range(10):
            if self.request_time()!=request or not self.client.api_owned:
                return False
            now = time.monotonic()
            if now>=end or checked_twist(self.packet,now) is None:
                return False
            if self.acquisition(self.packet,request,now)=='ready':
                return True
            end = min(end,self.packet['deadline'])
            # Poll only within this single transfer. A veto read by
            # receive() is latched even if a ready packet follows it.
            if select.select([self.link],[],[],min(.005,end-now))[0]:
                self.receive()
        return (self.request_time()==request and self.client.api_owned
                and time.monotonic()<end
                and self.acquisition(self.packet,request,time.monotonic())=='ready')

    def step(self):
        self.receive()
        if self.avoidance_error is not None:
            self.retry_avoidance()
            return
        request = self.request_time()
        if request is None:
            if self.client.armed or self.client.api_owned:
                self.cancel(self.cancel_reason or 'remote_timeout')
            return
        if self.pause is not None:
            pause = self.pause
            now = time.monotonic()
            if (not self.client.armed or not self.client.api_owned or self.active_request!=request
                    or now >= pause['deadline'] or self.client.needs_release()):
                self.cancel('pause_expired')
                return
            # Do not resume from a packet already queued during the zero RPC,
            # or a re-sweep of a twist selected before the acknowledgement.
            if (self.packet['reason']!='ready'
                    or self.packet['started'] < pause['zero_ack']
                    or not pause['zero_ack'] <= self.packet.get('tracking_started',-1) <= self.packet['started']):
                if now >= self.next_send:
                    if self.client.Move(0.,0.,0.)!=0:
                        self.cancel('pause_zero_failed')
                        return
                    self.next_send = time.monotonic()+.05
                return
            # The common path below rechecks the remote, ownership, checked
            # twist and old deadline before accepting the fresh lease.
            self.next_send = 0.
        acquiring = not self.client.armed
        if acquiring:
            state = self.acquisition(self.packet, request, time.monotonic())
            if state == 'waiting_for_plan':
                return
            if state != 'ready':
                self.cancel(state)
                return
            if not self.transfer_ready(request):
                return
            try:
                self.client.arm(permit=lambda: self.permit_acquisition(request))
            except AvoidanceUnconfirmed as exc:
                if self.client.armed or self.client.api_owned:
                    raise
                self.avoidance_error = str(exc)
                self.client.avoidance_enabled = None
                self.cancel('avoidance_unconfirmed')
                self.stop_detail['avoidance_error'] = self.avoidance_error
                self.next_probe = time.monotonic()+1.
                return
            except ModeUnconfirmed as exc:
                if self.client.armed or self.client.api_owned:
                    raise
                self.cancel('mcf_mode_unconfirmed')
                self.stop_detail['mode_error'] = str(exc)
                return
            # Mode queries and ownership transfer can take multiple cycles.
            self.receive()
            if self.request_time() != request:
                if self.client.armed or self.client.api_owned:
                    self.cancel('arming_cancelled')
                return
            state = self.acquisition(self.packet, request, time.monotonic())
            if state not in ('waiting_for_plan', 'ready'):
                self.cancel(state)
                return
            if not self.client.armed and not self.client.api_owned:
                # A query outlasted its packet. Only wait before ownership.
                return
            if not self.client.armed or not self.finish_transfer(request):
                if self.client.armed or self.client.api_owned:
                    if self.request_time() == request:
                        self.replan(request, 'arming_plan_lost')
                    else:
                        self.cancel('arming_cancelled')
                return
            self.active_request = request
        elif self.active_request != request or self.client.needs_release():
            cause = 'request_changed' if self.active_request != request else 'active_lease_expired'
            if cause == 'active_lease_expired':
                self.replan(request, 'authorization_lost')
            else:
                self.cancel('authorization_lost')
            self.stop_detail['cause'] = cause
            return
        if not self.client.api_owned:
            raise RuntimeError('ownership_unconfirmed')
        now = time.monotonic()
        twist = checked_twist(self.packet, now)
        if twist is None or self.request_time() != request:
            if self.packet.get('reason') == 'ready' and self.packet['deadline'] <= now:
                self.replan(request, 'authorization_lost')
            else:
                self.cancel('authorization_lost')
            self.stop_detail['cause'] = 'plan_invalid_or_expired' if twist is None else 'request_changed'
            return
        if self.pause is not None and time.monotonic() >= self.pause['deadline']:
            self.cancel('pause_expired')
            return
        if self.client.arm_deadline != self.packet['deadline']:
            try:
                self.client.renew_plan(self.packet['deadline'])
            except RuntimeError as exc:
                # The previous lease can expire between needs_release and
                # renew_plan. Revoke it just as we would at the earlier check.
                if str(exc) != 'planner_lease_expired':
                    raise
                self.replan(request, 'authorization_lost')
                self.stop_detail['cause'] = 'expired_during_renewal'
                return
        self.active_limit = self.packet.get('limit')
        if now < self.next_send:
            return
        if self.request_time() != request:
            self.cancel('manual_input')
            return
        if acquiring:
            state = self.acquisition(self.packet,request,time.monotonic())
            if state != 'ready':
                if state == 'waiting_for_plan':
                    self.replan(request, 'arming_plan_lost')
                else:
                    self.cancel(state)
                return
        if self.client.Move(*twist) != 0:
            raise RuntimeError('planner_move_failed')
        if self.pause is not None:
            self.resumed = dict(self.pause,resume_started=self.packet['started'],
                                paused_ms=round((now-self.pause['since'])*1000,2))
            self.pause = None
        self.next_send = now + .05

    def report(self):
        with self.lock:
            state = 'PLANNER' if self.client.armed else 'MANUAL'
            reason = self.gate.reason
            pressed_at = self.gate.confirmed_at
            requested_at = self.gate.requested_at
            if not self.client.armed and self.gate.tracking_requested:
                reason = 'bird_session_armed' if self.bird_session else 'waiting_for_plan'
        if self.avoidance_error is not None:
            reason = 'avoidance_unconfirmed'
        plan = self.packet.get('reason', 'waiting_for_plan')
        if plan == 'ready' and checked_twist(self.packet, time.monotonic()) is None:
            plan = 'plan_expired'
        phase = ('PAUSED' if self.pause is not None else
                 'TRACKING' if state=='PLANNER' else 'MANUAL')
        status = (state, reason, plan, pressed_at, requested_at,phase,self.avoidance_error)
        if status != self.last_status or self.stop_detail is not None or self.resumed is not None:
            self.last_status = status
            record = dict(monotonic=time.monotonic(), owner=state, remote=reason,
                          plan=plan, pressed_at=pressed_at, requested_at=requested_at)
            record['phase'] = phase
            if self.bird_session:
                record['released_at'] = self.released_at
            if self.avoidance_error is not None:
                record['avoidance_error'] = self.avoidance_error[:180]
            if self.pause is not None:
                record['pause'] = self.pause
            if self.resumed is not None:
                record['resume'] = self.resumed
                self.resumed = None
            self.link.send(json.dumps(record, allow_nan=False).encode('utf-8'))
            if self.stop_detail is not None:
                record['stop'] = self.stop_detail
                self.stop_detail = None
            print(json.dumps(record, allow_nan=False), flush=True)

    def _wait(self, reader):
        # Plan packets and remote transitions wake the same wait. Keep the
        # watchdog tick for silence, shutdown, RPC cadence and lease expiry.
        timeout = .01
        if self.client.armed:
            end = self.pause['deadline'] if self.pause is not None else self.client.arm_deadline
            remaining = min(end, self.next_send) - time.monotonic()
            timeout = min(timeout, max(0., remaining))
        ready, _, _ = select.select([self.link, reader], [], [], timeout)
        if reader in ready:
            reader.recv(4096)

    def run(self):
        self.link.setblocking(False)
        try:
            reader, writer = socket.socketpair()
            with reader, writer:
                writer.setblocking(False)
                with self.lock:
                    self._notify = writer
                try:
                    while not self.shutdown():
                        self.step()
                        self.report()
                        self._wait(reader)
                finally:
                    with self.lock:
                        self._notify = None
        finally:
            try:
                self.cancel('worker_exit')
            finally:
                self.reader_pool.shutdown(wait=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument('--planner-fd', type=int, required=True)
    parser.add_argument('--launcher-pid', type=int, required=True)
    parser.add_argument('--iface', required=True)
    parser.add_argument('--bird-session', action='store_true')
    args = parser.parse_args()
    finished = threading.Event()
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, lambda *_: finished.set())

    def shutdown():
        return finished.is_set() or os.getppid() != args.launcher_pid

    with socket.socket(fileno=args.planner_fd) as link, Path(__file__).with_name('.manual_live.lock').open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        def log_sdk(event, **fields):
            # Keep the per-command hot path free of synchronous log writes.
            if event == 'sdk_result' and (fields['operation'] != 'Move' or fields['code'] != 0):
                # Even a full log volume must not prevent API release.
                try:
                    print(json.dumps(dict(monotonic=time.monotonic(), operation=fields['operation'],
                                          code=fields['code'])), flush=True)
                except (ValueError, TypeError, OSError):
                    pass

        client, mode = real_client(args.iface, log_sdk, preview_on_mode_failure=True)
        from unitree_sdk2py.core.channel import ChannelSubscriber
        from unitree_sdk2py.idl.unitree_go.msg.dds_ import LowState_
        control = Handoff(client, link, shutdown, args.bird_session)
        remote = ChannelSubscriber(REMOTE_TOPIC, LowState_)
        remote.Init(control.observe)
        try:
            print(json.dumps(dict(mode=mode, remote=REMOTE_TOPIC, hold_s=control.gate.hold_s,
                                  plan_wait_s=control.wait_s)), flush=True)
            control.run()
        finally:
            remote.Close()
            client.subscriber.Close()


if __name__ == '__main__':
    main()
