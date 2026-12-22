"""Control-only regressions. No ROS, DDS, point clouds or robot connection."""
import json
from pathlib import Path
import select
import socket
import struct
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, call, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'control'))
from factory_backend import FactoryVelocityClient
from planner_handoff import Handoff, release, acquisition_state
from remote_handoff_preview import RemoteHandoff

NEUTRAL = (0.,) * 4
AB = 0x300
Y = 1 << 11


def lowstate(tick, keys, lx=0.):
    data = bytearray(40)
    struct.pack_into('<Hf', data, 2, keys, lx)
    return SimpleNamespace(tick=tick, wireless_remote=data)


class RemoteTickTests(unittest.TestCase):
    def test_quick_chord_requires_overlap_then_full_release(self):
        gate = RemoteHandoff()
        gate.observe_lowstate(lowstate(1, 0), 0.)
        gate.observe_lowstate(lowstate(2, 0x100), .01)
        gate.observe_lowstate(lowstate(3, AB), .02)
        self.assertTrue(gate.enable_ready)
        gate.observe_lowstate(lowstate(4, 0x200), .03)
        self.assertFalse(gate.tracking_requested)
        gate.observe_lowstate(lowstate(5, 0), .04)
        self.assertTrue(gate.tracking_requested)
        self.assertEqual(gate.requested_at, .04)
        self.assertEqual(gate.confirmed_at, .02)
        gate.observe_lowstate(lowstate(6, Y), .05)
        self.assertIsNone(gate.confirmed_at)

    def test_separate_button_presses_do_not_authorize(self):
        gate = RemoteHandoff()
        for tick, keys in enumerate((0, 0x100, 0, 0x200, 0)):
            gate.observe_lowstate(lowstate(tick, keys), tick*.01)
            self.assertFalse(gate.tracking_requested)

    def test_duplicate_keeps_hold_but_cannot_complete_it(self):
        gate = RemoteHandoff(hold_s=1.)
        gate.observe_lowstate(lowstate(1, 0), 0.)
        for tick in range(2, 7):
            gate.observe_lowstate(lowstate(tick, AB), (tick-1)*.2)
        gate.observe_lowstate(lowstate(6, AB), 1.21)
        self.assertEqual(gate.last_sample, 1.)
        self.assertEqual(gate.press_started, .2)
        self.assertFalse(gate.enable_ready)
        gate.observe_lowstate(lowstate(7, AB), 1.22)
        gate.observe_lowstate(lowstate(8, 0), 1.23)
        self.assertTrue(gate.tracking_requested)
        gate.observe_lowstate(lowstate(8, Y), 1.24)
        self.assertFalse(gate.tracking_requested)
        self.assertEqual(gate.reason, 'manual_input')
        self.assertEqual(gate.duplicate_ticks, 2)

    def test_duplicate_release_never_authorizes(self):
        gate = RemoteHandoff()
        gate.observe_lowstate(lowstate(1, 0), 0.)
        gate.observe_lowstate(lowstate(2, AB), .1)
        gate.observe_lowstate(lowstate(2, 0), .11)
        gate.observe_lowstate(lowstate(3, 0), .12)
        self.assertFalse(gate.tracking_requested)

    def test_repeats_cannot_extend_authorization_or_hide_stick(self):
        for lx, at, reason in [(0., .51, 'remote_timeout'), (.2, .25, 'manual_input'),
                               (float('nan'), .25, 'invalid_remote_input')]:
            with self.subTest(reason=reason):
                gate = RemoteHandoff()
                gate.observe_lowstate(lowstate(1, 0), 0.)
                gate.observe_lowstate(lowstate(2, AB), .1)
                gate.observe_lowstate(lowstate(3, 0), .2)
                self.assertTrue(gate.tracking_requested)
                gate.observe_lowstate(lowstate(3, 0), .23)
                gate.observe_lowstate(lowstate(3, 0, lx), at)
                self.assertFalse(gate.tracking_requested)
                self.assertEqual(gate.reason, reason)

    def test_wrap_and_rollback_are_distinct(self):
        gate = RemoteHandoff()
        gate.observe_lowstate(lowstate(0xffffffff, 0), 0.)
        gate.observe_lowstate(lowstate(0, AB), .1)
        self.assertEqual(gate.press_started, .1)
        gate.observe_lowstate(lowstate(0xffffffff, AB), .11)
        self.assertEqual(gate.sample_status, 'backward_tick')
        self.assertIsNone(gate.press_started)


def authorize(gate):
    gate.observe(NEUTRAL, 0, 0.)
    for i in range(1, 7):
        gate.observe(NEUTRAL, AB, i*.2)
        assert not gate.tracking_requested
    gate.observe(NEUTRAL, 0, 1.3)
    assert gate.tracking_requested


class HandoffTests(unittest.TestCase):
    def test_all_buttons_including_enable_cancel_without_rearming(self):
        for keys in [1 << i for i in range(16)] + [AB]:
            with self.subTest(keys=keys):
                gate = RemoteHandoff()
                authorize(gate)
                gate.observe(NEUTRAL, keys, 1.31)
                gate.observe(NEUTRAL, 0, 1.32)
                self.assertFalse(gate.tracking_requested)

    def test_stick_timeout_and_start_with_buttons_down(self):
        gate = RemoteHandoff()
        for i in range(12):
            gate.observe(NEUTRAL, AB, i*.1)
        gate.observe(NEUTRAL, 0, 1.2)
        self.assertFalse(gate.tracking_requested)
        gate = RemoteHandoff()
        authorize(gate)
        gate.observe((.1,0.,0.,0.), 0, 1.4)
        self.assertFalse(gate.tracking_requested)
        gate = RemoteHandoff()
        authorize(gate)
        gate.tick(1.61)
        self.assertFalse(gate.tracking_requested)

    def setUp(self):
        self.now = 1.31
        clock = patch('planner_handoff.time.monotonic', side_effect=lambda:self.now)
        clock.start()
        self.addCleanup(clock.stop)
        self.avoid = Mock()
        self.avoid.SwitchGet.return_value = (0, True)
        self.avoid.Move.return_value = self.avoid.UseRemoteCommandFromApi.return_value = 0
        self.sport = Mock()
        self.sport.StopMove.return_value = 0
        self.client = FactoryVelocityClient(self.sport, self.avoid, True, Mock(),
            lambda:(0, {'name':'mcf'}), clock=lambda:self.now)
        self.tx, rx = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
        self.addCleanup(self.tx.close)
        self.addCleanup(rx.close)
        rx.setblocking(False)
        self.controller = Handoff(self.client, rx, lambda:False)
        self.addCleanup(self.controller.reader_pool.shutdown)
        authorize(self.controller.gate)

    def test_startup_unknown_and_wrong_version_never_select_sport(self):
        self.client.avoidance_enabled = None
        c = Handoff(self.client,self.controller.link,lambda:False)
        self.addCleanup(c.reader_pool.shutdown)
        self.avoid.GetApiVersion.return_value = '1.0'
        self.avoid.GetServerApiVersion.return_value = (0,'0.9')
        self.assertEqual(self.client.backend,'avoidance_unconfirmed')
        c.step()
        self.assertIsNotNone(c.probe.exception(timeout=2))
        c.step()
        self.assertIsNotNone(c.avoidance_error)
        self.assertIsNone(c.request_time())
        self.avoid.UseRemoteCommandFromApi.assert_not_called()
        self.avoid.Move.assert_not_called()
        self.sport.Move.assert_not_called()

    def test_avoidance_timeout_retries_in_manual_requires_new_gesture(self):
        c = self.controller
        self.avoid.SwitchGet.side_effect = TimeoutError()
        self.plan(self.now)
        c.step()
        c.report()
        state = json.loads(self.tx.recv(4096))
        self.assertEqual((state['owner'],state['remote']),('MANUAL','avoidance_unconfirmed'))
        self.assertFalse(self.client.api_owned)
        self.assertIsNone(self.client.avoidance_enabled)
        self.avoid.SwitchGet.side_effect = None
        self.avoid.SwitchGet.return_value = (0,False)
        self.now += 1.01
        c.step()
        self.assertIsNotNone(c.probe.exception(timeout=2))
        c.step()
        self.assertIsNotNone(c.avoidance_error)
        self.avoid.SwitchGet.return_value = (0,True)
        self.avoid.GetServerApiVersion.return_value = (0,'1.0')
        self.avoid.GetApiVersion.return_value = '1.0'
        self.now += 1.01
        c.step()
        c.observe(lowstate(1,0))
        c.observe(lowstate(2,AB))
        c.probe.result(timeout=2)
        c.step()
        self.assertIsNone(c.avoidance_error)
        self.assertEqual(c.packet['started'],1.31)
        c.observe(lowstate(3,0))
        self.assertIsNone(c.request_time())
        self.avoid.UseRemoteCommandFromApi.assert_not_called()
        self.avoid.Move.assert_not_called()
        self.sport.Move.assert_not_called()
        for tick,keys in enumerate((0,AB,0),4):
            self.now += .01
            c.observe(lowstate(tick,keys))
        self.assertEqual(c.request_time(),self.now)
        self.plan(self.now,requested_at=self.now)
        c.step()
        self.assertTrue(self.client.api_owned)
        self.avoid.Move.assert_called_with(.1,0.,0.)

    def plan(self, t, reason='ready', requested_at=1.3):
        data = dict(started=t, deadline=t+.25, reason=reason, twist=[.1, 0.],requested_at=requested_at)
        self.tx.send(json.dumps(data).encode())

    def pause_packet(self,reason='route_pending',until=None):
        data=dict(started=self.now,requested_at=1.3,reason=reason,
                  pause_until=self.now+.25 if until is None else until)
        self.tx.send(json.dumps(data).encode())

    def start_then_pause(self,reason='route_pending'):
        self.plan(self.now)
        self.controller.step()
        deadline=self.client.arm_deadline
        self.now+=.05
        self.pause_packet(reason)
        self.controller.step()
        self.assertEqual(self.controller.pause['deadline'],deadline)
        self.assertEqual(self.client.arm_deadline,deadline)
        self.assertTrue(self.client.api_owned)
        self.avoid.Move.assert_called_with(0.,0.,0.)
        return deadline

    def checked_packet(self,tracking_started=None):
        data=dict(started=self.now,requested_at=1.3,reason='ready',deadline=self.now+.25,
                  tracking_started=self.now if tracking_started is None else tracking_started,
                  twist=[.12,0.])
        self.tx.send(json.dumps(data).encode())

    def test_pause_zero_then_fresh_plan_without_rearming(self):
        deadline=self.start_then_pause()
        self.controller.report()
        state=json.loads(self.tx.recv(4096))
        self.assertEqual((state['owner'],state['phase']),('PLANNER','PAUSED'))
        self.now+=.04
        self.checked_packet()
        self.controller.step()
        self.controller.report()
        state=json.loads(self.tx.recv(4096))
        self.assertEqual(state['phase'],'TRACKING')
        self.assertEqual(state['resume']['deadline'],deadline)
        self.assertIsNone(self.controller.pause)
        self.avoid.Move.assert_called_with(.12,0.,0.)
        self.avoid.UseRemoteCommandFromApi.assert_called_once_with(True)
        self.sport.StopMove.assert_not_called()

    def test_pause_cannot_extend_or_revive_original_lease(self):
        deadline=self.start_then_pause('planning_timeout')
        self.now+=.06
        self.pause_packet()
        self.controller.step()
        self.assertEqual(self.controller.pause['deadline'],deadline)
        self.assertEqual(self.client.arm_deadline,deadline)
        self.avoid.Move.assert_called_with(0.,0.,0.)
        self.now=deadline
        self.checked_packet()
        self.controller.step()
        self.assertFalse(self.client.api_owned)
        self.assertFalse(self.controller.gate.tracking_requested)
        self.assertEqual(self.controller.stop_detail['reason'],'pause_expired')
        self.assertNotIn(call(.12,0.,0.),self.avoid.Move.call_args_list)

    def test_pause_tighter_sensor_deadline_is_latched(self):
        self.start_then_pause('deskewed_time_mismatch')
        self.now+=.01
        self.pause_packet(until=self.now+.03)
        self.controller.step()
        self.now+=.035
        self.checked_packet()
        self.controller.step()
        self.assertFalse(self.client.armed)
        self.assertEqual(self.controller.stop_detail['reason'],'pause_expired')

    def test_pause_rejects_pre_zero_packet_and_cached_steering(self):
        self.plan(self.now)
        self.controller.step()
        self.now+=.03
        self.pause_packet()
        self.now+=.005
        self.checked_packet()
        self.now+=.01
        self.controller.step()
        self.assertIsNotNone(self.controller.pause)
        self.now+=.01
        self.checked_packet(tracking_started=self.now-.02)
        self.controller.step()
        self.assertIsNotNone(self.controller.pause)
        self.assertNotIn(call(.12,0.,0.),self.avoid.Move.call_args_list)

    def test_pause_remote_veto_latched_before_fresh_plan(self):
        self.start_then_pause()
        self.now+=.01
        self.controller.observe(lowstate(1,Y))
        self.controller.observe(lowstate(2,0))
        self.checked_packet()
        self.controller.step()
        self.assertFalse(self.client.api_owned)
        self.assertFalse(self.controller.gate.tracking_requested)
        self.assertNotIn(call(.12,0.,0.),self.avoid.Move.call_args_list)

    def test_pause_sweep_veto_still_latched(self):
        self.start_then_pause()
        self.now+=.01
        self.plan(self.now,'sweep_blocked')
        self.now+=.01
        self.checked_packet()
        self.controller.step()
        self.assertFalse(self.client.api_owned)
        self.assertEqual(self.controller.stop_detail['reason'],'sweep_blocked')

    def test_pause_direction_clear_cancels(self):
        self.start_then_pause()
        self.now+=.01
        self.plan(self.now,'waiting_for_goal')
        self.controller.step()
        self.assertFalse(self.client.api_owned)
        self.assertIsNone(self.controller.pause)

    def test_pause_sensor_loss_cancels(self):
        self.start_then_pause()
        self.now+=.01
        self.plan(self.now,'deskewed_timeout')
        self.controller.step()
        self.assertFalse(self.client.api_owned)
        self.assertIsNone(self.controller.pause)

    def test_unmarked_pending_packet_does_not_preserve_ownership(self):
        self.plan(self.now)
        self.controller.step()
        self.now+=.01
        self.plan(self.now,'route_pending')
        self.controller.step()
        self.assertFalse(self.client.api_owned)
        self.assertIsNone(self.controller.pause)

    def test_zero_rpc_crossing_original_deadline_cannot_resume(self):
        self.plan(self.now)
        self.controller.step()
        self.now+=.02
        def late_zero(*args):
            self.now=self.client.arm_deadline+.001
            return 0
        self.avoid.Move.side_effect=late_zero
        self.pause_packet()
        self.controller.step()
        self.assertEqual(self.controller.stop_detail['reason'],'pause_expired')
        self.assertFalse(self.controller.gate.tracking_requested)
        self.assertFalse(self.client.api_owned)

    def test_pause_other_request_never_resumes(self):
        self.start_then_pause()
        self.now+=.01
        self.plan(self.now,requested_at=1.29)
        self.controller.step()
        self.assertFalse(self.client.api_owned)
        self.assertEqual(self.controller.stop_detail['reason'],'plan_request_mismatch')

    def test_pause_zero_failure_releases(self):
        self.plan(self.now)
        self.controller.step()
        self.now+=.01
        self.avoid.Move.side_effect=[-1,0]
        self.pause_packet()
        self.controller.step()
        self.assertFalse(self.client.api_owned)
        self.sport.StopMove.assert_called_once()
        self.assertEqual(self.controller.stop_detail['reason'],'pause_zero_failed')

    def test_wait_wakes_on_planner_and_remote_without_consuming_plans(self):
        reader, writer = socket.socketpair()
        with reader, writer:
            writer.setblocking(False)
            self.controller._notify = writer
            self.plan(self.now)
            with patch('planner_handoff.select.select', wraps=select.select) as wait:
                self.controller._wait(reader)
                wait.assert_called_once_with([self.controller.link,reader],[],[],.01)
            self.controller.step()
            self.assertTrue(self.client.armed)
            self.controller.observe(lowstate(1,Y))
            self.assertIn(reader,select.select([reader],[],[],0)[0])
            self.controller._wait(reader)
            self.assertEqual(select.select([reader],[],[],0)[0],[])
            self.controller.step()
            self.assertFalse(self.client.api_owned)

    def test_recorded_short_headroom_waits_only_at_acquisition(self):
        for sent,deadline in ((2233.797578968,2233.842040684),
                              (2237.120125938,2237.205016886)):
            request=sent-.1
            packet=dict(started=sent,deadline=deadline,requested_at=request,
                        reason='ready',twist=[.1,0.])
            self.assertEqual(acquisition_state(packet,request,sent),'waiting_for_plan')
            self.assertEqual(acquisition_state(packet,request,request+1.),'plan_wait_timeout')
        self.plan(self.now)
        self.controller.step()
        self.now+=.05
        deadline=self.now+.044
        self.tx.send(json.dumps(dict(started=self.now,deadline=deadline,requested_at=1.3,
                                     reason='ready',twist=[.1,0.])).encode())
        self.controller.step()
        self.assertEqual(self.client.arm_deadline,deadline)

    def local_packet(self):
        self.tx.send(json.dumps(dict(started=self.now,deadline=self.now+.2,
            tracking_started=self.now,requested_at=1.3,reason='ready',
            local_only=True,twist=[.22,0.])).encode())

    def test_local_cannot_acquire_or_resume(self):
        self.local_packet()
        self.controller.step()
        self.assertFalse(self.client.api_owned)
        self.now += .02
        self.start_then_pause()
        self.now += .02
        self.local_packet()
        self.controller.step()
        self.assertFalse(self.client.api_owned)
        self.assertEqual(self.controller.stop_detail['reason'],'local_without_tracking')

    def test_local_renewal_requires_unexpired_tracking(self):
        self.plan(self.now)
        self.controller.step()
        self.now += .1
        self.local_packet()
        self.controller.step()
        self.avoid.Move.assert_called_with(.22,0.,0.)
        self.now = self.client.arm_deadline
        self.local_packet()
        self.controller.step()
        self.assertFalse(self.client.api_owned)

    def test_backend_matches_500_ms_planner_cap(self):
        self.plan(self.now)
        self.controller.step()
        self.client.renew_plan(self.now+.5)
        self.assertEqual(self.client.arm_deadline,self.now+.5)
        with self.assertRaisesRegex(RuntimeError,'planner_lease_expired'):
            self.client.renew_plan(self.now+.501)

    def test_expiry_at_renewal_returns_to_manual(self):
        self.plan(self.now)
        self.controller.step()
        self.now+=.05
        self.plan(self.now)
        with patch.object(self.client,'renew_plan',side_effect=RuntimeError('planner_lease_expired')):
            self.controller.step()
        self.assertFalse(self.client.api_owned)
        self.assertEqual(self.controller.stop_detail['cause'],'expired_during_renewal')

    def test_renewal_does_not_revive_expired_ownership(self):
        self.plan(self.now)
        self.controller.step()
        expiry = self.client.arm_deadline
        self.now = expiry + .001
        self.plan(self.now)
        self.controller.step()
        self.assertFalse(self.client.api_owned)
        detail = self.controller.stop_detail
        self.assertEqual(detail['decision'],self.now)
        self.assertEqual(detail['active_deadline'],expiry)
        self.assertEqual(detail['cause'],'active_lease_expired')
        self.assertGreater(detail['packet_deadline'],detail['decision'])

    def test_packet_with_four_ms_left_can_renew_before_expiry(self):
        self.plan(self.now)
        self.controller.step()
        self.now = self.client.arm_deadline - .00428
        self.plan(self.now)
        self.controller.step()
        self.assertTrue(self.client.armed)
        self.assertAlmostEqual(self.client.arm_deadline,self.now+.25)

    def test_mode_refusal_keeps_manual_and_requires_new_request(self):
        for result in ((1,None),(0,{}),(0,{'name':'other'}),TimeoutError()):
            with self.subTest(result=result):
                self.client.check_mode=Mock(side_effect=[result])
                self.plan(self.now)
                self.controller.step()
                self.assertEqual(self.controller.stop_detail['reason'],'mcf_mode_unconfirmed')
                self.assertFalse(self.controller.gate.tracking_requested)
                self.assertFalse(self.client.api_owned)
                self.now+=.001
                self.plan(self.now)
                self.controller.step()
                self.client.check_mode.assert_called_once()
                self.avoid.UseRemoteCommandFromApi.assert_not_called()
                self.avoid.Move.assert_not_called()
                self.now+=.001
                self.controller.gate=RemoteHandoff()
                authorize(self.controller.gate)
        self.client.check_mode=lambda:(0,{'name':'mcf'})
        self.plan(self.now)
        self.controller.step()
        self.assertTrue(self.client.armed)

    def test_only_acknowledged_request_can_arm(self):
        self.plan(1.305, requested_at=None)
        self.plan(1.306, 'sweep_blocked', requested_at=1.0)
        self.controller.step()
        self.assertTrue(self.controller.gate.tracking_requested)
        self.avoid.UseRemoteCommandFromApi.assert_not_called()
        self.plan(self.now)
        self.controller.step()
        self.assertTrue(self.client.armed)
        self.now += .02
        self.plan(self.now, requested_at=1.0)
        self.controller.step()
        self.assertFalse(self.client.api_owned)

    def test_wait_keeps_manual_until_a_new_fresh_plan(self):
        self.plan(1.0)  # Already expired at release.
        self.controller.step()
        self.controller.report()
        state = json.loads(self.tx.recv(4096))
        self.assertEqual((state['owner'],state['remote']), ('MANUAL','waiting_for_plan'))
        self.assertEqual((state['pressed_at'],state['requested_at']), (.2,1.3))
        self.plan(1.35, 'native_input_timeout')
        self.now = 1.4
        self.controller.step()
        self.avoid.Move.assert_not_called()
        self.avoid.UseRemoteCommandFromApi.assert_not_called()
        self.now = 1.49
        self.plan(self.now)
        self.controller.step()
        self.assertEqual(self.avoid.Move.call_args_list,
                         [call(0., 0., 0.), call(0., 0., 0.), call(.1, 0., 0.)])
        self.assertTrue(self.client.api_owned)

    def test_timeout_is_measured_from_release_not_latest_packet(self):
        for now in (1.5, 1.7, 1.9, 2.1, 2.31):
            self.now = now
            self.controller.gate.observe(NEUTRAL, 0, now)
            self.plan(now, 'native_input_timeout')
            self.controller.step()
        self.assertEqual(self.controller.gate.reason, 'plan_wait_timeout')
        self.now = 2.32
        self.plan(self.now)
        self.controller.step()
        self.avoid.UseRemoteCommandFromApi.assert_not_called()
        self.avoid.Move.assert_not_called()

    def test_manual_veto_while_waiting_is_latched(self):
        self.controller.step()
        self.controller.observe(lowstate(1, Y))
        self.controller.observe(lowstate(2, 0))
        self.plan(self.now)
        self.controller.step()
        self.avoid.Move.assert_not_called()
        self.avoid.UseRemoteCommandFromApi.assert_not_called()

    def test_block_during_wait_cannot_resume_on_next_packet(self):
        self.plan(1.305, 'sweep_blocked')
        self.plan(self.now)
        self.controller.step()
        self.assertEqual(self.controller.gate.reason, 'sweep_blocked')
        self.avoid.UseRemoteCommandFromApi.assert_not_called()

    def test_late_rpc_cannot_grant_ownership(self):
        for now in (1.5, 1.7, 1.9, 2.1, 2.25):
            self.controller.gate.observe(NEUTRAL, 0, now)
        self.now = 2.25
        self.plan(self.now)
        def delayed_switch():
            self.now = 2.31
            return 0, True
        self.avoid.SwitchGet.side_effect = delayed_switch
        self.controller.step()
        self.assertEqual(self.controller.gate.reason, 'plan_wait_timeout')
        self.avoid.Move.assert_not_called()
        self.avoid.UseRemoteCommandFromApi.assert_not_called()

    def test_new_plan_required_and_short_button_press_latched(self):
        self.plan(1.29)
        self.controller.step()
        self.avoid.Move.assert_not_called()
        self.plan(self.now)
        self.controller.step()
        self.avoid.Move.assert_called_with(.1, 0., 0.)
        self.controller.gate.observe(NEUTRAL, 1, 1.32)
        self.controller.gate.observe(NEUTRAL, 0, 1.33)
        self.now = 1.34
        self.controller.step()
        self.avoid.Move.assert_called_with(0., 0., 0.)
        self.sport.StopMove.assert_called_once()
        self.avoid.UseRemoteCommandFromApi.assert_called_with(False)
        self.assertFalse(self.client.api_owned)

    def test_blocked_packet_is_not_skipped(self):
        self.plan(self.now)
        self.controller.step()
        self.plan(1.32, 'sweep_blocked')
        self.now = 1.33
        self.plan(self.now)
        self.controller.step()
        self.assertFalse(self.client.armed)
        self.assertFalse(self.controller.gate.tracking_requested)

    def test_cancellation_during_rpc(self):
        self.plan(self.now)
        def check():
            self.controller.gate.observe(NEUTRAL, 1, self.now)
            return 0, True
        self.avoid.SwitchGet.side_effect = check
        self.controller.step()
        self.avoid.UseRemoteCommandFromApi.assert_not_called()
        self.avoid.Move.assert_not_called()

    def test_reserve_for_transfer_before_mode_query(self):
        self.tx.send(json.dumps(dict(started=self.now,deadline=self.now+.14602,
            reason='ready',twist=[.1,0.],requested_at=1.3)).encode())
        self.controller.step()
        self.avoid.SwitchGet.assert_not_called()
        self.assertTrue(self.controller.gate.tracking_requested)
        self.now+=.03
        self.plan(self.now)
        self.controller.step()
        self.assertTrue(self.client.api_owned)

    def transfer_with_delayed_rpc(self, response):
        def rpc(enabled):
            if enabled:
                self.now+=.16  # 90 ms remain on the original packet
            return 0
        def wait(*args):
            self.now+=.003
            response()
            return [self.controller.link],[],[]
        self.avoid.UseRemoteCommandFromApi.side_effect=rpc
        self.plan(self.now)
        with patch('planner_handoff.select.select',side_effect=wait):
            self.controller.step()

    def test_post_transfer_requires_fresh_successor_at_zero(self):
        self.transfer_with_delayed_rpc(lambda:self.plan(self.now))
        self.assertEqual(self.avoid.Move.call_args_list,
                         [call(0.,0.,0.),call(0.,0.,0.),call(.1,0.,0.)])
        self.assertEqual(self.client.arm_deadline,self.now+.25)

    def test_post_transfer_never_waits_through_block(self):
        self.transfer_with_delayed_rpc(lambda:self.plan(self.now,'sweep_blocked'))
        self.assertFalse(self.client.api_owned)
        self.assertEqual(self.controller.stop_detail['reason'],'sweep_blocked')
        self.assertNotIn(call(.1,0.,0.),self.avoid.Move.call_args_list)

    def test_manual_input_during_zero_wait_cancels_acquisition(self):
        def interrupt():
            self.controller.gate.observe(NEUTRAL,Y,self.now)
            self.plan(self.now)
        self.transfer_with_delayed_rpc(interrupt)
        self.assertFalse(self.client.api_owned)
        self.assertFalse(self.controller.gate.tracking_requested)
        self.assertNotIn(call(.1,0.,0.),self.avoid.Move.call_args_list)

    def test_post_transfer_silence_does_not_allow_motion(self):
        self.transfer_with_delayed_rpc(lambda:None)
        self.assertFalse(self.client.api_owned)
        self.assertEqual(self.controller.stop_detail['reason'],'arming_plan_lost')
        self.assertNotIn(call(.1,0.,0.),self.avoid.Move.call_args_list)

    def test_post_transfer_late_packet_cannot_authorize(self):
        def late():
            self.now+=.055
            self.plan(self.now)
        self.transfer_with_delayed_rpc(late)
        self.assertFalse(self.client.api_owned)
        self.assertNotIn(call(.1,0.,0.),self.avoid.Move.call_args_list)

    def test_expiry_and_zero_failure_still_release(self):
        self.plan(self.now)
        self.controller.step()
        self.now += .26
        self.avoid.Move.return_value = -1
        with self.assertRaisesRegex(RuntimeError, 'zero_velocity_failed'):
            self.controller.step()
        self.assertFalse(self.client.api_owned)
        self.sport.StopMove.assert_called_once()
        release(self.client)
        self.sport.StopMove.assert_called_once()

    def test_failed_release_does_not_report_manual_ownership(self):
        self.plan(self.now)
        self.controller.step()
        self.avoid.UseRemoteCommandFromApi.return_value = -1
        with self.assertRaisesRegex(RuntimeError, 'stop_or_release_unconfirmed'):
            self.controller.cancel('manual_input')
        self.assertFalse(self.controller.gate.tracking_requested)
        self.assertTrue(self.client.api_owned)
        self.assertFalse(self.client.armed)
