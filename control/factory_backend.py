"""Explicit factory command ownership; no SDK imports or automatic motion."""
import math
import threading
import time

if __package__:
    from .plan_link import MAX_AGE
else:
    from plan_link import MAX_AGE


class ModeUnconfirmed(RuntimeError):
    """Read-only mode query failed, before any attempt at API ownership."""


class AvoidanceUnconfirmed(RuntimeError):
    """Only for read-only checks before acquisition. Never masks an RPC to move."""


def read_avoidance(client, *, expected=None, check_version=False):
    """Read switch and optionally API compatibility. Never toggle the switch."""
    try:
        code, enabled = client.SwitchGet()
        if code!=0 or type(enabled) is not bool:
            raise AvoidanceUnconfirmed('SwitchGet code=%r enabled=%r' % (code,enabled))
        if expected is not None and enabled is not expected:
            raise AvoidanceUnconfirmed('SwitchGet enabled=%r expected=%r' % (enabled,expected))
        if check_version and enabled:
            code, version = client.GetServerApiVersion()
            if code!=0 or not version or version!=client.GetApiVersion():
                raise AvoidanceUnconfirmed('avoidance API code=%r version=%r' % (code,version))
    except AvoidanceUnconfirmed:
        raise
    except Exception as exc:
        raise AvoidanceUnconfirmed('avoidance query failed: '+type(exc).__name__) from exc
    return enabled


def require_mcf(check):
    try:
        code, mode = check()
    except Exception as exc:
        raise ModeUnconfirmed('原厂 mcf 控制模式未确认: '+type(exc).__name__) from exc
    if code != 0 or not isinstance(mode,dict) or mode.get('name') != 'mcf':
        raise ModeUnconfirmed('原厂 mcf 控制模式未确认: %r %r' % (code, mode))
    return mode


class StateFeedback:
    # Conservative Go2 test interlock, not a firmware readiness specification.
    MIN_TEST_BODY_HEIGHT_M = .20

    def __init__(self, clock=time.monotonic):
        self.clock = clock
        self.lock = threading.Lock()
        self.last = None

    def observe(self, message):
        sample = dict(received=self.clock(), mode=int(message.mode),
                      error_code=int(message.error_code), body_height=float(message.body_height),
                      velocity=[float(x) for x in message.velocity])
        with self.lock:
            self.last = sample

    def snapshot(self):
        with self.lock:
            sample = dict(self.last) if self.last else None
        if sample:
            sample['receive_age_s'] = max(0., self.clock()-sample['received'])
        return sample

    def require_fresh(self):
        sample = self.snapshot()
        if not sample or sample['receive_age_s'] > .3:
            raise RuntimeError('机身状态未收到或接收超时；保持停止')
        if not all(math.isfinite(x) for x in sample['velocity']+[sample['body_height']]):
            raise RuntimeError('机身状态包含非有限值；保持停止')
        return sample

    def require_test_height(self):
        sample = self.require_fresh()
        if sample['body_height'] < self.MIN_TEST_BODY_HEIGHT_M:
            raise RuntimeError('机身反馈高度 %.2fm 低于测试门槛 %.2fm；请先用原厂遥控器站稳并核对反馈' %
                               (sample['body_height'], self.MIN_TEST_BODY_HEIGHT_M))
        return sample


class FactoryVelocityClient:
    """Explicit operator ownership for manual pulses or leased planner updates.

    A Move return value is a transport result, never an execution acknowledgement.
    Sport StopMove and release replies are preserved independently; either failure
    is returned to PulseController so the existing fault latch remains in force.
    """
    def __init__(self, sport, avoidance, avoidance_enabled, feedback, check_mode,
                 emit=lambda *args, **kwargs: None, clock=time.monotonic):
        self.sport, self.avoidance = sport, avoidance
        self.avoidance_enabled = avoidance_enabled
        self.feedback, self.check_mode = feedback, check_mode
        self.emit, self.clock = emit, clock
        self.armed = False
        self.api_owned = False
        self.arm_deadline = 0.
        self.subscriber = None  # Keep the read-only DDS subscriber alive.

    @property
    def backend(self):
        if self.avoidance_enabled is None:
            return 'avoidance_unconfirmed'
        return 'obstacles_avoid' if self.avoidance_enabled else 'sport'

    def _result(self, operation, code, reply_expected=True):
        self.emit('sdk_result', backend=self.backend, operation=operation, code=code,
                  reply_expected=reply_expected, physical_motion_confirmed=False,
                  feedback=self.feedback.snapshot())
        return code

    def _require_zero(self):
        code = self._result('MoveZero', self.avoidance.Move(0., 0., 0.), False)
        if code != 0:
            raise RuntimeError('避障零速度发送失败：%r' % code)

    def arm(self, permit=None):
        if self.armed or self.api_owned:
            raise RuntimeError('已有接管，先停止并交还')
        self.feedback.require_test_height()
        require_mcf(self.check_mode)
        if self.avoidance_enabled is None:
            raise AvoidanceUnconfirmed('avoidance not yet confirmed')
        read_avoidance(self.avoidance,expected=self.avoidance_enabled)
        if self.avoidance_enabled:
            # Mode and switch queries may have blocked while the operator cancelled.
            if permit is not None and not permit():
                return
            # Do not acquire a channel that might still retain an old nonzero request.
            self._require_zero()
            if permit is not None and not permit():
                return
            self.api_owned = True  # A failed/uncertain RPC still requires a release attempt.
            try:
                code = self._result('UseRemoteCommandFromApi(true)', self.avoidance.UseRemoteCommandFromApi(True))
                if code != 0:
                    raise RuntimeError('API 接管未确认：%r' % code)
                self._require_zero()
                self.feedback.require_test_height()
            except Exception:
                try:
                    result = self.avoidance.UseRemoteCommandFromApi(False)
                    self._result('UseRemoteCommandFromApi(false)', result)
                    if result == 0:
                        self.api_owned = False
                except Exception:
                    pass
                raise
        else:
            self.feedback.require_test_height()
        self.arm_deadline = self.clock()+5.
        self.armed = True
        self.emit('operator_armed', backend=self.backend, expires_s=5., physical_readiness='operator_confirmed')

    def needs_release(self):
        return self.armed and self.clock() >= self.arm_deadline

    def renew_plan(self, deadline):
        """Only renew an unexpired, actively owned avoidance session."""
        now = self.clock()
        if (not self.armed or not self.api_owned or now >= self.arm_deadline
                or not now < deadline <= now + MAX_AGE):
            raise RuntimeError('planner_lease_expired')
        self.arm_deadline = deadline

    def Move(self, vx, vy, vyaw):
        if self.avoidance_enabled is None:
            raise RuntimeError('avoidance not yet confirmed')
        values = (float(vx), float(vy), float(vyaw))
        if not all(math.isfinite(x) for x in values):
            raise ValueError('速度必须为有限值')
        if any(values):
            if not self.armed or self.needs_release():
                raise RuntimeError('请先确认站稳并接管本次短动作')
            self.feedback.require_test_height()
        client = self.avoidance if self.avoidance_enabled else self.sport
        return self._result('Move', client.Move(*values), False)

    def StopMove(self):
        self.armed = False
        code = 0
        try:
            code = self._result('StopMove', self.sport.StopMove())
        finally:
            if self.api_owned:
                result = self._result('UseRemoteCommandFromApi(false)', self.avoidance.UseRemoteCommandFromApi(False))
                if result == 0:
                    self.api_owned = False
                if code == 0:
                    code = result
        return code
