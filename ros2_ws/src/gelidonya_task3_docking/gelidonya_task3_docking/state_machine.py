from enum import Enum


class Task31BerthSelector:
    """Freshness gate and per-attempt latch for a perception-confirmed berth."""
    VALID = ('left', 'right')

    def __init__(self, timeout_sec=1.5):
        if timeout_sec <= 0.0:
            raise ValueError('berth lock timeout must be positive')
        self.timeout_sec = float(timeout_sec)
        self.reset('waiting for berth lock')

    def reset(self, reason='reset clears selected berth'):
        self.selected = None
        self.observed = None
        self.observed_at = None
        self.reason = reason

    def observe(self, value, now):
        value = str(value)
        if self.selected is not None:
            if value in self.VALID and value != self.selected:
                self.reason = f'already latched {self.selected}; ignoring target switch to {value}'
            else:
                self.reason = f'already latched {self.selected}'
            return
        self.observed = value
        self.observed_at = float(now)
        if value == 'none':
            self.reason = 'waiting for berth lock'
        elif value not in self.VALID:
            self.reason = f'invalid berth lock: {value}'

    def acquire(self, now):
        if self.selected is not None:
            self.reason = f'already latched {self.selected}'
            return self.selected
        if self.observed_at is None or self.observed == 'none':
            self.reason = 'waiting for berth lock'
            return None
        if self.observed not in self.VALID:
            self.reason = f'invalid berth lock: {self.observed}'
            return None
        if float(now) - self.observed_at > self.timeout_sec:
            self.reason = f'stale berth lock: {self.observed}'
            return None
        self.selected = self.observed
        self.reason = f'accepted {self.selected}'
        return self.selected

    @property
    def diagnostic(self):
        return self.selected or 'none'


def acquire_task31_berth(state_machine, selector, now):
    """Apply one already-confirmed perception lock to existing Task31 events."""
    if state_machine.state != Task31.ACQUIRE_BERTH:
        return False
    if selector.acquire(now) is None:
        return False
    state_machine.step31('candidate', now)
    state_machine.step31('locked', now)
    return True


class Task31GeometryGate:
    """Consecutive-valid readiness gate for ESTIMATE_BERTH diagnostics."""
    def __init__(self, required_frames=5):
        if required_frames < 2:
            raise ValueError('berth geometry confirmation requires at least two cycles')
        self.required_frames = int(required_frames)
        self.reset()

    def reset(self, reason='waiting for valid berth geometry'):
        self.count = 0
        self.ready = False
        self.reason = reason

    def update(self, valid, state_machine, now):
        if state_machine.state != Task31.ESTIMATE_BERTH:
            return False
        if not valid:
            was_counting = self.count > 0
            self.count = 0
            self.reason = (
                'confirmation reset because estimate invalid'
                if was_counting else 'waiting for valid berth geometry')
            return False
        self.count = min(self.count + 1, self.required_frames)
        if self.count < self.required_frames:
            self.reason = f'confirming berth geometry {self.count}/{self.required_frames}'
            return False
        self.ready = True
        self.reason = 'berth geometry ready'
        state_machine.step31('geometry', now)
        return True


class Task31AlignmentGate:
    """Consecutive raw-yaw confirmation for ALIGN_NORMAL."""
    def __init__(self, required_frames=5, tolerance_rad=0.05):
        if required_frames < 2 or tolerance_rad < 0.0:
            raise ValueError('normal alignment confirmation parameters are invalid')
        self.required_frames = int(required_frames)
        self.tolerance_rad = float(tolerance_rad)
        self.reset()

    def reset(self, reason='not in ALIGN_NORMAL'):
        self.count = 0
        self.ready = False
        self.reason = reason

    def update(self, estimate, state_machine, now):
        if state_machine.state != Task31.ALIGN_NORMAL:
            return False
        if estimate is None or not estimate.valid:
            self.count = 0
            self.reason = 'waiting for valid berth geometry'
            return False
        if abs(float(estimate.yaw_error)) > self.tolerance_rad:
            self.count = 0
            self.reason = 'yaw outside alignment tolerance'
            return False
        self.count = min(self.count + 1, self.required_frames)
        if self.count < self.required_frames:
            self.reason = f'confirming normal alignment {self.count}/{self.required_frames}'
            return False
        self.ready = True
        self.reason = 'normal alignment ready'
        state_machine.step31('aligned', now)
        return True

class Task31(Enum):
    IDLE=0; WAIT_TASK31_TRIGGER=1; REQUEST_GUIDED=2; ACQUIRE_BERTH=3; LOCK_BERTH=4; ESTIMATE_BERTH=5; ALIGN_NORMAL=6; CENTER_BERTH=7; APPROACH=8; FINAL_APPROACH=9; DOCKED=10; HOLD_10_SEC=11; REVERSE_EXIT=12; CLEAR_DOCK=13; STOP_AFTER_EXIT=14; RESUME_AUTO=15; WAIT_WP9=16; COMPLETE=17; FAILSAFE=18; MANUAL_OVERRIDE=19
class Task32(Enum):
    IDLE=0; WAIT_TASK32_TRIGGER=1; REQUEST_GUIDED=2; ACQUIRE_PARALLEL_TARGET=3; LOCK_TARGET=4; ESTIMATE_DOCK_LINE=5; CREATE_STAGING_POSE=6; MOVE_TO_STAGING=7; APPROACH_AT_ANGLE=8; PARALLEL_ARC=9; FINAL_PARALLEL=10; DOCKED=11; HOLD_5_SEC=12; FORWARD_EXIT=13; CLEAR_DOCK=14; RESUME_AUTO=15; WAIT_WP12=16; COMPLETE=17; FAILSAFE=18; MANUAL_OVERRIDE=19

class StateMachine:
    def __init__(self,task='31',hold31=10.,hold32=5.): self.task=task; self.hold31=hold31; self.hold32=hold32; self.reset()
    def reset(self): self.state=Task31.IDLE if self.task=='31' else Task32.IDLE; self.entered=0.; self.failsafe=''
    def set(self,state,now): self.state=state; self.entered=now
    def abort(self,reason,now): self.failsafe=reason; self.set(Task31.FAILSAFE if self.task=='31' else Task32.FAILSAFE,now)
    def manual_override(self,now):
        self.failsafe='operator/manual mode takeover during active docking'
        self.set(Task31.MANUAL_OVERRIDE if self.task=='31' else Task32.MANUAL_OVERRIDE,now)
    def step31(self,event,now):
        s=self.state
        transitions={
          (Task31.IDLE,'ready'):Task31.WAIT_TASK31_TRIGGER,(Task31.WAIT_TASK31_TRIGGER,'trigger'):Task31.REQUEST_GUIDED,
          (Task31.REQUEST_GUIDED,'guided'):Task31.ACQUIRE_BERTH,(Task31.ACQUIRE_BERTH,'candidate'):Task31.LOCK_BERTH,
          (Task31.LOCK_BERTH,'locked'):Task31.ESTIMATE_BERTH,(Task31.ESTIMATE_BERTH,'geometry'):Task31.ALIGN_NORMAL,
          (Task31.ALIGN_NORMAL,'aligned'):Task31.CENTER_BERTH,(Task31.CENTER_BERTH,'centered'):Task31.APPROACH,
          (Task31.APPROACH,'final'):Task31.FINAL_APPROACH,(Task31.FINAL_APPROACH,'docked'):Task31.DOCKED,
          (Task31.DOCKED,'stationary'):Task31.HOLD_10_SEC,(Task31.REVERSE_EXIT,'safe'):Task31.CLEAR_DOCK,
          (Task31.CLEAR_DOCK,'clear'):Task31.STOP_AFTER_EXIT,(Task31.STOP_AFTER_EXIT,'stopped'):Task31.RESUME_AUTO,
          (Task31.RESUME_AUTO,'auto'):Task31.WAIT_WP9,(Task31.WAIT_WP9,'exit_wp'):Task31.COMPLETE}
        if s==Task31.HOLD_10_SEC and now-self.entered>=self.hold31: self.set(Task31.REVERSE_EXIT,now)
        elif (s,event) in transitions: self.set(transitions[(s,event)],now)
        return self.state
    def step32(self,event,now):
        s=self.state
        transitions={
          (Task32.IDLE,'ready'):Task32.WAIT_TASK32_TRIGGER,(Task32.WAIT_TASK32_TRIGGER,'trigger'):Task32.REQUEST_GUIDED,
          (Task32.REQUEST_GUIDED,'guided'):Task32.ACQUIRE_PARALLEL_TARGET,(Task32.ACQUIRE_PARALLEL_TARGET,'candidate'):Task32.LOCK_TARGET,
          (Task32.LOCK_TARGET,'locked'):Task32.ESTIMATE_DOCK_LINE,(Task32.ESTIMATE_DOCK_LINE,'geometry'):Task32.CREATE_STAGING_POSE,
          (Task32.CREATE_STAGING_POSE,'created'):Task32.MOVE_TO_STAGING,(Task32.MOVE_TO_STAGING,'staged'):Task32.APPROACH_AT_ANGLE,
          (Task32.APPROACH_AT_ANGLE,'arc'):Task32.PARALLEL_ARC,(Task32.PARALLEL_ARC,'final'):Task32.FINAL_PARALLEL,
          (Task32.FINAL_PARALLEL,'docked'):Task32.DOCKED,(Task32.DOCKED,'stationary'):Task32.HOLD_5_SEC,
          (Task32.FORWARD_EXIT,'safe'):Task32.CLEAR_DOCK,(Task32.CLEAR_DOCK,'clear'):Task32.RESUME_AUTO,
          (Task32.RESUME_AUTO,'auto'):Task32.WAIT_WP12,(Task32.WAIT_WP12,'exit_wp'):Task32.COMPLETE}
        if s==Task32.HOLD_5_SEC and now-self.entered>=self.hold32: self.set(Task32.FORWARD_EXIT,now)
        elif (s,event) in transitions: self.set(transitions[(s,event)],now)
        return self.state
