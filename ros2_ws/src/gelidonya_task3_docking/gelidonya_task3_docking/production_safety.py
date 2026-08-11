"""Pure production mode and motion safety policies."""
from dataclasses import dataclass

from .state_machine import Task31,Task32


TASK31_MOTION_STATES=frozenset((Task31.ALIGN_NORMAL,Task31.CENTER_BERTH,Task31.APPROACH,Task31.FINAL_APPROACH,Task31.REVERSE_EXIT))
TASK32_MOTION_STATES=frozenset((Task32.MOVE_TO_STAGING,Task32.APPROACH_AT_ANGLE,Task32.PARALLEL_ARC,Task32.FINAL_PARALLEL,Task32.FORWARD_EXIT))


def motion_state_allowed(task,state):
    return state in (TASK31_MOTION_STATES if task=='31' else TASK32_MOTION_STATES if task=='32' else ())


@dataclass(frozen=True)
class ActuationDecision:
    allowed:bool
    reason:str


def evaluate_actuation_gate(*,environment_enabled,ros_enabled,fcu_fresh,status,authority,
                            mission_valid,gps_fresh,sensors_fresh,geometry_valid,
                            context_valid,failsafe,task,state):
    checks=((environment_enabled,'TASK3_ACTUATION disabled'),(ros_enabled,'ROS actuation disabled'),
            (fcu_fresh,'FCU state stale'),(status.connected,'FCU disconnected'),(status.armed,'vehicle not operator-armed'),
            (status.mode=='GUIDED','FCU not confirmed GUIDED'),(authority,'docking authority absent'),
            (mission_valid,'mission mapping invalid/stale'),(gps_fresh,'GPS stale'),(sensors_fresh,'perception inputs stale'),
            (geometry_valid,'target geometry invalid/stale'),(context_valid,'task context mismatch'),
            (not failsafe,'failsafe latched'),(motion_state_allowed(task,state),'state not motion-whitelisted'))
    for passed,reason in checks:
        if not passed:return ActuationDecision(False,reason)
    return ActuationDecision(True,'all production actuation gates satisfied')


class ModeTransitionHandshake:
    def __init__(self,timeout_sec=3.0,retry_sec=0.75):
        if timeout_sec<=0 or retry_sec<=0:raise ValueError('mode handshake timing must be positive')
        self.timeout_sec=float(timeout_sec); self.retry_sec=float(retry_sec); self.clear()
    def clear(self):
        self.requested='none'; self.purpose=''; self.started=None; self.last_request=None
        self.retry_count=0; self.confirmed=False; self.timed_out=False
    @property
    def request_start_time(self):return self.started
    @property
    def last_request_time(self):return self.last_request
    @property
    def active(self):return self.started is not None and not self.confirmed and not self.timed_out
    def begin(self,mode,purpose,now):
        self.requested=str(mode); self.purpose=str(purpose); self.started=float(now); self.last_request=None
        self.retry_count=0; self.confirmed=False; self.timed_out=False
    def tick(self,current_mode,now,state_fresh=True,state_time=None):
        if self.started is None:return 'idle'
        observation_time=float(now) if state_time is None else float(state_time)
        if state_fresh and observation_time>=self.started and current_mode==self.requested:
            self.confirmed=True; return 'confirmed'
        if float(now)-self.started>=self.timeout_sec:self.timed_out=True; return 'timeout'
        if self.last_request is None or float(now)-self.last_request>=self.retry_sec:return 'request'
        return 'waiting'
    def note_request(self,now):self.last_request=float(now); self.retry_count+=1
    def age(self,now):return 0. if self.started is None else max(0.,float(now)-self.started)
