from enum import Enum

class RefreshState(Enum):
    NOT_AVAILABLE=0; REQUESTED=1; WAITING=2; FRESH=3; FAILED=4; STALE=5

class MissionRefreshGate:
    """Pairs a pull result with a WaypointList received for that pull."""
    def __init__(self,timeout=4.,max_age=10.):
        self.timeout=timeout; self.max_age=max_age; self.state=RefreshState.NOT_AVAILABLE
        self.request_time=None; self.fresh_time=None; self.candidate=None; self.candidate_time=None; self.pull_succeeded=False; self.reason='not requested'
    def request(self,now):
        self.state=RefreshState.REQUESTED; self.request_time=now; self.candidate=None; self.candidate_time=None; self.pull_succeeded=False; self.reason='mission pull requested'
    def waypoint(self,snapshot,now):
        if self.state not in (RefreshState.REQUESTED,RefreshState.WAITING):return None
        if self.request_time is None or now<self.request_time:return None
        self.candidate=snapshot; self.candidate_time=now
        if self.pull_succeeded:return self._fresh(now)
        return None
    def pull_result(self,success,now):
        if not success:self.state=RefreshState.FAILED; self.reason='MISSION_REFRESH_FAILED'; return None
        self.pull_succeeded=True
        if self.candidate is not None and self.candidate_time>=self.request_time:return self._fresh(now)
        self.state=RefreshState.WAITING; self.reason='pull succeeded; waiting for WaypointList'; return None
    def _fresh(self,now):
        self.state=RefreshState.FRESH; self.fresh_time=now; self.reason='refreshed from connected FCU'; return self.candidate
    def tick(self,now):
        if self.state in (RefreshState.REQUESTED,RefreshState.WAITING) and now-self.request_time>self.timeout:self.state=RefreshState.FAILED; self.reason='MISSION_REFRESH_FAILED: timeout'
        elif self.state==RefreshState.FRESH and now-self.fresh_time>self.max_age:self.state=RefreshState.STALE; self.reason='mission snapshot stale'
        return self.state
    def age(self,now):return float('inf') if self.fresh_time is None else max(0.,now-self.fresh_time)
    def authoritative_fresh(self,now):
        return self.state not in (RefreshState.FAILED,RefreshState.STALE,RefreshState.NOT_AVAILABLE) and self.age(now)<=self.max_age
