"""Context-based Task 3 race sequence supervision, independent of perception/control."""
from dataclasses import dataclass
from enum import Enum
import math
ROLES=('GPS7','GPS8','GPS9','GPS10','GPS11','GPS12')

class SequenceState(Enum):
    BOOT=0; WAIT_FCU=1; WAIT_MISSION_REFRESH=2; STANDBY=3
    TASK31_CONTEXT=4; AUTO_TO_GPS8=5; TASK31_ACTIVE=6; WAIT_WP9=7; HOLD_AT_WP9=8
    INTER_TASK_STANDBY=9; TASK32_CONTEXT=10; AUTO_TO_GPS11=11; TASK32_ACTIVE=12
    WAIT_WP12=13; HOLD_AT_WP12=14; COMPLETE=15; FAILSAFE=16

@dataclass(frozen=True)
class GeoPoint:
    lat: float
    lon: float

@dataclass
class SequenceDecision:
    state: SequenceState
    selected_task: str='none'
    reason: str=''
    action: str='NONE'
    context_mismatch: bool=False

def distance_m(a,b):
    """Short-distance haversine, suitable for the competition field."""
    r=6371000.; p1=math.radians(a.lat); p2=math.radians(b.lat)
    dp=p2-p1; dl=math.radians(b.lon-a.lon)
    h=math.sin(dp/2)**2+math.cos(p1)*math.cos(p2)*math.sin(dl/2)**2
    return 2*r*math.asin(min(1.,math.sqrt(h)))

class TaskSequenceSupervisor:
    def __init__(self,points=None,start_radius=18.,trigger_radius=12.,finish_radius=12.,mapping_confirmed=False,
                 seq=None,event_max_age=3.,family_frames=3,gps_max_age=2.):
        self.points=points or {}; self.start_radius=start_radius; self.trigger_radius=trigger_radius
        self.finish_radius=finish_radius; self.mapping_confirmed=mapping_confirmed
        self.seq=seq or {'31':{'start':1,'trigger':2,'finish':3},'32':{'start':4,'trigger':5,'finish':6}}
        self.event_max_age=event_max_age; self.family_frames=family_frames; self.gps_max_age=gps_max_age; self.state=SequenceState.BOOT
        self.position=None; self.position_stamp=None; self.fcu_fresh=False; self.mode=''; self.previous_mode=''
        self.last_reached=None; self.family=None; self.family_count=0; self.selected='none'; self.reason='boot'
        self.current_seq=None
        self.mission_fresh=bool(mapping_confirmed)
    @property
    def real_actuation_context_valid(self): return self.mapping_confirmed
    def update_mission(self,snapshot):
        if not snapshot.valid:
            self.points={}; self.seq={}; self.mapping_confirmed=False; self.mission_fresh=False; self.reason=snapshot.reason; return False
        self.points={name:GeoPoint(role.latitude,role.longitude) for name,role in snapshot.roles.items()}
        self.seq={'31':{'start':snapshot.roles['GPS7'].seq,'trigger':snapshot.roles['GPS8'].seq,'finish':snapshot.roles['GPS9'].seq},
                  '32':{'start':snapshot.roles['GPS10'].seq,'trigger':snapshot.roles['GPS11'].seq,'finish':snapshot.roles['GPS12'].seq}}
        self.mapping_confirmed=True; self.mission_fresh=True; self.reason=f'live mission generation {snapshot.generation} accepted'; return True
    def set_mission_fresh(self,fresh):self.mission_fresh=bool(fresh)
    def update_fcu(self,mode,fresh=True):
        if mode!=self.mode:self.previous_mode,self.mode=self.mode,mode
        self.fcu_fresh=fresh
        if self.state==SequenceState.BOOT: self.state=SequenceState.WAIT_FCU
    def update_position(self,lat,lon,stamp): self.position=GeoPoint(lat,lon); self.position_stamp=stamp
    def update_reached(self,seq,stamp): self.last_reached=(int(seq),float(stamp))
    def update_current_seq(self,seq): self.current_seq=int(seq)
    def update_marker_family(self,family):
        if family not in ('berth','parallel'): return
        if family==self.family:self.family_count+=1
        else:self.family=family; self.family_count=1
    def distances(self):
        if self.position is None:return {k:float('inf') for k in ROLES}
        return {k:distance_m(self.position,v) for k,v in self.points.items()}
    def _event(self,task,kind,now):
        return bool(self.mapping_confirmed and self.last_reached and
                    self.last_reached[0]==self.seq[task][kind] and 0<=now-self.last_reached[1]<=self.event_max_age)
    def _near(self,name,radius): return self.position is not None and name in self.points and distance_m(self.position,self.points[name])<=radius
    def _auto_edge(self): return self.mode=='AUTO' and self.previous_mode in ('MANUAL','HOLD','LOITER','')
    def infer_context(self):
        if not self.mapping_confirmed or any(x not in self.points for x in ('GPS7','GPS8','GPS10','GPS11')):return 'none','waiting for valid current FCU mission mapping'
        d=self.distances(); a=min(('GPS7','GPS8'),key=d.get); b=min(('GPS10','GPS11'),key=d.get)
        aok=d[a]<=max(self.start_radius,self.trigger_radius); bok=d[b]<=max(self.start_radius,self.trigger_radius)
        mission31=self.mapping_confirmed and self.current_seq in (self.seq['31']['start'],self.seq['31']['trigger'])
        mission32=self.mapping_confirmed and self.current_seq in (self.seq['32']['start'],self.seq['32']['trigger'])
        if aok and not bok and not mission32:return '31',f'position near {a}; mission_seq={self.current_seq}'
        if bok and not aok and not mission31:return '32',f'position near {b}; mission_seq={self.current_seq}'
        return 'none','ambiguous/no task start position'
    def marker_mismatch(self):
        expected='berth' if self.selected=='31' else 'parallel' if self.selected=='32' else None
        return expected is not None and self.family_count>=self.family_frames and self.family!=expected
    def mission_failure(self,reason):
        self.state=SequenceState.FAILSAFE; self.reason=reason
    def handle_mission_change(self):
        if self.state in (SequenceState.TASK31_ACTIVE,SequenceState.TASK32_ACTIVE):
            self.mission_failure('MISSION_CHANGED_DURING_ACTIVE_TASK'); return 'ZERO_HOLD_FAULT'
        return 'REMAP'
    def tick(self,now,docking_finished=False):
        action='NONE'
        gps_fresh=self.position is not None and self.position_stamp is not None and now-self.position_stamp<=self.gps_max_age
        if not self.fcu_fresh or not gps_fresh:
            self.state=SequenceState.WAIT_FCU
            self.reason='waiting for FCU state and GPS' if not self.fcu_fresh and not gps_fresh else 'waiting for fresh FCU state' if not self.fcu_fresh else 'waiting for fresh GPS'
            return SequenceDecision(self.state,reason=self.reason)
        if not self.mission_fresh and self.state not in (SequenceState.TASK31_ACTIVE,SequenceState.TASK32_ACTIVE):
            self.state=SequenceState.WAIT_MISSION_REFRESH; self.selected='none'; self.reason='waiting for fresh mission pull'; return SequenceDecision(self.state,reason=self.reason)
        if self.state in (SequenceState.BOOT,SequenceState.WAIT_FCU,SequenceState.WAIT_MISSION_REFRESH,SequenceState.STANDBY):
            task,why=self.infer_context(); self.selected=task; self.reason=why
            self.state=SequenceState.TASK31_CONTEXT if task=='31' else SequenceState.TASK32_CONTEXT if task=='32' else SequenceState.STANDBY
        if self.state==SequenceState.INTER_TASK_STANDBY:
            if self._near('GPS10',self.start_radius): self.selected='32'; self.reason='position near GPS10'; self.state=SequenceState.TASK32_CONTEXT
            else:return SequenceDecision(self.state,'none','legal inter-task manual reposition')
        if self.state==SequenceState.TASK31_CONTEXT:
            self.selected='31'
            if self.mode=='MANUAL': action='PREPARE_TASK31_MISSION'
            if self._auto_edge():self.state=SequenceState.AUTO_TO_GPS8; self.reason='AUTO confirmed toward GPS8'
        if self.state==SequenceState.AUTO_TO_GPS8:
            self.selected='31'
            if self.mode!='AUTO':self.state=SequenceState.TASK31_CONTEXT; self.reason='AUTO cancelled before GPS8'
            elif self._event('31','trigger',now) or self._near('GPS8',self.trigger_radius):
                self.state=SequenceState.TASK31_ACTIVE; action='REQUEST_GUIDED'; self.reason='fresh GPS8 trigger context'
        elif self.state==SequenceState.TASK32_CONTEXT:
            self.selected='32'
            if self.mode=='MANUAL': action='PREPARE_TASK32_MISSION'
            if self._auto_edge():self.state=SequenceState.AUTO_TO_GPS11; self.reason='AUTO confirmed toward GPS11'
        if self.state==SequenceState.AUTO_TO_GPS11:
            self.selected='32'
            if self.mode!='AUTO':self.state=SequenceState.TASK32_CONTEXT; self.reason='AUTO cancelled before GPS11'
            elif self._event('32','trigger',now) or self._near('GPS11',self.trigger_radius):
                self.state=SequenceState.TASK32_ACTIVE; action='REQUEST_GUIDED'; self.reason='fresh GPS11 trigger context'
        elif self.state==SequenceState.TASK31_ACTIVE and docking_finished:
            self.state=SequenceState.WAIT_WP9; action='PREPARE_GPS9_AND_AUTO'
        elif self.state==SequenceState.WAIT_WP9 and (self._event('31','finish',now) or self._near('GPS9',self.finish_radius)):
            self.state=SequenceState.HOLD_AT_WP9; action='ZERO_AND_HOLD'
        elif self.state==SequenceState.HOLD_AT_WP9:
            if self.mode=='HOLD':self.state=SequenceState.INTER_TASK_STANDBY; self.selected='none'; action='RELEASE_AUTHORITY'; self.reason='HOLD confirmed at GPS9'
        elif self.state==SequenceState.TASK32_ACTIVE and docking_finished:
            self.state=SequenceState.WAIT_WP12; action='PREPARE_GPS12_AND_AUTO'
        elif self.state==SequenceState.WAIT_WP12 and (self._event('32','finish',now) or self._near('GPS12',self.finish_radius)):
            self.state=SequenceState.HOLD_AT_WP12; action='ZERO_AND_HOLD'
        elif self.state==SequenceState.HOLD_AT_WP12:
            if self.mode=='HOLD':self.state=SequenceState.COMPLETE; action='RELEASE_AUTHORITY'; self.reason='HOLD confirmed at GPS12'
        mismatch=self.marker_mismatch()
        if mismatch: action='ZERO'; self.reason='CONTEXT_MISMATCH: marker family disagrees with physical/mission context'
        return SequenceDecision(self.state,self.selected,self.reason,action,mismatch)
