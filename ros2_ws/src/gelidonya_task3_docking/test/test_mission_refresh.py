from gelidonya_task3_docking.mission_refresh import MissionRefreshGate,RefreshState
from gelidonya_task3_docking.mission_resolver import MissionResolver,MissionItem
from gelidonya_task3_docking.task_sequence_supervisor import TaskSequenceSupervisor,SequenceState,GeoPoint
from gelidonya_task3_docking.rover_interface import MissionInterface

def items(base=45.):return [MissionItem(i,3,16,i==0,True,0.,0.,0.,0.,base+i*.001,12.,0.) for i in range(6)]

def test_live_index_zero_not_blindly_dropped():
    s=MissionResolver().resolve(items(),'live_fcu'); assert s.valid and s.roles['GPS7'].seq==0 and not s.home_detected
def test_successful_pull_plus_snapshot_marks_fresh():
    g=MissionRefreshGate(); snap=MissionResolver().resolve(items()); g.request(1); assert g.waypoint(snap,1.1) is None; assert g.pull_result(True,1.2) is snap and g.state==RefreshState.FRESH
def test_failed_pull_blocks_context():
    g=MissionRefreshGate(); g.request(0); g.pull_result(False,.1); q=TaskSequenceSupervisor(); q.update_fcu('MANUAL'); q.update_position(45.,12.,.1); q.set_mission_fresh(g.authoritative_fresh(.1)); assert q.tick(.1).state==SequenceState.WAIT_MISSION_REFRESH
def test_old_waypoint_before_pull_not_authoritative():
    g=MissionRefreshGate(); snap=MissionResolver().resolve(items()); assert g.waypoint(snap,0) is None; g.request(1); assert g.pull_result(True,1.1) is None and g.state==RefreshState.WAITING
def test_changed_after_pull_generation_and_same_does_not_increment():
    r=MissionResolver(); a=r.resolve(items()); same=r.resolve(items()); changed=r.resolve(items(46.)); assert same.generation==a.generation and changed.generation==a.generation+1
def test_progress_current_flag_does_not_change_hash():
    r=MissionResolver(); a=r.resolve(items()); moved=[MissionItem(x.seq,x.frame,x.command,not x.current,x.autocontinue,x.param1,x.param2,x.param3,x.param4,x.latitude,x.longitude,x.altitude) for x in items()]; assert r.resolve(moved).mission_hash==a.mission_hash
def test_passive_refresh_accepts_new_snapshot():
    q=TaskSequenceSupervisor(); q.state=SequenceState.STANDBY; r=MissionResolver(); q.update_mission(r.resolve(items())); old=q.points['GPS8']; q.update_mission(r.resolve(items(46.))); assert q.points['GPS8']!=old
def test_stale_snapshot_blocks_new_task_start():
    g=MissionRefreshGate(max_age=1); snap=MissionResolver().resolve(items()); g.request(0); g.waypoint(snap,.1); g.pull_result(True,.2); g.tick(2)
    q=TaskSequenceSupervisor(); q.update_mission(snap); q.set_mission_fresh(g.authoritative_fresh(2)); q.update_fcu('AUTO'); q.update_position(q.points['GPS8'].lat,q.points['GPS8'].lon,2); assert q.tick(2).state==SequenceState.WAIT_MISSION_REFRESH
def test_set_current_refuses_old_generation_role():
    class Fake(MissionInterface):
        def __init__(self):self.called=False; self.last_success=None; self.last_reason=''
        def set_current(self,seq):self.called=True; return True
    snap=MissionResolver().resolve(items()); f=Fake(); assert not f.set_current_role(snap,'GPS8',snap.generation+1); assert not f.called and f.last_reason=='STALE_MISSION_ROLE'
