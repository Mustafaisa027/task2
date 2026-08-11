from gelidonya_task3_docking.mission_resolver import MissionResolver,MissionItem
from gelidonya_task3_docking.task_sequence_supervisor import TaskSequenceSupervisor,SequenceState
from gelidonya_task3_docking.rover_interface import MissionInterface

def item(seq,lat,lon,command=16):return MissionItem(seq,3,command,False,True,0.,0.,0.,0.,lat,lon,0.)
def six(base=63.,seqs=(0,1,2,3,4,5)):
    return [item(seq,base+i*.001,10.+i*.001) for i,seq in enumerate(seqs)]

def test_new_values_replace_old_and_old_never_used():
    r=MissionResolver(); a=r.resolve(six(63.)); b=r.resolve(six(64.)); assert b.roles['GPS7'].latitude==64. and b.roles['GPS7'].latitude!=a.roles['GPS7'].latitude and r.current is b
def test_coordinate_change_new_generation():
    r=MissionResolver(); a=r.resolve(six()); b=r.resolve(six(64.)); assert b.generation==a.generation+1 and b.mission_hash!=a.mission_hash
def test_sparse_real_sequences_map_by_nav_order():
    r=MissionResolver(); s=r.resolve(six(seqs=(3,4,7,9,10,13))); assert [s.roles[x].seq for x in ('GPS7','GPS8','GPS9','GPS10','GPS11','GPS12')]==[3,4,7,9,10,13]
def test_logical_trigger_real_sequences():
    s=MissionResolver().resolve(six(seqs=(3,4,7,9,10,13))); assert s.roles['GPS8'].seq==4 and s.roles['GPS11'].seq==10
def test_mission_interface_uses_resolved_not_fixed_seq():
    class Fake(MissionInterface):
        def __init__(self):self.called=None
        def set_current(self,seq):self.called=seq; return True
    snap=MissionResolver().resolve(six(seqs=(3,4,7,9,10,13))); f=Fake(); assert f.set_current_role(snap,'GPS9') and f.called==7
def test_ambiguous_and_seven_nav_rejected():
    r=MissionResolver(); assert not r.resolve(six()[:5]).valid; assert 'MISSION_MAPPING_INVALID' in r.current.reason; assert not r.resolve(six()+[item(8,70,11)]).valid
def test_live_materialized_home_plus_six_nav_maps_task_roles():
    home=MissionItem(0,0,16,False,True,0.,0.,0.,0.,63.4424,10.4261,7.9)
    class WaypointList:pass
    msg=WaypointList(); msg.waypoints=[]
    for row in [home]+six(seqs=(1,2,3,4,5,6)):
        class Waypoint:pass
        waypoint=Waypoint(); waypoint.frame=row.frame; waypoint.command=row.command; waypoint.is_current=row.current; waypoint.autocontinue=row.autocontinue
        waypoint.param1=row.param1; waypoint.param2=row.param2; waypoint.param3=row.param3; waypoint.param4=row.param4
        waypoint.x_lat=row.latitude; waypoint.y_long=row.longitude; waypoint.z_alt=row.altitude; msg.waypoints.append(waypoint)
    snap=MissionResolver().resolve_waypoint_list(msg)
    assert snap.valid and snap.home_detected and snap.placeholder_count==1 and snap.navigable_count==6
    assert [snap.roles[name].seq for name in ('GPS7','GPS8','GPS9','GPS10','GPS11','GPS12')]==[1,2,3,4,5,6]
def live_msg(rows):
    class WaypointList:pass
    msg=WaypointList(); msg.waypoints=[]
    for row in rows:
        class Waypoint:pass
        waypoint=Waypoint(); waypoint.frame=row.frame; waypoint.command=row.command; waypoint.is_current=row.current; waypoint.autocontinue=row.autocontinue
        waypoint.param1=row.param1; waypoint.param2=row.param2; waypoint.param3=row.param3; waypoint.param4=row.param4
        waypoint.x_lat=row.latitude; waypoint.y_long=row.longitude; waypoint.z_alt=row.altitude; msg.waypoints.append(waypoint)
    return msg
def materialized_home(lat=63.4424,lon=10.4261):return MissionItem(0,0,16,False,True,0.,0.,0.,0.,lat,lon,7.9)
def test_live_home_plus_five_nav_fails_closed_without_role_shift():
    snap=MissionResolver().resolve_waypoint_list(live_msg([materialized_home()]+six(seqs=(1,2,3,4,5))[:5]))
    assert not snap.valid and snap.home_detected and snap.placeholder_count==1 and snap.navigable_count==5 and not snap.roles
def test_live_home_plus_seven_nav_fails_closed_without_role_shift():
    rows=six(seqs=(1,2,3,4,5,6))+[item(7,64.,11.)]
    snap=MissionResolver().resolve_waypoint_list(live_msg([materialized_home()]+rows))
    assert not snap.valid and snap.home_detected and snap.placeholder_count==1 and snap.navigable_count==7 and not snap.roles
def test_live_exactly_six_nav_without_recognizable_home_uses_explicit_nav_order_policy():
    snap=MissionResolver().resolve_waypoint_list(live_msg(six(seqs=(10,11,12,13,14,15))))
    assert snap.valid and not snap.home_detected and snap.placeholder_count==0
    assert [snap.roles[name].seq for name in ('GPS7','GPS8','GPS9','GPS10','GPS11','GPS12')]==[0,1,2,3,4,5]
def test_materialized_home_coordinate_changes_do_not_change_task_hash_or_generation():
    resolver=MissionResolver(); task_rows=six(seqs=(1,2,3,4,5,6))
    first=resolver.resolve_waypoint_list(live_msg([materialized_home(63.,10.)]+task_rows))
    second=resolver.resolve_waypoint_list(live_msg([materialized_home(64.,11.)]+task_rows))
    assert first.valid and second.valid and second.mission_hash==first.mission_hash and second.generation==first.generation
def test_non_nav_commands_preserve_real_indices():
    rows=[]
    for seq in range(14):rows.append(item(seq,0,0,command=22))
    for seq,i in zip((3,4,7,9,10,13),range(6)):rows[seq]=item(seq,63+i*.001,10+i*.001)
    s=MissionResolver().resolve(rows); assert s.valid and s.roles['GPS12'].seq==13
def test_passive_states_safely_remap():
    for state in (SequenceState.STANDBY,SequenceState.INTER_TASK_STANDBY):
        q=TaskSequenceSupervisor(); q.state=state; r=MissionResolver(); q.update_mission(r.resolve(six())); old=q.points['GPS8']; assert q.handle_mission_change()=='REMAP'; q.update_mission(r.resolve(six(64.))); assert q.points['GPS8']!=old
def test_active_changes_fault_both_tasks():
    for state in (SequenceState.TASK31_ACTIVE,SequenceState.TASK32_ACTIVE):
        q=TaskSequenceSupervisor(); q.state=state; assert q.handle_mission_change()=='ZERO_HOLD_FAULT'; assert q.state==SequenceState.FAILSAFE and q.reason=='MISSION_CHANGED_DURING_ACTIVE_TASK'
def test_reboot_uses_fresh_fcu_snapshot():
    q=TaskSequenceSupervisor(); snap=MissionResolver().resolve(six(65.)); q.update_mission(snap); assert q.points['GPS10'].lat==snap.roles['GPS10'].latitude

def test_invalid_live_mission_cannot_enter_either_active_docking_state():
    for nav_count in (5,7):
        rows=six(seqs=(1,2,3,4,5,6))[:nav_count]
        if nav_count==7:rows.append(item(7,70.,11.))
        snapshot=MissionResolver().resolve_waypoint_list(live_msg([materialized_home()]+rows))
        supervisor=TaskSequenceSupervisor()
        assert not supervisor.update_mission(snapshot)
        supervisor.update_fcu('AUTO',True); supervisor.update_position(45.,12.,0.)
        decision=supervisor.tick(0.)
        assert decision.state not in (SequenceState.TASK31_ACTIVE,SequenceState.TASK32_ACTIVE)
        assert decision.selected_task=='none'
        assert not supervisor.mapping_confirmed

def test_valid_live_six_nav_uses_actual_role_position_for_context():
    snapshot=MissionResolver().resolve_waypoint_list(
        live_msg([materialized_home()]+six(base=45.,seqs=(1,2,3,4,5,6))))
    supervisor=TaskSequenceSupervisor()
    assert supervisor.update_mission(snapshot)
    supervisor.update_fcu('MANUAL',True)
    gps7=snapshot.roles['GPS7']; supervisor.update_position(gps7.latitude,gps7.longitude,0.)
    decision=supervisor.tick(0.)
    assert decision.state==SequenceState.TASK31_CONTEXT
    assert decision.selected_task=='31'
