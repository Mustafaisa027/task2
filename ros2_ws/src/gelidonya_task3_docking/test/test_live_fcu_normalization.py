from types import SimpleNamespace
from gelidonya_task3_docking.mission_resolver import MissionResolver

def waypoint(frame,lat,lon,alt,command=16):
    return SimpleNamespace(frame=frame,command=command,is_current=False,autocontinue=True,
        param1=0.,param2=0.,param3=0.,param4=0.,x_lat=lat,y_long=lon,z_alt=alt)

def waypoint_list(rows):return SimpleNamespace(waypoints=rows,current_seq=0)

def synthetic_live_mission():
    # Deliberately synthetic test-only positions.
    return waypoint_list([
        waypoint(0,0.,0.,0.),
        waypoint(3,45.001,12.001,100.), waypoint(3,45.002,12.002,100.),
        waypoint(3,45.003,12.003,100.), waypoint(3,45.004,12.004,100.),
        waypoint(3,45.005,12.005,100.), waypoint(3,45.006,12.006,100.),
    ])

def test_real_observed_live_fcu_normalizes_placeholder():
    snapshot=MissionResolver().resolve_waypoint_list(synthetic_live_mission())
    assert snapshot.valid
    assert snapshot.received_count==7
    assert snapshot.placeholder_count==1
    assert snapshot.navigable_count==6
    assert [x.seq for x in snapshot.navigable_waypoints]==[1,2,3,4,5,6]
    assert all(not (x.latitude==0 and x.longitude==0 and x.altitude==0) for x in snapshot.navigable_waypoints)

def test_valid_geographic_sequence_zero_remains_navigable():
    rows=synthetic_live_mission().waypoints[1:]
    snapshot=MissionResolver().resolve_waypoint_list(waypoint_list(rows))
    assert snapshot.valid and snapshot.placeholder_count==0
    assert snapshot.navigable_waypoints[0].seq==0
    assert snapshot.navigable_waypoints[0].latitude!=0

def test_home_signature_not_removed_from_middle_of_mission():
    rows=synthetic_live_mission().waypoints[1:]
    rows.insert(3,waypoint(0,0.,0.,0.))
    snapshot=MissionResolver().resolve_waypoint_list(waypoint_list(rows))
    assert not snapshot.valid and snapshot.home_count==0 and snapshot.navigable_count==7

def test_five_navigable_is_invalid():
    rows=synthetic_live_mission().waypoints[:6]
    snapshot=MissionResolver().resolve_waypoint_list(waypoint_list(rows))
    assert not snapshot.valid and snapshot.navigable_count==5
    assert snapshot.reason.startswith('MISSION_MAPPING_INVALID')

def test_seven_navigable_is_invalid_and_never_truncated():
    rows=synthetic_live_mission().waypoints+[waypoint(3,46.,13.,100.)]
    snapshot=MissionResolver().resolve_waypoint_list(waypoint_list(rows))
    assert not snapshot.valid and snapshot.navigable_count==7
    assert len(snapshot.navigable_waypoints)==7
    assert snapshot.reason.startswith('MISSION_MAPPING_INVALID')

def test_live_hash_generation_change_and_stability():
    resolver=MissionResolver(); first=resolver.resolve_waypoint_list(synthetic_live_mission())
    same=resolver.resolve_waypoint_list(synthetic_live_mission())
    changed=synthetic_live_mission(); changed.waypoints[2].x_lat+=.00001
    updated=resolver.resolve_waypoint_list(changed)
    assert same.generation==first.generation and same.mission_hash==first.mission_hash
    assert updated.generation==first.generation+1 and updated.mission_hash!=first.mission_hash
