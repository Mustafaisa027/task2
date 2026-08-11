from gelidonya_task3_docking.task_sequence_supervisor import TaskSequenceSupervisor,GeoPoint,SequenceState

# Synthetic test field; deliberately unrelated to competition coordinates.
P={name:GeoPoint(45.0+i*.0001,12.0) for i,name in enumerate(('GPS7','GPS8','GPS9','GPS10','GPS11','GPS12'))}

def sup(mapping=True):return TaskSequenceSupervisor(P,8,6,6,mapping,event_max_age=2,family_frames=3)
def boot_at(name,mode='MANUAL',mapping=True):
    s=sup(mapping); s.update_fcu(mode); s.update_position(P[name].lat,P[name].lon,0); return s

def test_boot_near_gps7_task31_context():assert boot_at('GPS7').tick(0).state==SequenceState.TASK31_CONTEXT
def test_boot_near_gps10_task32_context():assert boot_at('GPS10').tick(0).state==SequenceState.TASK32_CONTEXT
def test_reboot_gps10_needs_no_task31_history():
    s=boot_at('GPS10'); d=s.tick(0); assert d.selected_task=='32' and not hasattr(s,'task31_complete')
def test_manual_gps7_no_movement():
    d=boot_at('GPS7').tick(0); assert d.action=='PREPARE_TASK31_MISSION' and d.state!=SequenceState.TASK31_ACTIVE
def test_manual_auto_edge_selects_task31_segment():
    s=boot_at('GPS7'); s.tick(0); s.update_fcu('AUTO'); d=s.tick(1); assert d.selected_task=='31' and d.state==SequenceState.AUTO_TO_GPS8
def test_task31_gps8_trigger():
    s=boot_at('GPS7'); s.tick(0); s.update_fcu('AUTO'); s.update_position(P['GPS8'].lat,P['GPS8'].lon,1); d=s.tick(1); assert d.state==SequenceState.TASK31_ACTIVE and d.action=='REQUEST_GUIDED'
def test_task31_gps9_hold_then_intertask():
    s=boot_at('GPS7'); s.state=SequenceState.WAIT_WP9; s.selected='31'; s.update_position(P['GPS9'].lat,P['GPS9'].lon,2); d=s.tick(2); assert d.state==SequenceState.HOLD_AT_WP9 and d.action=='ZERO_AND_HOLD'; assert s.tick(2.1).state==SequenceState.HOLD_AT_WP9; s.update_fcu('HOLD'); assert s.tick(2.2).state==SequenceState.INTER_TASK_STANDBY
def test_manual_between_tasks_legal():
    s=boot_at('GPS9'); s.state=SequenceState.INTER_TASK_STANDBY; d=s.tick(1); assert d.state==SequenceState.INTER_TASK_STANDBY and 'legal' in d.reason
def test_intertask_manual_does_not_block_task32():
    s=boot_at('GPS9'); s.state=SequenceState.INTER_TASK_STANDBY; s.tick(0); s.update_position(P['GPS10'].lat,P['GPS10'].lon,1); assert s.tick(1).state==SequenceState.TASK32_CONTEXT
def test_auto_gps10_permits_task32():
    s=boot_at('GPS10'); s.tick(0); s.update_fcu('AUTO'); d=s.tick(1); assert d.selected_task=='32'
def test_task32_gps11_trigger():
    s=boot_at('GPS10'); s.tick(0); s.update_fcu('AUTO'); s.update_position(P['GPS11'].lat,P['GPS11'].lon,1); assert s.tick(1).state==SequenceState.TASK32_ACTIVE
def test_task32_gps12_hold_complete():
    s=boot_at('GPS10'); s.state=SequenceState.WAIT_WP12; s.selected='32'; s.update_position(P['GPS12'].lat,P['GPS12'].lon,1); d=s.tick(1); assert d.action=='ZERO_AND_HOLD'; assert s.tick(1.1).state==SequenceState.HOLD_AT_WP12; s.update_fcu('HOLD'); assert s.tick(1.2).state==SequenceState.COMPLETE
def test_wrong_family_context_mismatch():
    s=boot_at('GPS10'); s.tick(0); [s.update_marker_family('berth') for _ in range(3)]; d=s.tick(1); assert d.context_mismatch and d.action=='ZERO'
def test_stale_reached_ignored():
    s=boot_at('GPS7'); s.tick(0); s.update_fcu('AUTO'); s.update_reached(2,0); s.update_position(P['GPS7'].lat,P['GPS7'].lon,10); d=s.tick(10); assert d.state==SequenceState.AUTO_TO_GPS8
def test_ambiguous_location_standby():
    s=sup(); s.update_fcu('MANUAL'); s.update_position(63.0,10.0,0); assert s.tick(0).state==SequenceState.STANDBY
def test_wait_fcu_reason_identifies_each_stale_input():
    s=sup(); assert s.tick(0).reason=='waiting for FCU state and GPS'
    s.update_fcu('HOLD'); assert s.tick(0).reason=='waiting for fresh GPS'
    s.update_position(63.,10.,0); s.update_fcu('HOLD',fresh=False); assert s.tick(0).reason=='waiting for fresh FCU state'
def test_unconfirmed_mapping_blocks_real_actuation():assert not boot_at('GPS7',mapping=False).real_actuation_context_valid
def test_set_current_failure_prevents_auto():
    s=boot_at('GPS7'); s.state=SequenceState.WAIT_WP9; s.mission_failure('set-current rejected'); assert s.state==SequenceState.FAILSAFE
