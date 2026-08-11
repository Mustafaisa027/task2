import os
import math
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String,Bool,Float32,Float64,Int32
from geometry_msgs.msg import PoseStamped,Twist,TwistStamped
from sensor_msgs.msg import NavSatFix
from std_srvs.srv import Trigger
from mavros_msgs.msg import WaypointReached,WaypointList
from gelidonya_task3_interfaces.msg import MarkerObservation
from .targeting import TemporalLock,resolve_berth,resolve_parallel
from .state_machine import StateMachine,Task31,Task32,Task31BerthSelector,Task31GeometryGate,Task31AlignmentGate,acquire_task31_berth
from .controller import Command,DockingController
from .rover_interface import MavrosRoverInterface,MissionInterface,ros_command_to_body_ned
from .task_sequence_supervisor import TaskSequenceSupervisor,GeoPoint,SequenceState
from .mission_resolver import MissionResolver
from .mission_refresh import MissionRefreshGate,RefreshState
from .geometry import Task31BerthEstimator
from .align_normal_preview import AlignNormalPreviewLaw
from .production_safety import ModeTransitionHandshake,evaluate_actuation_gate,motion_state_allowed
from .production_control import ConsecutiveCondition,center_berth_command,normal_approach_command,final_approach_command,exit_command
from .final_clearance import ClearanceEstimate
from .parallel_geometry import Task32ParallelEstimator,select_parallel_heading,wrap_pi

class DockingNode(Node):
    def __init__(self):
        super().__init__('task3_docking')
        defaults={'actuation_enabled':False,'task_mode':'idle','confirmation_frames':5,'target_lost_soft_timeout':.5,'target_lost_hard_timeout':2.,'berth_lock_timeout_sec':1.5,'berth_estimate_obs_timeout_sec':.75,'berth_estimate_pair_max_skew_sec':.20,'berth_geometry_confirmation_frames':5,'normal_align_yaw_kp':.8,'normal_align_yaw_deadband_rad':.05,'normal_align_preview_max_yaw_rate_radps':.20,'normal_align_confirmation_frames':5,'normal_align_complete_tolerance_rad':.05,'mode_confirmation_timeout_sec':3.0,'mode_request_retry_sec':.75,'sensor_timeout_sec':1.0,'wall_clearance_timeout_sec':.75,'normal_center_confirmation_frames':5,'normal_center_lateral_tolerance_m':.15,'normal_center_yaw_tolerance_rad':.08,'normal_final_entry_clearance_m':1.0,'normal_final_bow_clearance_m':.40,'normal_final_clearance_tolerance_m':.08,'normal_docked_speed_tolerance_mps':.05,'normal_docked_yaw_tolerance_rad':.08,'normal_docked_lateral_tolerance_m':.15,'normal_docked_confirmation_frames':5,'normal_exit_clearance_m':1.50,'normal_exit_min_time_sec':1.0,'parallel_estimate_confirmation_frames':5,'parallel_turn_policy':'toward_gps12','parallel_staging_bow_clearance_m':1.0,'parallel_staging_tolerance_m':.12,'parallel_target_normal_distance_m':1.525,'parallel_normal_tolerance_m':.20,'parallel_along_tolerance_m':.30,'parallel_heading_tolerance_rad':.08,'parallel_heading_confirmation_frames':5,'parallel_docked_confirmation_frames':5,'parallel_exit_clearance_m':1.5,'mavros_connection_timeout':1.,'control_loop_timeout':.3,'max_approach_speed_mps':.35,'max_final_speed_mps':.15,'max_reverse_speed_mps':.25,'max_yaw_rate_radps':.35,'max_surge_accel_mps2':.2,'max_yaw_accel_radps2':.3,'command_deadband':.01,'task31_hold_sec':10.,'task32_hold_sec':5.,
          'mission.mapping_mode':'nav_order','mission.expected_task3_nav_waypoints':6,'mission.passive_refresh_period_sec':5.,'mission.max_snapshot_age_sec':10.,'mission.pull_timeout_sec':4.,
          'sequence.start_context_radius_m':18.,'sequence.trigger_radius_m':12.,'sequence.finish_radius_m':12.,'sequence.mission_event_max_age_sec':3.,'sequence.aruco_family_confirmation_frames':3,'sequence.gps_max_age_sec':2.,
          'mavros_state_topic':'/mavros/state','mavros_setpoint_topic':'/mavros/setpoint_raw/local','mavros_set_mode_service':'/mavros/set_mode','mission_reached_topic':'/mavros/mission/reached','mission_waypoints_topic':'/mavros/mission/waypoints','global_position_topic':'/mavros/global_position/global','mission_set_current_service':'/mavros/mission/set_current','mission_pull_service':'/mavros/mission/pull'}
        for k,v in defaults.items():self.declare_parameter(k,v)
        p=lambda n:self.get_parameter(n).value; self.task_mode=p('task_mode')
        self.sequence=TaskSequenceSupervisor(None,p('sequence.start_context_radius_m'),p('sequence.trigger_radius_m'),p('sequence.finish_radius_m'),False,None,p('sequence.mission_event_max_age_sec'),p('sequence.aruco_family_confirmation_frames'),p('sequence.gps_max_age_sec'))
        self.mission_source='live_fcu'; self.resolver=MissionResolver(p('mission.mapping_mode'),p('mission.expected_task3_nav_waypoints')); self.snapshot=None; self.refresh=MissionRefreshGate(p('mission.pull_timeout_sec'),p('mission.max_snapshot_age_sec')); self.refresh_period=p('mission.passive_refresh_period_sec'); self.last_refresh_request=None; self.seen_pull_serial=0
        self.actuation_requested=bool(p('actuation_enabled'))
        self.environment_actuation=os.environ.get('TASK3_ACTUATION','0')=='1'; effective_actuation=bool(self.environment_actuation and self.actuation_requested); self.effective_actuation=effective_actuation
        self.lock=TemporalLock(p('confirmation_frames'),p('target_lost_soft_timeout'),p('target_lost_hard_timeout')); self.berth_selector=Task31BerthSelector(p('berth_lock_timeout_sec')); self.berth_estimator=Task31BerthEstimator(p('berth_estimate_obs_timeout_sec'),p('berth_estimate_pair_max_skew_sec')); self.parallel_estimator=Task32ParallelEstimator(); self.berth_geometry_gate=Task31GeometryGate(p('berth_geometry_confirmation_frames')); self.align_preview=AlignNormalPreviewLaw(p('normal_align_yaw_kp'),p('normal_align_yaw_deadband_rad'),p('normal_align_preview_max_yaw_rate_radps')); self.alignment_gate=Task31AlignmentGate(p('normal_align_confirmation_frames'),p('normal_align_complete_tolerance_rad')); self.mode_handshake=ModeTransitionHandshake(p('mode_confirmation_timeout_sec'),p('mode_request_retry_sec')); self.center_gate=ConsecutiveCondition(p('normal_center_confirmation_frames')); self.docked_gate=ConsecutiveCondition(p('normal_docked_confirmation_frames')); self.parallel_lock_gate=ConsecutiveCondition(p('parallel_estimate_confirmation_frames')); self.parallel_heading_gate=ConsecutiveCondition(p('parallel_heading_confirmation_frames')); self.parallel_docked_gate=ConsecutiveCondition(p('parallel_docked_confirmation_frames')); self._last_berth_reason=self.berth_selector.reason; self._last_geometry_reason=self.berth_geometry_gate.reason; self._last_alignment_reason=self.alignment_gate.reason; self._last_align_preview_reason=None; self.ids=set(); self.last_obs=None; self.last_sensor_time=None; self.mode='31' if self.task_mode=='normal' else '32'; self.sm=StateMachine(self.mode,p('task31_hold_sec'),p('task32_hold_sec'))
        self.ctrl=DockingController(p('max_approach_speed_mps'),p('max_final_speed_mps'),p('max_reverse_speed_mps'),p('max_yaw_rate_radps'),p('max_surge_accel_mps2'),p('max_yaw_accel_radps2'),p('command_deadband'))
        self.rover=MavrosRoverInterface(self,p('mavros_setpoint_topic'),p('mavros_state_topic'),p('mavros_set_mode_service'),effective_actuation); self.mission=MissionInterface(self,p('mission_set_current_service'),p('mission_pull_service'))
        self.current_seq=-1; self.prepared_seq=None; self.pending_auto=None; self.pending_auto_started=None; self.docking_finished=False; self.mission_change_latched=False; self.clearance=ClearanceEstimate(False,'never received'); self.clearance_received=None; self.speed_mps=float('inf'); self.heading_deg=None; self.heading_received=None; self.gps_received_time=None; self.gps_fix_valid=False; self.parallel_target_heading=None; self.parallel_turn_direction='none'; self.motion_started=None; self.required_data_loss_since=None; self.failsafe_latched=False; self.last_actuation_reason='boot passive'; self.mode_result_handled=False
        self._publish_status()
        self.create_subscription(MarkerObservation,'/task3/marker_observation',self.obs,20); self.create_subscription(String,'/task3/empty_berth_locked',self.empty_berth_lock,10); self.create_subscription(Bool,'/task3/wall_clearance_valid',self.wall_valid,10); self.create_subscription(Float32,'/task3/wall_distance_base_m',self.wall_distance,10); self.create_subscription(Float32,'/task3/bow_wall_clearance_m',self.bow_clearance,10); self.create_subscription(String,'/task3/wall_clearance_reason',self.wall_reason,10); self.create_subscription(TwistStamped,'/mavros/local_position/velocity_body',self.velocity,qos_profile_sensor_data); self.create_subscription(Float64,'/mavros/global_position/compass_hdg',self.heading,qos_profile_sensor_data); self.create_subscription(WaypointReached,p('mission_reached_topic'),self.wp,10); self.create_subscription(WaypointList,p('mission_waypoints_topic'),self.waypoints,10); self.create_subscription(NavSatFix,p('global_position_topic'),self.gps,qos_profile_sensor_data)
        for n,cb in [('start_normal',self.start31),('start_parallel',self.start32),('abort',self.abort),('reset',self.reset)]:self.create_service(Trigger,'/task3/'+n,cb)
        self.timer=self.create_timer(.1,self.tick); self._last_state=self.sm.state; self._last_sequence=self.sequence.state
    def _publish_status(self):
        self.state_pub=self.create_publisher(String,'/task3/state',10); self.lock_pub=self.create_publisher(Bool,'/task3/target_locked',10); self.berth_selected_pub=self.create_publisher(String,'/task3/selected_berth',10); self.berth_estimate_valid_pub=self.create_publisher(Bool,'/task3/berth_estimate_valid',10); self.berth_estimate_reason_pub=self.create_publisher(String,'/task3/berth_estimate_reason',10); self.berth_geometry_count_pub=self.create_publisher(Int32,'/task3/berth_geometry_confirmation_count',10); self.berth_geometry_ready_pub=self.create_publisher(Bool,'/task3/berth_geometry_ready',10); self.align_preview_valid_pub=self.create_publisher(Bool,'/task3/align_normal_preview_valid',10); self.align_preview_reason_pub=self.create_publisher(String,'/task3/align_normal_preview_reason',10); self.alignment_count_pub=self.create_publisher(Int32,'/task3/normal_alignment_confirmation_count',10); self.alignment_ready_pub=self.create_publisher(Bool,'/task3/normal_alignment_ready',10); self.alignment_reason_pub=self.create_publisher(String,'/task3/normal_alignment_reason',10); self.dist_pub=self.create_publisher(Float32,'/task3/dock_distance',10); self.lat_pub=self.create_publisher(Float32,'/task3/lateral_error',10); self.yaw_pub=self.create_publisher(Float32,'/task3/yaw_error',10); self.cmd_pub=self.create_publisher(Twist,'/task3/cmd_debug',10); self.fail_pub=self.create_publisher(String,'/task3/failsafe_reason',10); self.pose_pub=self.create_publisher(PoseStamped,'/task3/target_pose',10)
        self.seq_pub=self.create_publisher(String,'/task3/sequence_state',10); self.selected_pub=self.create_publisher(String,'/task3/selected_task',10); self.reason_pub=self.create_publisher(String,'/task3/context_reason',10); self.wpctx_pub=self.create_publisher(String,'/task3/current_waypoint_context',10); self.d31_pub=self.create_publisher(Float32,'/task3/distance_to_task31_trigger',10); self.d32_pub=self.create_publisher(Float32,'/task3/distance_to_task32_trigger',10); self.mapping_pub=self.create_publisher(Bool,'/task3/mission_mapping_valid',10); self.mismatch_pub=self.create_publisher(Bool,'/task3/context_mismatch',10)
        self.msource_pub=self.create_publisher(String,'/task3/mission_source',10); self.mhash_pub=self.create_publisher(String,'/task3/mission_hash',10); self.mgen_pub=self.create_publisher(String,'/task3/mission_generation',10); self.mvalid_pub=self.create_publisher(Bool,'/task3/mission_valid',10); self.mreason_pub=self.create_publisher(String,'/task3/mission_mapping_reason',10)
        self.mrefresh_pub=self.create_publisher(String,'/task3/mission_refresh_state',10); self.mage_pub=self.create_publisher(Float32,'/task3/mission_snapshot_age',10); self.mpull_pub=self.create_publisher(Bool,'/task3/mission_pull_success',10); self.mhome_pub=self.create_publisher(Bool,'/task3/mission_home_detected',10)
        self.mreceived_pub=self.create_publisher(Int32,'/task3/mission_received_count',10); self.mnav_pub=self.create_publisher(Int32,'/task3/mission_navigable_count',10); self.mhome_count_pub=self.create_publisher(Int32,'/task3/mission_home_count',10); self.mroles_pub=self.create_publisher(String,'/task3/mission_role_mapping',10)
        self.mavcmd_pub=self.create_publisher(Twist,'/task3/mavros_cmd_debug',10); self.actuation_gate_pub=self.create_publisher(Bool,'/task3/actuation_gate',10); self.actuation_reason_pub=self.create_publisher(String,'/task3/actuation_gate_reason',10); self.requested_mode_pub=self.create_publisher(String,'/task3/requested_mode',10); self.mode_state_pub=self.create_publisher(String,'/task3/mode_transition_state',10); self.mode_purpose_pub=self.create_publisher(String,'/task3/mode_transition_purpose',10); self.mode_age_pub=self.create_publisher(Float32,'/task3/mode_transition_age_sec',10); self.failsafe_latch_pub=self.create_publisher(Bool,'/task3/failsafe_latched',10)
        self.parallel_valid_pub=self.create_publisher(Bool,'/task3/parallel_estimate_valid',10); self.parallel_reason_pub=self.create_publisher(String,'/task3/parallel_estimate_reason',10); self.parallel_normal_pub=self.create_publisher(Float32,'/task3/parallel_normal_distance',10); self.parallel_along_pub=self.create_publisher(Float32,'/task3/parallel_along_error',10); self.parallel_heading_error_pub=self.create_publisher(Float32,'/task3/parallel_heading_error',10); self.parallel_target_heading_pub=self.create_publisher(Float32,'/task3/parallel_target_heading',10); self.parallel_turn_pub=self.create_publisher(String,'/task3/parallel_turn_direction',10)
        self.docked_count_pub=self.create_publisher(Int32,'/task3/docked_confirmation_count',10); self.hold_elapsed_pub=self.create_publisher(Float32,'/task3/hold_elapsed_sec',10); self.exit_clearance_pub=self.create_publisher(Float32,'/task3/exit_clearance_m',10)
        self.fcu_received_pub=self.create_publisher(Bool,'/task3/fcu_state_received',10); self.fcu_age_pub=self.create_publisher(Float32,'/task3/fcu_state_age_sec',10); self.fcu_connected_pub=self.create_publisher(Bool,'/task3/fcu_connected',10)
        self.gps_received_pub=self.create_publisher(Bool,'/task3/gps_received',10); self.gps_age_pub=self.create_publisher(Float32,'/task3/gps_age_sec',10); self.gps_valid_pub=self.create_publisher(Bool,'/task3/gps_fix_valid',10)
    def now(self):return self.get_clock().now().nanoseconds/1e9
    def gps(self,m):
        now=self.now(); self.gps_received_time=now
        self.gps_fix_valid=bool(m.status.status>=0 and math.isfinite(m.latitude) and math.isfinite(m.longitude))
        if self.gps_fix_valid:self.sequence.update_position(m.latitude,m.longitude,now)
    def velocity(self,m):self.speed_mps=(m.twist.linear.x**2+m.twist.linear.y**2)**.5
    def heading(self,m):self.heading_deg=float(m.data); self.heading_received=self.now()
    def wall_valid(self,m):self.clearance=ClearanceEstimate(bool(m.data),self.clearance.reason,self.clearance.wall_distance_base_m,self.clearance.bow_clearance_m,self.now()); self.clearance_received=self.now()
    def wall_reason(self,m):self.clearance=ClearanceEstimate(self.clearance.valid,m.data,self.clearance.wall_distance_base_m,self.clearance.bow_clearance_m,self.clearance.stamp)
    def wall_distance(self,m):self.clearance=ClearanceEstimate(self.clearance.valid,self.clearance.reason,float(m.data),self.clearance.bow_clearance_m,self.clearance.stamp)
    def bow_clearance(self,m):self.clearance=ClearanceEstimate(self.clearance.valid,self.clearance.reason,self.clearance.wall_distance_base_m,float(m.data),self.clearance.stamp)
    def waypoints(self,m):
        self.current_seq=int(m.current_seq); self.sequence.update_current_seq(m.current_seq)
        new=self.resolver.resolve_waypoint_list(m); changed=self.snapshot is not None and new.mission_hash!=self.snapshot.mission_hash
        if self.sequence.state in (SequenceState.TASK31_ACTIVE,SequenceState.TASK32_ACTIVE):
            if changed:self._process_snapshot(new,True)
            return
        accepted=self.refresh.waypoint(new,self.now())
        if accepted:self._process_snapshot(accepted)
    def _process_snapshot(self,new,changed=None):
        changed=(self.snapshot is not None and new.mission_hash!=self.snapshot.mission_hash) if changed is None else changed
        if self.mission_change_latched:self.snapshot=new; return
        if changed and self.sequence.handle_mission_change()=='ZERO_HOLD_FAULT':
            self.mission_change_latched=True; self.failsafe_latched=True; self._publish_zero();
            if self.effective_actuation:self.mode_handshake.begin('HOLD','MISSION_MUTATION_HOLD',self.now()); self.mode_result_handled=False
            else:self.rover.release_authority()
            self.snapshot=new; return
        self._accept_snapshot(new)
    def _accept_snapshot(self,snapshot):
        changed=self.snapshot is None or snapshot.mission_hash!=self.snapshot.mission_hash; self.snapshot=snapshot; self.sequence.update_mission(snapshot)
        if changed:
            self.prepared_seq=None
        self.get_logger().info(f'MISSION GENERATION {snapshot.generation} ACCEPTED source={snapshot.source} hash={snapshot.mission_hash} valid={snapshot.valid}: {snapshot.reason}')
        for name,role in snapshot.roles.items():self.get_logger().info(f'{name} -> FCU seq {role.seq}')
    def _publish_zero(self):
        self.ctrl.prev=Command(); self.rover.command(0.,0.); t=Twist(); t.linear.x=0.; t.linear.y=0.; t.angular.z=0.; self.cmd_pub.publish(t)
    def wp(self,m):self.sequence.update_reached(m.wp_seq,self.now())
    def obs(self,m):
        self.ids.add(m.marker_id); self.last_obs=self.now(); self.last_sensor_time=self.last_obs; self.sequence.update_marker_family(m.task)
        stamp=float(m.header.stamp.sec)+float(m.header.stamp.nanosec)*1e-9
        self.berth_estimator.observe(m.task,m.position,(m.stereo_point.x,m.stereo_point.y,m.stereo_point.z),m.stereo_valid,stamp)
        self.parallel_estimator.observe(m.task,m.position,(m.stereo_point.x,m.stereo_point.y,m.stereo_point.z),m.stereo_valid,stamp)
    def empty_berth_lock(self,m):
        self.berth_selector.observe(m.data,self.now()); self._log_berth_reason()
    def _log_berth_reason(self):
        if self.berth_selector.reason!=self._last_berth_reason:self.get_logger().info(f'Task31 berth: {self.berth_selector.reason}'); self._last_berth_reason=self.berth_selector.reason
    def _log_geometry_reason(self):
        if self.berth_geometry_gate.reason!=self._last_geometry_reason:self.get_logger().info(f'Task31 geometry: {self.berth_geometry_gate.reason}'); self._last_geometry_reason=self.berth_geometry_gate.reason
    def _log_alignment_reason(self):
        if self.alignment_gate.reason!=self._last_alignment_reason:self.get_logger().info(f'Task31 alignment: {self.alignment_gate.reason}'); self._last_alignment_reason=self.alignment_gate.reason
    def _start(self,mode):
        self.mode=mode; self.berth_selector.reset('new attempt clears selected berth'); self.berth_estimator.reset(); self.parallel_estimator.reset(); self.berth_geometry_gate.reset(); self.alignment_gate.reset(); self.center_gate.reset(); self.docked_gate.reset(); self.parallel_lock_gate.reset(); self.parallel_heading_gate.reset(); self.parallel_docked_gate.reset(); self.parallel_target_heading=None; self.parallel_turn_direction='none'; self.motion_started=None; self.required_data_loss_since=None; self.failsafe_latched=False; self._log_berth_reason(); self._log_geometry_reason(); self._log_alignment_reason(); self.sm=StateMachine(mode,self.get_parameter('task31_hold_sec').value,self.get_parameter('task32_hold_sec').value); (self.sm.step31 if mode=='31' else self.sm.step32)('ready',self.now()); (self.sm.step31 if mode=='31' else self.sm.step32)('trigger',self.now())
    def start31(self,q,r):self._start('31'); r.success=True; r.message='normal bench start'; return r
    def start32(self,q,r):self._start('32'); r.success=True; r.message='parallel bench start'; return r
    def abort(self,q,r):self.sm.abort('operator abort',self.now()); self.berth_selector.reset('abort clears selected berth'); self.berth_estimator.reset(); self.parallel_estimator.reset(); self.berth_geometry_gate.reset('abort clears berth geometry readiness'); self.alignment_gate.reset('abort clears normal alignment readiness'); self.center_gate.reset(); self.docked_gate.reset(); self.rover.command(0.,0.); self.rover.release_authority(); self.failsafe_latched=True; self._log_berth_reason(); self._log_geometry_reason(); self._log_alignment_reason(); r.success=True; r.message='aborted; zero command'; return r
    def reset(self,q,r):self.lock.reset(); self.ids.clear(); self.berth_selector.reset('reset clears selected berth'); self.berth_estimator.reset(); self.parallel_estimator.reset(); self.berth_geometry_gate.reset('reset clears berth geometry readiness'); self.alignment_gate.reset('reset clears normal alignment readiness'); self.center_gate.reset(); self.docked_gate.reset(); self.mode_handshake.clear(); self.failsafe_latched=False; self._log_berth_reason(); self._log_geometry_reason(); self._log_alignment_reason(); self.sm.reset(); self.rover.release_authority(inter_task=True); self.mission_change_latched=False; r.success=True; r.message='reset'; return r
    def _begin_mode(self,mode,purpose):
        self.rover.command(0.,0.)
        if mode!='HOLD':self.rover.release_authority(); self.rover.expect_mode(mode)
        self.mode_handshake.begin(mode,purpose,self.now()); self.mode_result_handled=False
    def _prepare(self,role):
        if not self.snapshot or not self.snapshot.valid or (self.mission_source=='live_fcu' and not self.refresh.authoritative_fresh(self.now())):self.mission.last_success=False; self.mission.last_reason='STALE_MISSION_ROLE'; return False
        seq=self.snapshot.roles[role].seq
        if self.prepared_seq==seq:return self.mission.last_success is True
        if self.mission.set_current_role(self.snapshot,role,self.snapshot.generation):self.prepared_seq=seq
        return False
    def _sequence_action(self,decision):
        if decision.action=='PREPARE_TASK31_MISSION':self._prepare('GPS8')
        elif decision.action=='PREPARE_TASK32_MISSION':self.rover.release_authority(inter_task=True); self._prepare('GPS11')
        elif decision.action=='REQUEST_GUIDED':
            if self.mission.last_success is not True:self.sequence.mission_failure('mission set-current not confirmed'); return
            self.mode=decision.selected_task; self._start(self.mode)
            if self.effective_actuation:self._begin_mode('GUIDED',f'TASK{self.mode}_GUIDED')
            else:self.last_actuation_reason='dry-run: GUIDED request blocked by dual actuation gate'
        elif decision.action=='PREPARE_GPS9_AND_AUTO':
            self.pending_auto=('GPS9','GPS9_AUTO'); self.pending_auto_started=self.now(); self._prepare('GPS9')
        elif decision.action=='PREPARE_GPS12_AND_AUTO':
            self.pending_auto=('GPS12','GPS12_AUTO'); self.pending_auto_started=self.now(); self._prepare('GPS12')
        elif decision.action=='ZERO_AND_HOLD':
            if self.effective_actuation:self._begin_mode('HOLD','GPS9_HOLD' if decision.state==SequenceState.HOLD_AT_WP9 else 'GPS12_HOLD')
            else:self.last_actuation_reason='dry-run: HOLD request blocked by dual actuation gate'
        elif decision.action=='RELEASE_AUTHORITY':self.rover.release_authority(inter_task=True)
    def _mode_tick(self,now,fcu_fresh):
        result=self.mode_handshake.tick(self.rover.status.mode,now,fcu_fresh,self.rover.last_state_time)
        if self.mode_handshake.active and self.mode_handshake.requested=='HOLD':self.rover.command(0.,0.)
        if result=='request':
            if self.rover.request_mode(self.mode_handshake.requested):self.mode_handshake.note_request(now)
        elif result=='confirmed' and not self.mode_result_handled:
            purpose=self.mode_handshake.purpose; self.mode_result_handled=True
            if purpose in ('TASK31_GUIDED','TASK32_GUIDED'):
                self.rover.expect_mode('GUIDED'); self.rover.acquire_guided_authority(); (self.sm.step31 if self.mode=='31' else self.sm.step32)('guided',now)
            elif purpose=='GPS9_AUTO':self.sm.step31('auto',now); self.rover.release_authority(inter_task=True)
            elif purpose=='GPS12_AUTO':self.sm.step32('auto',now); self.rover.release_authority(inter_task=True)
            elif purpose=='GPS9_HOLD':self.sm.step31('exit_wp',now); self.rover.release_authority(inter_task=True)
            elif purpose=='GPS12_HOLD':self.sm.step32('exit_wp',now); self.rover.release_authority(inter_task=True)
            elif self.mode_handshake.requested=='HOLD':self.rover.release_authority()
        elif result=='timeout' and not self.mode_result_handled:
            failed_mode=self.mode_handshake.requested; failed_purpose=self.mode_handshake.purpose
            self.rover.command(0.,0.); self.failsafe_latched=True
            self.sm.abort(f'mode confirmation timeout: {failed_mode}',now); self.sequence.mission_failure(f'mode confirmation timeout: {failed_mode}')
            if failed_mode=='HOLD':
                self.mode_result_handled=True; self.rover.release_authority()
            else:
                # A failed takeover/resume must itself enter the same confirmed,
                # bounded HOLD handshake.  Never treat a set_mode response as safety.
                self._begin_mode('HOLD',f'{failed_purpose}_TIMEOUT_HOLD')
                result='request_hold'
        return result
    def _pending_auto_tick(self,now):
        if self.pending_auto is None:return
        role,purpose=self.pending_auto
        if self._prepare(role):
            self.pending_auto=None
            if self.effective_actuation:self._begin_mode('AUTO',purpose)
            else:self.last_actuation_reason='dry-run: AUTO request blocked by dual actuation gate'
        elif self.pending_auto_started is not None and now-self.pending_auto_started>self.get_parameter('mission.pull_timeout_sec').value:
            self.pending_auto=None; self.failsafe_latched=True; self.sequence.mission_failure(f'{role} set-current confirmation timeout')
    def _limited(self,raw,valid=True):
        if not valid:self.ctrl.prev=Command(); return Command()
        return self.ctrl.limit(raw.vx,raw.yaw_rate,.1)
    def _gps12_direction_base(self,now):
        if self.heading_deg is None or self.heading_received is None or now-self.heading_received>self.get_parameter('sensor_timeout_sec').value or self.sequence.position is None or not self.snapshot or not self.snapshot.valid:return None
        target=self.snapshot.roles['GPS12']; a=self.sequence.position; lat1=math.radians(a.lat); lat2=math.radians(target.latitude); dlon=math.radians(target.longitude-a.lon)
        bearing=math.atan2(math.sin(dlon)*math.cos(lat2),math.cos(lat1)*math.sin(lat2)-math.sin(lat1)*math.cos(lat2)*math.cos(dlon))
        relative_ros=math.radians(self.heading_deg)-bearing
        return (math.cos(relative_ros),math.sin(relative_ros))
    def tick(self):
        now=self.now(); fcu_fresh=bool(self.rover.last_state_time is not None and now-self.rover.last_state_time<=self.get_parameter('mavros_connection_timeout').value and self.rover.status.connected); self.sequence.update_fcu(self.rover.status.mode,fcu_fresh)
        fcu_age=float('inf') if self.rover.last_state_time is None else max(0.,now-self.rover.last_state_time); gps_age=float('inf') if self.gps_received_time is None else max(0.,now-self.gps_received_time)
        self.fcu_received_pub.publish(Bool(data=self.rover.last_state_time is not None)); self.fcu_age_pub.publish(Float32(data=fcu_age)); self.fcu_connected_pub.publish(Bool(data=self.rover.status.connected))
        self.gps_received_pub.publish(Bool(data=self.gps_received_time is not None)); self.gps_age_pub.publish(Float32(data=gps_age)); self.gps_valid_pub.publish(Bool(data=self.gps_fix_valid))
        mode_transition_state=self._mode_tick(now,fcu_fresh)
        self._pending_auto_tick(now)
        self._refresh_tick(now,fcu_fresh)
        self.sequence.set_mission_fresh(self.refresh.authoritative_fresh(now))
        self.docking_finished=(self.mode=='31' and self.sm.state==Task31.RESUME_AUTO) or (self.mode=='32' and self.sm.state==Task32.RESUME_AUTO)
        decision=self.sequence.tick(now,self.docking_finished) if self.task_mode=='auto_sequence' else None
        if decision:self._sequence_action(decision)
        candidate=resolve_berth(self.ids) if self.mode=='31' else resolve_parallel(self.ids); locked=self.lock.update(candidate,now); self.ids.clear(); loss=self.lock.loss(now); cmd=Command(); geometry_valid=False
        active=decision and decision.state in (SequenceState.TASK31_ACTIVE,SequenceState.TASK32_ACTIVE)
        if active and loss=='hard' and motion_state_allowed(self.mode,self.sm.state):
            self.rover.command(0.,0.); self.failsafe_latched=True; self.sm.abort('target hard timeout',now)
            if self.effective_actuation:self.mode_handshake.begin('HOLD','TARGET_LOSS_HOLD',now); self.mode_result_handled=False
            else:self.rover.release_authority()
        if active and self.rover.safety.manual:
            observed_mode=self.rover.status.mode; self._publish_zero(); self.rover.release_authority(); self.failsafe_latched=True
            if observed_mode=='MANUAL':self.sm.manual_override(now)
            else:self.sm.abort(f'unexpected FCU mode during active docking: {observed_mode}',now)
            self.sequence.mission_failure(f'FCU mode takeover during active docking: {observed_mode}')
        if self.mode=='31' and self.sm.state==Task31.ACQUIRE_BERTH:
            acquire_task31_berth(self.sm,self.berth_selector,now)
            self._log_berth_reason()
        metric_states=(Task31.ESTIMATE_BERTH,Task31.ALIGN_NORMAL,Task31.CENTER_BERTH,Task31.APPROACH,Task31.FINAL_APPROACH,Task31.REVERSE_EXIT)
        estimate=self.berth_estimator.estimate(self.berth_selector.diagnostic,now) if self.mode=='31' and self.sm.state in metric_states else None
        clearance_fresh=bool(self.clearance.valid and self.clearance_received is not None and now-self.clearance_received<=self.get_parameter('wall_clearance_timeout_sec').value)
        self.berth_estimate_valid_pub.publish(Bool(data=bool(estimate and estimate.valid)))
        self.berth_estimate_reason_pub.publish(String(data=estimate.reason if estimate else 'not in berth metric state'))
        if estimate and estimate.valid:
            self.dist_pub.publish(Float32(data=estimate.dock_distance)); self.lat_pub.publish(Float32(data=estimate.lateral_error)); self.yaw_pub.publish(Float32(data=estimate.yaw_error))
        if estimate is not None:self.berth_geometry_gate.update(estimate.valid,self.sm,now); self._log_geometry_reason()
        self.berth_geometry_count_pub.publish(Int32(data=self.berth_geometry_gate.count)); self.berth_geometry_ready_pub.publish(Bool(data=self.berth_geometry_gate.ready))
        self.alignment_gate.update(estimate,self.sm,now); self._log_alignment_reason()
        self.alignment_count_pub.publish(Int32(data=self.alignment_gate.count)); self.alignment_ready_pub.publish(Bool(data=self.alignment_gate.ready)); self.alignment_reason_pub.publish(String(data=self.alignment_gate.reason))
        preview=self.align_preview.evaluate(self.mode=='31' and self.sm.state==Task31.ALIGN_NORMAL,estimate)
        self.align_preview_valid_pub.publish(Bool(data=preview.valid)); self.align_preview_reason_pub.publish(String(data=preview.reason))
        if preview.reason!=self._last_align_preview_reason:self.get_logger().info(f'Task31 ALIGN_NORMAL preview: {preview.reason}'); self._last_align_preview_reason=preview.reason
        if self.mode=='31':
            state=self.sm.state; geometry_valid=bool(estimate and estimate.valid)
            if state==Task31.ALIGN_NORMAL:cmd=Command(0.,preview.yaw_rate,0.) if preview.valid else Command()
            elif state==Task31.CENTER_BERTH:
                raw=center_berth_command(estimate); cmd=self._limited(raw,geometry_valid)
                if self.center_gate.update(geometry_valid and abs(estimate.lateral_error)<=self.get_parameter('normal_center_lateral_tolerance_m').value and abs(estimate.yaw_error)<=self.get_parameter('normal_center_yaw_tolerance_rad').value):self.sm.step31('centered',now)
            elif state==Task31.APPROACH:
                raw=normal_approach_command(estimate); cmd=self._limited(raw,geometry_valid)
                if clearance_fresh and self.clearance.bow_clearance_m<=self.get_parameter('normal_final_entry_clearance_m').value:self.sm.step31('final',now)
            elif state==Task31.FINAL_APPROACH:
                raw=final_approach_command(self.clearance if clearance_fresh else None,self.get_parameter('normal_final_bow_clearance_m').value,self.get_parameter('normal_final_clearance_tolerance_m').value,estimate); cmd=self._limited(raw,geometry_valid and clearance_fresh)
                docked=clearance_fresh and geometry_valid and abs(self.clearance.bow_clearance_m-self.get_parameter('normal_final_bow_clearance_m').value)<=self.get_parameter('normal_final_clearance_tolerance_m').value and self.speed_mps<=self.get_parameter('normal_docked_speed_tolerance_mps').value and abs(estimate.yaw_error)<=self.get_parameter('normal_docked_yaw_tolerance_rad').value and abs(estimate.lateral_error)<=self.get_parameter('normal_docked_lateral_tolerance_m').value
                if self.docked_gate.update(docked):self.sm.step31('docked',now)
            elif state==Task31.DOCKED:self.sm.step31('stationary',now)
            elif state==Task31.HOLD_10_SEC:self.sm.step31('',now)
            elif state==Task31.REVERSE_EXIT:
                if self.motion_started is None:self.motion_started=now
                cmd=self._limited(exit_command(False,estimate.yaw_error if geometry_valid else 0.,self.get_parameter('max_reverse_speed_mps').value,.10),geometry_valid)
                safe=clearance_fresh and self.clearance.bow_clearance_m>=self.get_parameter('normal_exit_clearance_m').value and now-self.motion_started>=self.get_parameter('normal_exit_min_time_sec').value
                if safe:self.sm.step31('safe',now); self.motion_started=None
            elif state==Task31.CLEAR_DOCK:self.sm.step31('clear',now)
            elif state==Task31.STOP_AFTER_EXIT:self.sm.step31('stopped',now)
        parallel=self.parallel_estimator.estimate(now) if self.mode=='32' else None
        heading_error=float('nan')
        if parallel and parallel.valid and self.parallel_target_heading is not None:heading_error=wrap_pi(self.parallel_target_heading)
        if self.mode=='32':
            state=self.sm.state; geometry_valid=bool(parallel and parallel.valid)
            if state==Task32.ACQUIRE_PARALLEL_TARGET and self.parallel_lock_gate.update(geometry_valid):self.sm.step32('candidate',now)
            if self.sm.state==Task32.LOCK_TARGET:self.sm.step32('locked',now)
            if self.sm.state==Task32.ESTIMATE_DOCK_LINE and geometry_valid:self.sm.step32('geometry',now)
            if self.sm.state==Task32.CREATE_STAGING_POSE:
                direction=self._gps12_direction_base(now); selected,turn,reason=select_parallel_heading(parallel.line_heading,direction,self.get_parameter('parallel_turn_policy').value) if geometry_valid else (None,'none','invalid parallel geometry')
                if selected is not None:self.parallel_target_heading=selected; self.parallel_turn_direction=turn; self.sm.step32('created',now)
            elif state==Task32.MOVE_TO_STAGING:
                error=self.clearance.bow_clearance_m-self.get_parameter('parallel_staging_bow_clearance_m').value if clearance_fresh else float('nan'); raw=Command(min(.12,max(0.,.25*error)),0.,0.) if clearance_fresh and error>0 else Command(); cmd=self._limited(raw,clearance_fresh and geometry_valid)
                if clearance_fresh and abs(error)<=self.get_parameter('parallel_staging_tolerance_m').value and self.speed_mps<=self.get_parameter('normal_docked_speed_tolerance_mps').value:self.sm.step32('staged',now)
            elif state==Task32.APPROACH_AT_ANGLE:
                if geometry_valid:self.sm.step32('arc',now)
            elif state==Task32.PARALLEL_ARC:
                direction=self._gps12_direction_base(now); selected,turn,_=select_parallel_heading(parallel.line_heading,direction,self.get_parameter('parallel_turn_policy').value) if geometry_valid else (None,'none','invalid'); self.parallel_target_heading=selected; self.parallel_turn_direction=turn; heading_error=selected if selected is not None else float('nan'); raw=Command(.04,max(-.20,min(.20,.8*heading_error)),0.) if math.isfinite(heading_error) else Command(); cmd=self._limited(raw,geometry_valid and math.isfinite(heading_error))
                if self.parallel_heading_gate.update(geometry_valid and math.isfinite(heading_error) and abs(heading_error)<=self.get_parameter('parallel_heading_tolerance_rad').value):self.sm.step32('final',now)
            elif state==Task32.FINAL_PARALLEL:
                cmd=Command(); condition=geometry_valid and self.speed_mps<=self.get_parameter('normal_docked_speed_tolerance_mps').value and math.isfinite(heading_error) and abs(heading_error)<=self.get_parameter('parallel_heading_tolerance_rad').value and abs(abs(parallel.normal_distance)-self.get_parameter('parallel_target_normal_distance_m').value)<=self.get_parameter('parallel_normal_tolerance_m').value and abs(parallel.along_error)<=self.get_parameter('parallel_along_tolerance_m').value
                if self.parallel_docked_gate.update(condition):self.sm.step32('docked',now)
            elif state==Task32.DOCKED:self.sm.step32('stationary',now)
            elif state==Task32.HOLD_5_SEC:self.sm.step32('',now)
            elif state==Task32.FORWARD_EXIT:
                cmd=self._limited(exit_command(True,heading_error if math.isfinite(heading_error) else 0.,.12,.10),geometry_valid)
                if clearance_fresh and self.clearance.bow_clearance_m>=self.get_parameter('parallel_exit_clearance_m').value:self.sm.step32('safe',now)
            elif state==Task32.CLEAR_DOCK:self.sm.step32('clear',now)
        self.parallel_valid_pub.publish(Bool(data=bool(parallel and parallel.valid))); self.parallel_reason_pub.publish(String(data=parallel.reason if parallel else 'not Task32'))
        if parallel and parallel.valid:self.parallel_normal_pub.publish(Float32(data=parallel.normal_distance)); self.parallel_along_pub.publish(Float32(data=parallel.along_error))
        if math.isfinite(heading_error):self.parallel_heading_error_pub.publish(Float32(data=heading_error))
        if self.parallel_target_heading is not None:self.parallel_target_heading_pub.publish(Float32(data=self.parallel_target_heading))
        self.parallel_turn_pub.publish(String(data=self.parallel_turn_direction))
        t=Twist(); t.linear.x=cmd.vx; t.linear.y=0.; t.angular.z=cmd.yaw_rate
        self.cmd_pub.publish(t)
        gps_fresh=bool(self.sequence.position_stamp is not None and now-self.sequence.position_stamp<=self.get_parameter('sequence.gps_max_age_sec').value); sensors_fresh=bool(self.last_sensor_time is not None and now-self.last_sensor_time<=self.get_parameter('sensor_timeout_sec').value)
        gate=evaluate_actuation_gate(environment_enabled=self.environment_actuation,ros_enabled=self.actuation_requested,fcu_fresh=fcu_fresh,status=self.rover.status,authority=self.rover.safety.authority,mission_valid=bool(self.snapshot and self.snapshot.valid and self.sequence.mission_fresh),gps_fresh=gps_fresh,sensors_fresh=sensors_fresh,geometry_valid=geometry_valid,context_valid=bool(active and not decision.context_mismatch and loss not in ('soft','hard')),failsafe=self.failsafe_latched,task=self.mode,state=self.sm.state)
        sent=self.rover.command(cmd.vx,cmd.yaw_rate) if gate.allowed else False
        if not sent and motion_state_allowed(self.mode,self.sm.state):self.rover.command(0.,0.)
        persistent_required_loss=motion_state_allowed(self.mode,self.sm.state) and self.effective_actuation and self.rover.safety.authority and gate.reason in ('mission mapping invalid/stale','GPS stale','perception inputs stale','target geometry invalid/stale','task context mismatch')
        if persistent_required_loss:
            if self.required_data_loss_since is None:self.required_data_loss_since=now
            elif now-self.required_data_loss_since>=self.get_parameter('target_lost_hard_timeout').value:
                self.rover.command(0.,0.); self.failsafe_latched=True; self.sm.abort(f'persistent required-data loss: {gate.reason}',now); self.mode_handshake.begin('HOLD','REQUIRED_DATA_LOSS_HOLD',now); self.mode_result_handled=False
        else:self.required_data_loss_since=None
        mav=Twist(); vx_ned,vy_ned,yaw_ned=ros_command_to_body_ned(cmd.vx,cmd.yaw_rate) if sent else (0.,0.,0.); mav.linear.x=vx_ned; mav.linear.y=vy_ned; mav.angular.z=yaw_ned; self.mavcmd_pub.publish(mav)
        self.actuation_gate_pub.publish(Bool(data=gate.allowed)); self.actuation_reason_pub.publish(String(data=gate.reason)); self.last_actuation_reason=gate.reason
        self.requested_mode_pub.publish(String(data=self.mode_handshake.requested)); self.mode_state_pub.publish(String(data=mode_transition_state)); self.mode_purpose_pub.publish(String(data=self.mode_handshake.purpose)); self.mode_age_pub.publish(Float32(data=self.mode_handshake.age(now))); self.failsafe_latch_pub.publish(Bool(data=self.failsafe_latched))
        self.docked_count_pub.publish(Int32(data=max(self.docked_gate.count,self.parallel_docked_gate.count))); hold_state=self.sm.state in (Task31.HOLD_10_SEC,Task32.HOLD_5_SEC); self.hold_elapsed_pub.publish(Float32(data=max(0.,now-self.sm.entered) if hold_state else 0.)); self.exit_clearance_pub.publish(Float32(data=self.clearance.bow_clearance_m if clearance_fresh else float('nan')))
        self.state_pub.publish(String(data=self.sm.state.name)); self.lock_pub.publish(Bool(data=locked is not None)); self.berth_selected_pub.publish(String(data=self.berth_selector.diagnostic)); self.fail_pub.publish(String(data=self.sm.failsafe))
        if decision:
            d=self.sequence.distances(); self.seq_pub.publish(String(data=decision.state.name)); self.selected_pub.publish(String(data=decision.selected_task)); self.reason_pub.publish(String(data=f'{self.sequence.reason}; berth: {self.berth_selector.reason}; geometry: {self.berth_geometry_gate.reason}; alignment: {self.alignment_gate.reason}' if self.mode=='31' else self.sequence.reason)); self.wpctx_pub.publish(String(data=f'current_seq={self.current_seq}')); self.d31_pub.publish(Float32(data=float(d.get('GPS8',float('inf'))))); self.d32_pub.publish(Float32(data=float(d.get('GPS11',float('inf'))))); self.mapping_pub.publish(Bool(data=self.sequence.mapping_confirmed)); self.mismatch_pub.publish(Bool(data=decision.context_mismatch))
            snap=self.snapshot; mission_fresh=self.refresh.authoritative_fresh(now); mission_valid=bool(snap and snap.valid and mission_fresh); mapping_reason=(snap.reason if mission_fresh else 'MISSION_SNAPSHOT_STALE: waiting for fresh mission pull') if snap else 'waiting for current mission'; self.msource_pub.publish(String(data=snap.source if snap else self.mission_source)); self.mhash_pub.publish(String(data=snap.mission_hash if snap else '')); self.mgen_pub.publish(String(data=str(snap.generation if snap else 0))); self.mvalid_pub.publish(Bool(data=mission_valid)); self.mreason_pub.publish(String(data=mapping_reason))
            self.mrefresh_pub.publish(String(data=self.refresh.state.name if self.mission_source=='live_fcu' else 'FRESH')); self.mage_pub.publish(Float32(data=float(self.refresh.age(now)))); self.mpull_pub.publish(Bool(data=bool(self.mission.pull_success))); self.mhome_pub.publish(Bool(data=bool(snap and snap.home_detected)))
            self.mreceived_pub.publish(Int32(data=snap.received_count if snap else 0)); self.mnav_pub.publish(Int32(data=snap.navigable_count if snap else 0)); self.mhome_count_pub.publish(Int32(data=snap.home_count if snap else 0)); self.mroles_pub.publish(String(data=', '.join(f'{name} -> FCU seq {role.seq}' for name,role in snap.roles.items()) if snap else ''))
            if self.sequence.state!=self._last_sequence:self.get_logger().info(f'sequence: {self._last_sequence.name} -> {self.sequence.state.name}: {self.sequence.reason}'); self._last_sequence=self.sequence.state
    def _refresh_tick(self,now,fcu_fresh):
        self.refresh.tick(now)
        if self.mission.pull_result_serial!=self.seen_pull_serial:
            self.seen_pull_serial=self.mission.pull_result_serial; accepted=self.refresh.pull_result(bool(self.mission.pull_success),now)
            if accepted:self._process_snapshot(accepted)
        passive=self.sequence.state in (SequenceState.BOOT,SequenceState.WAIT_FCU,SequenceState.WAIT_MISSION_REFRESH,SequenceState.STANDBY,SequenceState.TASK31_CONTEXT,SequenceState.AUTO_TO_GPS8,SequenceState.INTER_TASK_STANDBY,SequenceState.TASK32_CONTEXT,SequenceState.AUTO_TO_GPS11)
        due=self.last_refresh_request is None or now-self.last_refresh_request>=self.refresh_period
        if fcu_fresh and passive and due and not self.mission.pull_pending and self.mission.pull_available():
            if self.mission.pull():self.refresh.request(now); self.last_refresh_request=now

def main():
    rclpy.init(); n=DockingNode()
    try:rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
