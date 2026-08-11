"""MAVROS boundary. No PWM, RC override, arm, or disarm APIs exist here."""
from dataclasses import dataclass

@dataclass
class RoverStatus: connected: bool=False; armed: bool=False; mode: str=''

class RoverSafety:
    def __init__(self,enabled=False,expected='GUIDED'): self.enabled=enabled; self.expected=expected; self.authority=False; self.manual=False
    def update_mode(self,status):
        if self.authority and status.mode!=self.expected: self.authority=False; self.manual=True
    def may_publish(self,status): return self.enabled and self.authority and status.connected and status.armed and status.mode==self.expected and not self.manual
    def acquire(self): self.manual=False; self.authority=True
    def expect(self,mode): self.expected=mode
    def release(self,clear_manual=False):
        self.authority=False
        if clear_manual:self.manual=False

def position_target_mask(PositionTarget):
    # Ignore positions, z velocity, acceleration/force, yaw; use vx, vy(held 0), yaw_rate.
    return (PositionTarget.IGNORE_PX|PositionTarget.IGNORE_PY|PositionTarget.IGNORE_PZ|
            PositionTarget.IGNORE_VZ|PositionTarget.IGNORE_AFX|PositionTarget.IGNORE_AFY|
            PositionTarget.IGNORE_AFZ|PositionTarget.IGNORE_YAW)

def ros_command_to_body_ned(vx_ros,yaw_rate_ros):
    """Convert ROS base_link yaw (CCW+) once at the MAVLink BODY_NED boundary."""
    return float(vx_ros),0.0,-float(yaw_rate_ros)

class MavrosRoverInterface:
    def __init__(self,node,setpoint_topic,state_topic,set_mode_service,enabled=False):
        from mavros_msgs.msg import PositionTarget,State
        from mavros_msgs.srv import SetMode
        self.node=node; self.PT=PositionTarget; self.SetMode=SetMode; self.status=RoverStatus(); self.safety=RoverSafety(enabled); self.last_state_time=None
        self.pub=node.create_publisher(PositionTarget,setpoint_topic,10); node.create_subscription(State,state_topic,self._state,10)
        self.mode_client=node.create_client(SetMode,set_mode_service)
    def _state(self,msg): self.status=RoverStatus(msg.connected,msg.armed,msg.mode); self.last_state_time=self.node.get_clock().now().nanoseconds/1e9; self.safety.update_mode(self.status)
    def request_mode(self,mode):
        if not self.safety.enabled or self.safety.manual: return False
        req=self.SetMode.Request(); req.custom_mode=mode; self.mode_client.call_async(req); return True
    def acquire_guided_authority(self): self.safety.acquire()
    def expect_mode(self,mode): self.safety.expect(mode)
    def release_authority(self,inter_task=False): self.safety.release(clear_manual=inter_task)
    def command(self,vx,yaw_rate):
        if not self.safety.may_publish(self.status): return False
        vx_ned,vy_ned,yaw_ned=ros_command_to_body_ned(vx,yaw_rate)
        m=self.PT(); m.header.stamp=self.node.get_clock().now().to_msg(); m.coordinate_frame=self.PT.FRAME_BODY_NED
        m.type_mask=position_target_mask(self.PT); m.velocity.x=vx_ned; m.velocity.y=vy_ned; m.velocity.z=0.; m.yaw_rate=yaw_ned; self.pub.publish(m); return True

class MissionInterface:
    """Mission-current preparation only; changing current while MANUAL cannot actuate."""
    def __init__(self,node,service_name,pull_service_name='/mavros/mission/pull'):
        from mavros_msgs.srv import WaypointSetCurrent,WaypointPull
        self.node=node; self.Srv=WaypointSetCurrent; self.client=node.create_client(WaypointSetCurrent,service_name)
        self.pending=False; self.last_success=None; self.last_reason='never requested'
        self.Pull=WaypointPull; self.pull_client=node.create_client(WaypointPull,pull_service_name); self.pull_pending=False; self.pull_success=None; self.pull_received=0; self.pull_result_serial=0
    def set_current(self,seq):
        if self.pending:return False
        if not self.client.service_is_ready(): self.last_success=False; self.last_reason='mission set-current service unavailable'; return False
        req=self.Srv.Request(); req.wp_seq=int(seq); self.pending=True; self.last_success=None; self.last_reason='mission set-current pending'
        future=self.client.call_async(req); future.add_done_callback(self._done); return True
    def set_current_role(self,snapshot,role,accepted_generation=None):
        item=snapshot.roles[role]
        if accepted_generation is not None and item.generation!=accepted_generation:
            self.last_success=False; self.last_reason='STALE_MISSION_ROLE'; return False
        return self.set_current(item.seq)
    def pull_available(self):return self.pull_client.service_is_ready()
    def pull(self):
        if self.pull_pending or not self.pull_available():return False
        self.pull_pending=True; self.pull_success=None
        future=self.pull_client.call_async(self.Pull.Request()); future.add_done_callback(self._pull_done); return True
    def _pull_done(self,future):
        self.pull_pending=False; self.pull_result_serial+=1
        try:
            result=future.result(); self.pull_success=bool(result.success); self.pull_received=int(result.wp_received)
        except Exception:self.pull_success=False; self.pull_received=0
    def _done(self,future):
        self.pending=False
        try:
            self.last_success=bool(future.result().success); self.last_reason='success' if self.last_success else 'FCU rejected mission set-current'
        except Exception as exc: self.last_success=False; self.last_reason=f'mission set-current failed: {exc}'
