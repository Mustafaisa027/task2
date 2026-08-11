"""Read-only resolver for the current live MAVROS mission."""
from dataclasses import dataclass
import hashlib
import json

MAV_CMD_NAV_WAYPOINT=16
ROLES=('GPS7','GPS8','GPS9','GPS10','GPS11','GPS12')

@dataclass(frozen=True)
class MissionItem:
    seq:int; frame:int; command:int; current:bool; autocontinue:bool
    param1:float; param2:float; param3:float; param4:float
    latitude:float; longitude:float; altitude:float

@dataclass(frozen=True)
class ResolvedRole:
    seq:int; command:int; latitude:float; longitude:float; altitude:float; generation:int; mission_hash:str

@dataclass(frozen=True)
class MissionSnapshot:
    valid:bool; roles:dict; mission_hash:str; generation:int; source:str; reason:str
    received_count:int=0; nav_count:int=0; home_detected:bool=False; resolved_nav_count:int=0
    navigable_waypoints:tuple=(); placeholder_count:int=0; navigable_count:int=0; home_count:int=0

class MissionResolver:
    def __init__(self,mapping_mode='nav_order',expected_nav=6):
        self.mapping_mode=mapping_mode; self.expected_nav=int(expected_nav); self.generation=0; self.current=None
    @staticmethod
    def _canonical(items):
        # is_current/current_seq changes during normal mission progress; it is not mission content.
        return [[x.seq,x.frame,x.command,x.autocontinue,x.param1,x.param2,x.param3,x.param4,x.latitude,x.longitude,x.altitude] for x in items]
    @classmethod
    def fingerprint(cls,items):
        raw=json.dumps(cls._canonical(items),separators=(',',':'),ensure_ascii=True).encode()
        return hashlib.sha256(raw).hexdigest()
    @staticmethod
    def from_waypoint_list(msg):
        return [MissionItem(i,int(w.frame),int(w.command),bool(w.is_current),bool(w.autocontinue),float(w.param1),float(w.param2),float(w.param3),float(w.param4),float(w.x_lat),float(w.y_long),float(w.z_alt)) for i,w in enumerate(msg.waypoints)]
    def resolve(self,items,source='live_fcu',home=None,received_count=None):
        items=list(items)
        homes=[home] if home is not None else []
        navigable=tuple(x for x in items if x.command==MAV_CMD_NAV_WAYPOINT and x not in homes)
        # Only the ordered Task3 NAV content participates in mutation safety.
        # FCU HOME movement and mission-progress flags cannot change this hash.
        digest=self.fingerprint(navigable)
        if self.current is None or digest!=self.current.mission_hash:self.generation+=1
        received=len(items) if received_count is None else received_count
        if self.mapping_mode!='nav_order':
            snap=MissionSnapshot(False,{},digest,self.generation,source,'MISSION_MAPPING_AMBIGUOUS: unsupported mapping mode',received,len(navigable),home is not None,0,navigable,len(homes),len(navigable),len(homes))
        else:
            if len(navigable)!=self.expected_nav or self.expected_nav!=len(ROLES):
                code='MISSION_MAPPING_INVALID' if source=='live_fcu' else 'MISSION_MAPPING_AMBIGUOUS'
                snap=MissionSnapshot(False,{},digest,self.generation,source,f'{code}: received={received}, HOME={len(homes)}, navigable={len(navigable)}; expected {self.expected_nav} Task3 NAV waypoints',received,len(navigable),home is not None,0,navigable,len(homes),len(navigable),len(homes))
            else:
                roles={}
                for name,item in zip(ROLES,navigable):roles[name]=ResolvedRole(item.seq,item.command,item.latitude,item.longitude,item.altitude,self.generation,digest)
                snap=MissionSnapshot(True,roles,digest,self.generation,source,f'received={received}, HOME={len(homes)}, navigable={len(navigable)}; mapped by NAV order',received,len(navigable),home is not None,len(roles),navigable,len(homes),len(navigable),len(homes))
        self.current=snap; return snap
    def resolve_waypoint_list(self,msg):
        items=self.from_waypoint_list(msg)
        # ArduPilot/CUAV exposes HOME as leading seq 0, MAV_FRAME_GLOBAL,
        # MAV_CMD_NAV_WAYPOINT.  Classify it before counting Task3 NAV rows;
        # count-based HOME detection can silently shift roles after data loss.
        home_like=items[0] if (items and items[0].seq==0 and items[0].frame==0 and
                              items[0].command==MAV_CMD_NAV_WAYPOINT) else None
        return self.resolve(items,'live_fcu',home=home_like,received_count=len(items))
