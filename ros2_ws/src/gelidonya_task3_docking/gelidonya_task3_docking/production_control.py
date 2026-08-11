"""Pure non-holonomic Task3 controls and deterministic completion gates."""
from dataclasses import dataclass
import math

from .controller import Command

def _clip(value,limit):return max(-float(limit),min(float(limit),float(value)))

def center_berth_command(estimate,max_speed=.12,max_yaw=.20,lateral_gain=.7,yaw_gain=.8,los_gain=.6,max_heading_offset=.35):
    if estimate is None or not estimate.valid:return Command()
    offset=_clip(los_gain*float(estimate.lateral_error),max_heading_offset)
    yaw=_clip(yaw_gain*float(estimate.yaw_error)+lateral_gain*offset,max_yaw)
    quality=max(abs(float(estimate.yaw_error))/max(max_heading_offset,1e-6),abs(offset)/max(max_heading_offset,1e-6))
    vx=max(0.,float(max_speed)*(1.-min(1.,quality)))
    return Command(vx,yaw,0.)

def normal_approach_command(estimate,max_speed=.18,max_yaw=.20,yaw_gain=.8,lateral_gain=.35,unsafe_yaw=.45,unsafe_lateral=.8):
    if estimate is None or not estimate.valid:return Command()
    yaw_error=float(estimate.yaw_error); lateral=float(estimate.lateral_error)
    if abs(yaw_error)>unsafe_yaw or abs(lateral)>unsafe_lateral:return Command()
    yaw=_clip(yaw_gain*yaw_error+lateral_gain*math.atan2(lateral,max(float(estimate.dock_distance),.1)),max_yaw)
    scale=max(0.15,1.-max(abs(yaw_error)/unsafe_yaw,abs(lateral)/unsafe_lateral))
    return Command(float(max_speed)*scale,yaw,0.)

def final_approach_command(clearance,target,tolerance,estimate,max_speed=.10,max_yaw=.12):
    if clearance is None or not clearance.valid or estimate is None or not estimate.valid:return Command()
    remaining=float(clearance.bow_clearance_m)-float(target)
    if remaining<=float(tolerance):return Command()
    vx=min(float(max_speed),max(0.,.25*remaining),math.sqrt(max(0.,.20*remaining)))
    yaw=_clip(.6*float(estimate.yaw_error)+.2*float(estimate.lateral_error),max_yaw)
    return Command(vx,yaw,0.)

def exit_command(forward,yaw_error,max_speed=.12,max_yaw=.10):
    return Command((1. if forward else -1.)*abs(float(max_speed)),_clip(.5*float(yaw_error),max_yaw),0.)

class ConsecutiveCondition:
    def __init__(self,required=5):self.required=int(required); self.reset()
    def reset(self):self.count=0; self.ready=False
    def update(self,condition):
        self.count=min(self.required,self.count+1) if condition else 0; self.ready=self.count>=self.required; return self.ready
