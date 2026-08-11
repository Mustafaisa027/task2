"""Task32-only metric dock-line estimation and GPS12-oriented heading selection."""
from dataclasses import dataclass
import math
import numpy as np

@dataclass(frozen=True)
class ParallelEstimate:
    valid:bool; reason:str; midpoint:tuple=(float('nan'),)*3; tangent:tuple=(float('nan'),)*3; normal_distance:float=float('nan'); along_error:float=float('nan'); line_heading:float=float('nan')

def wrap_pi(angle):return math.atan2(math.sin(angle),math.cos(angle))

class Task32ParallelEstimator:
    def __init__(self,obs_timeout_sec=.75,pair_max_skew_sec=.20,maintenance_sec=.75,max_line_residual_m=.25):
        self.obs_timeout_sec=float(obs_timeout_sec); self.pair_max_skew_sec=float(pair_max_skew_sec); self.maintenance_sec=float(maintenance_sec); self.max_line_residual_m=float(max_line_residual_m); self.anchors={}; self.locked_at=None
    def reset(self):self.anchors.clear(); self.locked_at=None
    def observe(self,task,position,point,valid,stamp):
        if task!='parallel' or position not in ('left','middle','right'):return False
        self.anchors[position]=(np.asarray(point,float),bool(valid),float(stamp)); return True
    def estimate(self,now):
        fresh={k:v for k,v in self.anchors.items() if v[1] and np.all(np.isfinite(v[0])) and 0<=float(now)-v[2]<=self.obs_timeout_sec}
        required=3 if self.locked_at is None else 2
        if len(fresh)<required:return ParallelEstimate(False,'three anchors required for initial parallel lock' if required==3 else 'insufficient fresh anchors to maintain parallel line')
        chosen=[fresh[k] for k in ('left','middle','right') if k in fresh]
        stamps=[x[2] for x in chosen]
        if max(stamps)-min(stamps)>self.pair_max_skew_sec:return ParallelEstimate(False,'parallel anchor timestamp skew')
        points=np.asarray([x[0] for x in chosen]); xy=points[:,:2]; center=xy.mean(axis=0); _,_,vh=np.linalg.svd(xy-center,full_matrices=False); tangent=vh[0]
        if 'left' in fresh and 'right' in fresh:
            direction=fresh['right'][0][:2]-fresh['left'][0][:2]
        else:
            names=[k for k in ('left','middle','right') if k in fresh]; direction=fresh[names[-1]][0][:2]-fresh[names[0]][0][:2]
        if tangent@direction<0:tangent=-tangent
        residual=np.abs((xy-center)@np.array((-tangent[1],tangent[0])))
        if np.max(residual)>self.max_line_residual_m:return ParallelEstimate(False,'parallel anchors are not collinear')
        if len(fresh)==3:self.locked_at=float(now)
        elif self.locked_at is None or float(now)-self.locked_at>self.maintenance_sec:return ParallelEstimate(False,'two-anchor maintenance window expired')
        normal=np.array((-tangent[1],tangent[0])); midpoint=np.array((center[0],center[1],points[:,2].mean())); normal_distance=float(center@normal); along=float(center@tangent); heading=math.atan2(tangent[1],tangent[0])
        return ParallelEstimate(True,'valid parallel dock line',tuple(midpoint),tuple((tangent[0],tangent[1],0.)),normal_distance,along,heading)

def select_parallel_heading(line_heading,gps12_direction_base,policy='toward_gps12'):
    candidates=(wrap_pi(line_heading),wrap_pi(line_heading+math.pi)); vector=np.asarray(gps12_direction_base,float)[:2]
    if not np.all(np.isfinite(vector)) or np.linalg.norm(vector)<1e-6:return None,'none','invalid GPS12 direction'
    vector/=np.linalg.norm(vector)
    if policy=='toward_gps12':scores=[np.dot((math.cos(x),math.sin(x)),vector) for x in candidates]; index=int(np.argmax(scores));
    elif policy=='force_left':index=0 if candidates[0]>=0 else 1
    elif policy=='force_right':index=0 if candidates[0]<0 else 1
    else:return None,'none','invalid parallel turn policy'
    selected=candidates[index]; direction='left' if selected>0 else 'right'; return selected,direction,'parallel heading selected'
