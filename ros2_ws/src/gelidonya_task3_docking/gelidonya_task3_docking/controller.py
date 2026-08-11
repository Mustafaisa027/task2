from dataclasses import dataclass
import math

@dataclass
class Command: vx: float=0.; yaw_rate: float=0.; vy: float=0.

class DockingController:
    def __init__(self,max_speed=.35,max_final=.15,max_reverse=.25,max_yaw=.35,surge_accel=.2,yaw_accel=.3,deadband=.01):
        self.ms=max_speed; self.mf=max_final; self.mr=max_reverse; self.my=max_yaw; self.sa=surge_accel; self.ya=yaw_accel; self.db=deadband; self.prev=Command()
    @staticmethod
    def _clip(x,lo,hi): return max(lo,min(hi,x))
    def limit(self,vx,yaw,dt):
        vx=self._clip(vx,-self.mr,self.ms); yaw=self._clip(yaw,-self.my,self.my)
        vx=self._clip(vx,self.prev.vx-self.sa*dt,self.prev.vx+self.sa*dt)
        yaw=self._clip(yaw,self.prev.yaw_rate-self.ya*dt,self.prev.yaw_rate+self.ya*dt)
        if abs(vx)<self.db: vx=0.
        if abs(yaw)<self.db: yaw=0.
        self.prev=Command(vx,yaw,0.); return self.prev
    def normal(self,distance,lateral,yaw_error,final,dt):
        vmax=self.mf if final else self.ms
        vx=self._clip(.25*distance,0.,vmax); yaw=.7*yaw_error+.5*math.atan2(lateral,max(distance,.1))
        return self.limit(vx,yaw,dt)
    def reverse(self,lateral,yaw_error,dt): return self.limit(-self.mr,.5*yaw_error+.3*lateral,dt)
    def parallel_arc(self,normal_error,along_error,heading_error,dt):
        # Non-holonomic carrot pursuit: forward surge plus curvature/yaw; never vy.
        look=max(abs(along_error),.3); steer=heading_error+math.atan2(normal_error,look)
        return self.limit(min(self.ms,.15+.15*look),.7*steer,dt)
    def zero(self,dt=.1): return self.limit(0.,0.,dt)
