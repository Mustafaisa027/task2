from dataclasses import dataclass
import cv2
import numpy as np

@dataclass
class DepthResult:
    valid: bool; depth_m: float=float('nan'); valid_ratio: float=0.; point_optical: tuple=(float('nan'),)*3

def robust_depth(depth, corners, K, shrink=.72, min_m=.25, max_m=12., min_ratio=.35, mad_scale=3.5):
    d=np.asarray(depth,dtype=float); pts=np.asarray(corners,dtype=float).reshape(4,2)
    pts=pts.mean(axis=0)+(pts-pts.mean(axis=0))*float(shrink)
    mask=np.zeros(d.shape[:2],np.uint8); cv2.fillConvexPoly(mask,np.rint(pts).astype(np.int32),1)
    raw=d[mask.astype(bool)]; total=raw.size
    if not total: return DepthResult(False)
    good=raw[np.isfinite(raw)&(raw>=min_m)&(raw<=max_m)]
    ratio=good.size/total
    if good.size<3 or ratio<min_ratio: return DepthResult(False,valid_ratio=ratio)
    med=float(np.median(good)); mad=float(np.median(np.abs(good-med)))
    if mad>1e-9: good=good[np.abs(good-med)<=mad_scale*1.4826*mad]
    if good.size<3: return DepthResult(False,valid_ratio=ratio)
    z=float(np.median(good)); u,v=np.asarray(corners).reshape(4,2).mean(axis=0)
    K=np.asarray(K).reshape(3,3); x=(u-K[0,2])*z/K[0,0]; y=(v-K[1,2])*z/K[1,1]
    return DepthResult(True,z,ratio,(float(x),float(y),z))

class LowPass3:
    def __init__(self, alpha=.3): self.a=alpha; self.value=None
    def update(self, value):
        v=np.asarray(value,float); self.value=v if self.value is None else self.a*v+(1-self.a)*self.value
        return tuple(self.value)
