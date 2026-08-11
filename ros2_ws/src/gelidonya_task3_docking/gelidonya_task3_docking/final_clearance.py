"""Lightweight registered-depth wall-plane clearance estimator."""
from dataclasses import dataclass
import cv2
import numpy as np

@dataclass(frozen=True)
class ClearanceEstimate:
    valid:bool; reason:str; wall_distance_base_m:float=float('nan'); bow_clearance_m:float=float('nan'); stamp:float=0.; inlier_ratio:float=0.

class FinalClearanceEstimator:
    def __init__(self,bow_extent_m=.525,min_valid_ratio=.35,min_inlier_ratio=.55,max_residual_m=.12,max_normal_z=.45,min_forward_normal=.35,max_jump_m=.75):
        self.bow_extent_m=float(bow_extent_m); self.min_valid_ratio=float(min_valid_ratio); self.min_inlier_ratio=float(min_inlier_ratio); self.max_residual_m=float(max_residual_m); self.max_normal_z=float(max_normal_z); self.min_forward_normal=float(min_forward_normal); self.max_jump_m=float(max_jump_m); self.last=None
    def reset(self):self.last=None
    def estimate_points(self,points,total_samples,stamp):
        p=np.asarray(points,dtype=float).reshape(-1,3); finite=p[np.all(np.isfinite(p),axis=1)]
        ratio=len(finite)/max(1,int(total_samples))
        if len(finite)<12 or ratio<self.min_valid_ratio:return ClearanceEstimate(False,'insufficient valid structure depth',stamp=float(stamp),inlier_ratio=ratio)
        center=np.median(finite,axis=0); distances=np.linalg.norm(finite-center,axis=1); med=np.median(distances); mad=np.median(np.abs(distances-med)); robust=finite[distances<=med+3.*1.4826*max(mad,1e-6)]
        if len(robust)<10:return ClearanceEstimate(False,'inconsistent wall samples',stamp=float(stamp),inlier_ratio=len(robust)/len(finite))
        origin=robust.mean(axis=0); _,_,vh=np.linalg.svd(robust-origin,full_matrices=False); normal=vh[-1]; residual=np.abs((robust-origin)@normal); inliers=robust[residual<=self.max_residual_m]; inlier_ratio=len(inliers)/len(finite)
        if len(inliers)<10 or inlier_ratio<self.min_inlier_ratio:return ClearanceEstimate(False,'no dominant wall plane',stamp=float(stamp),inlier_ratio=inlier_ratio)
        origin=inliers.mean(axis=0); _,_,vh=np.linalg.svd(inliers-origin,full_matrices=False); normal=vh[-1]
        if abs(normal[2])>self.max_normal_z:return ClearanceEstimate(False,'water-dominated or impossible plane orientation',stamp=float(stamp),inlier_ratio=inlier_ratio)
        signed=float(normal@origin)
        if signed<0:normal=-normal; signed=-signed
        closest=normal*signed
        if closest[0]<=0 or abs(normal[0])<self.min_forward_normal:return ClearanceEstimate(False,'wall plane is not forward-facing',stamp=float(stamp),inlier_ratio=inlier_ratio)
        wall=float(signed); bow=wall-self.bow_extent_m*abs(float(normal[0]))
        if bow<-.1:return ClearanceEstimate(False,'impossible negative bow clearance',stamp=float(stamp),inlier_ratio=inlier_ratio)
        if self.last is not None and abs(wall-self.last.wall_distance_base_m)>self.max_jump_m:return ClearanceEstimate(False,'impossible wall-distance jump',stamp=float(stamp),inlier_ratio=inlier_ratio)
        result=ClearanceEstimate(True,'valid registered-depth wall plane',wall,bow,float(stamp),inlier_ratio); self.last=result; return result

def anchor_structure_points(depth,K,left_corners,right_corners,optical_to_base,min_depth=.25,max_depth=12.,band_scale=1.5,sample_stride=4):
    """Back-project an anchor-derived baseline band, excluding marker squares."""
    depth=np.asarray(depth,float); K=np.asarray(K,float).reshape(3,3); transform=np.asarray(optical_to_base,float).reshape(4,4)
    left=np.asarray(left_corners,float).reshape(4,2); right=np.asarray(right_corners,float).reshape(4,2)
    lc=left.mean(axis=0); rc=right.mean(axis=0); axis=rc-lc; span=np.linalg.norm(axis)
    if span<=1:return np.empty((0,3)),0
    tangent=axis/span; normal=np.array((-tangent[1],tangent[0]));
    if normal[1]<0:normal=-normal
    side=np.median([np.linalg.norm(x-np.roll(x,-1,axis=0),axis=1).mean() for x in (left,right)])
    half=max(side*.5,2.); far=max(side*float(band_scale),half+1.)
    polygon=np.asarray((lc-normal*half,rc-normal*half,rc+normal*far,lc+normal*far))
    mask=np.zeros(depth.shape[:2],np.uint8); cv2.fillConvexPoly(mask,np.rint(polygon).astype(np.int32),1)
    cv2.fillConvexPoly(mask,np.rint(left).astype(np.int32),0); cv2.fillConvexPoly(mask,np.rint(right).astype(np.int32),0)
    ys,xs=np.nonzero(mask); total=len(xs)
    if not total:return np.empty((0,3)),0
    pick=np.arange(0,total,max(1,int(sample_stride))); ys=ys[pick]; xs=xs[pick]; z=depth[ys,xs]
    valid=np.isfinite(z)&(z>=min_depth)&(z<=max_depth); xs=xs[valid]; ys=ys[valid]; z=z[valid]
    optical=np.column_stack(((xs-K[0,2])*z/K[0,0],(ys-K[1,2])*z/K[1,1],z,np.ones_like(z)))
    base=(transform@optical.T).T[:,:3]
    return base,total

def transform_to_matrix(transform):
    """Convert geometry_msgs Transform to a 4x4 matrix without extra TF dependencies."""
    q=transform.rotation; x,y,z,w=float(q.x),float(q.y),float(q.z),float(q.w); n=x*x+y*y+z*z+w*w
    if n<=1e-12:raise ValueError('invalid transform quaternion')
    s=2./n
    rotation=np.array(((1-s*(y*y+z*z),s*(x*y-z*w),s*(x*z+y*w)),(s*(x*y+z*w),1-s*(x*x+z*z),s*(y*z-x*w)),(s*(x*z-y*w),s*(y*z+x*w),1-s*(x*x+y*y))))
    matrix=np.eye(4); matrix[:3,:3]=rotation; matrix[:3,3]=(transform.translation.x,transform.translation.y,transform.translation.z); return matrix
