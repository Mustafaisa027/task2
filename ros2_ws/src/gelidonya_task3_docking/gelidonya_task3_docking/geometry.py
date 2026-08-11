import math
import numpy as np
from dataclasses import dataclass


@dataclass(frozen=True)
class BerthAnchorObservation:
    point: tuple
    stamp: float
    stereo_valid: bool


@dataclass(frozen=True)
class BerthMetricEstimate:
    valid: bool
    reason: str
    center: tuple = (float('nan'),) * 3
    dock_distance: float = float('nan')
    lateral_error: float = float('nan')
    yaw_error: float = float('nan')


class Task31BerthEstimator:
    """Raw selected-berth geometry from fresh registered-depth base_link points."""
    PAIRS = {'left': ('left', 'middle'), 'right': ('middle', 'right')}

    def __init__(self, obs_timeout_sec=0.75, pair_max_skew_sec=0.20):
        if obs_timeout_sec <= 0.0 or pair_max_skew_sec < 0.0:
            raise ValueError('berth estimate freshness parameters are invalid')
        self.obs_timeout_sec = float(obs_timeout_sec)
        self.pair_max_skew_sec = float(pair_max_skew_sec)
        self.anchors = {}

    def reset(self):
        self.anchors.clear()

    def observe(self, task, position, point, stereo_valid, stamp):
        # Only unambiguous normal-berth semantic positions participate.
        if task != 'berth' or position not in ('left', 'middle', 'right'):
            return False
        values = tuple(float(value) for value in point)
        self.anchors[position] = BerthAnchorObservation(
            values, float(stamp), bool(stereo_valid))
        return True

    def estimate(self, selected_berth, now):
        if selected_berth == 'none' or selected_berth is None:
            return BerthMetricEstimate(False, 'no selected berth')
        pair = self.PAIRS.get(selected_berth)
        if pair is None:
            return BerthMetricEstimate(False, 'invalid selected berth')
        observations = []
        for anchor in pair:
            observation = self.anchors.get(anchor)
            if observation is None:
                return BerthMetricEstimate(False, f'waiting for {anchor} anchor')
            observations.append(observation)
        left, right = observations
        ages = (float(now) - left.stamp, float(now) - right.stamp)
        if any(age < 0.0 or age > self.obs_timeout_sec for age in ages):
            return BerthMetricEstimate(False, 'stale anchor observation')
        if abs(left.stamp - right.stamp) > self.pair_max_skew_sec:
            return BerthMetricEstimate(False, 'anchor timestamp skew')
        points = np.asarray((left.point, right.point), dtype=float)
        if not left.stereo_valid or not right.stereo_valid or not np.all(np.isfinite(points)):
            return BerthMetricEstimate(False, 'invalid stereo point')
        baseline = points[1] - points[0]
        width = float(np.linalg.norm(baseline))
        if not np.isfinite(width) or width <= np.finfo(float).eps * max(1.0, float(np.max(np.abs(points)))):
            return BerthMetricEstimate(False, 'degenerate berth geometry')
        center = 0.5 * (points[0] + points[1])
        # B points from the semantic left boundary to the right boundary.
        # B=(0,-width,0) is normal entry alignment and therefore zero yaw.
        yaw_error = math.atan2(float(baseline[0]), -float(baseline[1]))
        return BerthMetricEstimate(
            True, f'valid {selected_berth} berth estimate', tuple(center),
            float(center[0]), float(center[1]), yaw_error)

def berth_geometry(points, offset=(0,0,0), normal_sign=1.):
    """Returns center, tangent, horizontal normal. Pair midpoint is entrance center."""
    p=[np.asarray(x,float) for x in points]
    center=np.mean(p,axis=0)+np.asarray(offset,float)
    if len(p)>=2:
        t=p[1]-p[0]; t[2]=0.; n=np.linalg.norm(t)
        if n<1e-6: return None
        tangent=t/n
    else: tangent=np.array([0.,1.,0.])
    normal=normal_sign*np.array([tangent[1],-tangent[0],0.])
    return center,tangent,normal,math.atan2(normal[1],normal[0])

def parallel_errors(marker, tangent, normal, desired_standoff):
    p=np.asarray(marker,float); t=np.asarray(tangent,float); n=np.asarray(normal,float)
    return float(p@n-desired_standoff),float(p@t),math.atan2(t[1],t[0])
