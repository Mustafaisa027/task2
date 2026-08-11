import numpy as np
from gelidonya_task3_docking.targeting import resolve_berth,resolve_parallel,TemporalLock
from gelidonya_task3_docking.depth_fusion import robust_depth
from gelidonya_task3_docking.controller import DockingController
from gelidonya_task3_docking.state_machine import StateMachine,Task31,Task32
from gelidonya_task3_docking.rover_interface import RoverSafety,RoverStatus

def test_berth_pairs(): assert resolve_berth([1,3])=='left' and resolve_berth([7,2])=='middle' and resolve_berth([0,1])=='right'
def test_id1_ambiguous(): assert resolve_berth([1]) is None
def test_parallel_ids(): assert [resolve_parallel([x]) for x in (6,5,4)]==['left','middle','right']
def test_conflicts(): assert resolve_berth([0,1,3]) is None and resolve_parallel([4,5]) is None
def test_lock_and_loss():
    x=TemporalLock(3,.5,2.); assert x.update('left',0) is None; x.update('left',.1); assert x.update('left',.2)=='left'; assert x.update('right',.3)=='left'; assert x.loss(.8)=='soft'; assert x.loss(2.2)=='hard'
def test_depth_median_outlier_backprojection():
    d=np.full((20,20),2.); d[8,8]=100.; K=np.array([[10,0,10],[0,10,10],[0,0,1.]])
    r=robust_depth(d,[[5,5],[15,5],[15,15],[5,15]],K); assert r.valid and abs(r.depth_m-2)<1e-6 and np.allclose(r.point_optical,(0,0,2))
def test_invalid_depth():
    d=np.full((10,10),np.nan); assert not robust_depth(d,[[1,1],[8,1],[8,8],[1,8]],np.eye(3)).valid
def test_controller_saturation_and_vy():
    c=DockingController(surge_accel=100,yaw_accel=100); q=c.limit(5,5,1); assert q.vx==.35 and q.yaw_rate==.35 and q.vy==0
def test_task31_hold_reverse():
    s=StateMachine('31'); s.set(Task31.HOLD_10_SEC,1); assert s.step31('',10.9)==Task31.HOLD_10_SEC; assert s.step31('',11)==Task31.REVERSE_EXIT; assert s.step31('safe',12)==Task31.CLEAR_DOCK
def test_task32_hold_forward():
    s=StateMachine('32'); s.set(Task32.HOLD_5_SEC,2); assert s.step32('',6.9)==Task32.HOLD_5_SEC; assert s.step32('',7)==Task32.FORWARD_EXIT; assert s.step32('safe',8)==Task32.CLEAR_DOCK
def test_manual_override_and_disabled():
    r=RoverSafety(False); status=RoverStatus(True,True,'GUIDED'); r.authority=True; assert not r.may_publish(status)
    r.enabled=True; assert r.may_publish(status); r.update_mode(RoverStatus(True,True,'MANUAL')); assert r.manual and not r.may_publish(status)
def test_mavros_timeout_model(): assert not RoverSafety(True).may_publish(RoverStatus(False,True,'GUIDED'))
