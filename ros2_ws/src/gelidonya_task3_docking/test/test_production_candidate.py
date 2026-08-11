import math
import os
from pathlib import Path
import subprocess

import numpy as np
import pytest

from gelidonya_task3_docking.controller import Command
from gelidonya_task3_docking.final_clearance import ClearanceEstimate,FinalClearanceEstimator
from gelidonya_task3_docking.geometry import BerthMetricEstimate
from gelidonya_task3_docking.parallel_geometry import Task32ParallelEstimator,select_parallel_heading
from gelidonya_task3_docking.production_control import center_berth_command,normal_approach_command,final_approach_command
from gelidonya_task3_docking.production_safety import ModeTransitionHandshake,evaluate_actuation_gate,motion_state_allowed
from gelidonya_task3_docking.rover_interface import RoverStatus,ros_command_to_body_ned
from gelidonya_task3_docking.state_machine import Task31,Task32
from gelidonya_task3_docking.run_recording import CORE_TOPICS

ROOT=Path(__file__).parents[4]
PACKAGE=Path(__file__).parents[1]


@pytest.mark.parametrize('vx,yaw,expected',( (.2,.1,(.2,0.,-.1)),(-.2,-.1,(-.2,0.,.1)) ))
def test_ros_to_body_ned_boundary(vx,yaw,expected):
    assert ros_command_to_body_ned(vx,yaw)==pytest.approx(expected)


def test_mode_handshake_requires_confirmation_and_times_out():
    handshake=ModeTransitionHandshake(2.,.5); handshake.begin('GUIDED','task',0.)
    assert handshake.tick('AUTO',0.)=='request'; handshake.note_request(0.)
    assert handshake.tick('AUTO',.2)=='waiting'
    assert handshake.tick('GUIDED',.3)=='confirmed'
    timeout=ModeTransitionHandshake(1.,.2); timeout.begin('HOLD','fault',0.)
    assert timeout.tick('AUTO',1.)=='timeout'


def gate(state,**overrides):
    values=dict(environment_enabled=True,ros_enabled=True,fcu_fresh=True,status=RoverStatus(True,True,'GUIDED'),authority=True,mission_valid=True,gps_fresh=True,sensors_fresh=True,geometry_valid=True,context_valid=True,failsafe=False,task='31',state=state); values.update(overrides); return evaluate_actuation_gate(**values)


def test_explicit_motion_whitelist_and_every_gate_fails_closed():
    assert gate(Task31.CENTER_BERTH).allowed
    for state in Task31:
        assert gate(state).allowed==motion_state_allowed('31',state)
    for key in ('environment_enabled','ros_enabled','fcu_fresh','authority','mission_valid','gps_fresh','sensors_fresh','geometry_valid','context_valid'):
        assert not gate(Task31.CENTER_BERTH,**{key:False}).allowed
    assert not gate(Task31.CENTER_BERTH,failsafe=True).allowed
    assert not gate(Task31.CENTER_BERTH,status=RoverStatus(True,True,'AUTO')).allowed


def metric(lateral=0.,yaw=0.,distance=2.):return BerthMetricEstimate(True,'valid',(distance,lateral,0.),distance,lateral,yaw)


def test_task31_center_and_approach_are_nonholonomic_with_both_signs():
    left=center_berth_command(metric(.3,.1)); right=center_berth_command(metric(-.3,-.1))
    assert left.vy==right.vy==0.; assert left.yaw_rate>0 and right.yaw_rate<0
    assert normal_approach_command(metric(.1,.1)).yaw_rate>0
    assert normal_approach_command(metric(-.1,-.1)).yaw_rate<0
    assert normal_approach_command(None)==Command()


def test_final_approach_slows_and_stops_at_clearance():
    far=ClearanceEstimate(True,'ok',2.,1.475,1.); near=ClearanceEstimate(True,'ok',1.,.42,1.)
    assert final_approach_command(far,.4,.08,metric()).vx>final_approach_command(near,.4,.08,metric()).vx
    assert final_approach_command(ClearanceEstimate(True,'ok',1.,.4,1.),.4,.08,metric()).vx==0.
    assert final_approach_command(None,.4,.08,metric())==Command()


def wall_points(x=2.,count=20):
    return np.asarray([(x,y,z) for y in np.linspace(-1,1,count) for z in np.linspace(-.4,.4,count)])


def test_wall_plane_and_bow_conversion_sparse_water_jump_and_stale_contract():
    estimator=FinalClearanceEstimator(); result=estimator.estimate_points(wall_points(),400,1.)
    assert result.valid; assert result.wall_distance_base_m==pytest.approx(2.,abs=.01); assert result.bow_clearance_m==pytest.approx(1.475,abs=.01)
    assert not FinalClearanceEstimator().estimate_points([(2,0,0)],100,1.).valid
    water=np.asarray([(x,y,0.) for x in np.linspace(1,3,20) for y in np.linspace(-1,1,20)])
    assert 'orientation' in FinalClearanceEstimator().estimate_points(water,400,1.).reason
    jump=estimator.estimate_points(wall_points(3.),400,2.); assert not jump.valid and 'jump' in jump.reason


def observe_parallel(estimator,stamp=1.):
    estimator.observe('parallel','left',(2.,1.,0.),True,stamp); estimator.observe('parallel','middle',(2.,0.,0.),True,stamp); estimator.observe('parallel','right',(2.,-1.,0.),True,stamp)


def test_task32_requires_three_initial_then_allows_brief_two_anchor_maintenance():
    estimator=Task32ParallelEstimator(); estimator.observe('parallel','left',(2,1,0),True,1.); estimator.observe('parallel','middle',(2,0,0),True,1.)
    assert not estimator.estimate(1.1).valid
    observe_parallel(estimator); first=estimator.estimate(1.1); assert first.valid
    estimator.observe('parallel','right',(2,-1,0),False,1.2); assert estimator.estimate(1.2).valid
    assert not estimator.estimate(2.1).valid


def test_parallel_heading_toward_gps12_is_mirror_invariant_and_bench_overrides_exist():
    heading,turn,_=select_parallel_heading(math.pi/2,(0,1),'toward_gps12'); assert heading==pytest.approx(math.pi/2) and turn=='left'
    mirrored,turn2,_=select_parallel_heading(math.pi/2,(0,-1),'toward_gps12'); assert abs(abs(mirrored)-math.pi/2)<1e-6 and turn2=='right'
    assert select_parallel_heading(math.pi/2,(1,0),'force_left')[1]=='left'
    assert select_parallel_heading(math.pi/2,(1,0),'force_right')[1]=='right'


def test_competition_runtime_and_mavros_url_and_systemd_are_passive():
    wrapper=(ROOT/'run_task3_competition.sh').read_text(); launch=(PACKAGE/'launch'/'task3_docking.launch.py').read_text(); service=(ROOT/'deploy'/'gelidonya-task3.service').read_text(); default=(ROOT/'deploy'/'gelidonya-task3.default').read_text()
    assert 'exec env -i' in wrapper and '${TASK3_ACTUATION:-0}' in wrapper
    assert 'task_mode:=auto_sequence' in wrapper and wrapper.count('start_zed:=true')==1
    url='serial:///dev/serial/by-id/usb-FTDI_FT232R_USB_UART_A50285BI-if00-port0:115200'
    assert url in wrapper and url in launch
    assert "'apm.launch'" in launch and 'apm.launch.py' not in launch
    assert "'namespace':'mavros'" in launch
    assert 'EnvironmentFile=-/etc/default/gelidonya-task3' in service
    assert default.strip()=='TASK3_ACTUATION=0'
    assert 'ros2_ws/install/setup.bash' in wrapper
    assert 'for required_package in gelidonya_task3_interfaces gelidonya_task3_docking' in wrapper


def test_interface_manifest_is_ros2_ament_interface_package():
    manifest=(ROOT/'ros2_ws/src/gelidonya_task3_interfaces/package.xml').read_text()
    cmake=(ROOT/'ros2_ws/src/gelidonya_task3_interfaces/CMakeLists.txt').read_text()
    assert '<build_type>ament_cmake</build_type>' in manifest
    assert '<member_of_group>rosidl_interface_packages</member_of_group>' in manifest
    assert 'find_package(rosidl_default_generators REQUIRED)' in cmake
    assert 'rosidl_generate_interfaces(' in cmake


def test_installed_interface_packages_resolve_when_install_exists():
    install=ROOT/'ros2_ws/install/setup.bash'
    if not install.exists():
        pytest.skip('install tree not built yet')
    command=f'''set -e
source /opt/ros/humble/setup.bash
source {install}
ros2 pkg prefix gelidonya_task3_interfaces
ros2 interface show gelidonya_task3_interfaces/msg/MarkerObservation
ros2 interface show gelidonya_task3_interfaces/msg/DockingTarget
'''
    environment={key:value for key,value in os.environ.items() if key not in ('AMENT_PREFIX_PATH','COLCON_PREFIX_PATH','CMAKE_PREFIX_PATH','PYTHONPATH')}
    result=subprocess.run(['/bin/bash','--noprofile','--norc','-c',command],env=environment,text=True,capture_output=True,timeout=20)
    assert result.returncode==0,result.stderr
    assert 'stereo_point' in result.stdout and 'normal_distance_m' in result.stdout


def test_core_topics_are_low_bandwidth_and_include_production_diagnostics():
    required={'/task3/mavros_cmd_debug','/task3/actuation_gate','/task3/actuation_gate_reason','/task3/requested_mode','/task3/mode_transition_state','/task3/wall_clearance_valid','/task3/bow_wall_clearance_m','/task3/parallel_estimate_valid','/task3/parallel_target_heading','/task3/failsafe_latched'}
    assert required.issubset(CORE_TOPICS)
    assert not any(any(term in topic.lower() for term in ('image','depth','pointcloud')) for topic in CORE_TOPICS)


def test_no_forbidden_vehicle_control_api_added():
    sources='\n'.join(path.read_text().lower() for path in (PACKAGE/'gelidonya_task3_docking').glob('*.py'))
    for forbidden in ('commandlong','commandbool','overridercin','arming(', 'disarm(', 'servo_function','param set'):
        assert forbidden not in sources
    assert 'task32_hold_sec\':5.' in sources
