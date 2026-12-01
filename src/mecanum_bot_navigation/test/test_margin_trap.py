"""Regression from the exact live snapshot shown in the stuck-drone screenshot."""
import importlib.util
import math
from pathlib import Path
from types import SimpleNamespace as NS
import numpy as np
import pytest

from mecanum_bot_navigation import autonomous_mission as production
from mecanum_bot_navigation.autonomous_mission import Mission
from mecanum_bot_navigation.grid_utils import world_to_grid
from mecanum_bot_navigation.mission_policy import MarginEscape,MissionDeadline
from mecanum_bot_navigation.navigation import scan_disc_clear,metric_segment_clear

ROOT=Path(__file__).resolve().parents[3]
spec=importlib.util.spec_from_file_location('margin_fixture',ROOT/'tools/replay_margin_trap.py')
helper=importlib.util.module_from_spec(spec);spec.loader.exec_module(helper)


def captured_node(monkeypatch):
    node,commands,_=helper.fixture(Path(__file__).parent/'data/live_margin_trap.npz')
    monkeypatch.setattr(production.rclpy,'ok',lambda:True)
    return node,commands,world_to_grid(*node.pose[:2],node.map.info)


def test_live_trap_produces_bounded_command_away_from_map_wall(monkeypatch):
    node,commands,start=captured_node(monkeypatch)
    assert not node.physical_free[start] and node.body_free[start]
    node.recovery(1.,start)
    cmd=commands[-1];speed=math.hypot(cmd.linear.x,cmd.linear.y)
    assert 0<speed<=.06 and node.margin_escape.started==1.
    vx=math.cos(node.pose[2])*cmd.linear.x-math.sin(node.pose[2])*cmd.linear.y
    assert vx>0, 'Must increase clearance from the false left-side margin obstruction'
    refuge=node.recovery_targets[-1];cell=world_to_grid(*refuge,node.map.info)
    assert node.free[cell] and node.home_component_mask[cell]
    assert node.clear(node.pose[:2],refuge,physical='escape')
    assert any(e['event']=='scan_confirmed_margin_escape' for e in node.events)


@pytest.mark.parametrize('bad_range',[.27,.1,math.nan,-math.inf])
def test_bad_or_too_close_scan_prevents_margin_escape(monkeypatch,bad_range):
    node,commands,start=captured_node(monkeypatch)
    node.scan.ranges[7]=bad_range
    node.recovery(1.,start)
    assert commands[-1].linear.x==commands[-1].linear.y==0.
    assert node.margin_escape.started is None


def test_occupied_body_footprint_cannot_be_overridden_by_clear_scan(monkeypatch):
    node,commands,start=captured_node(monkeypatch)
    node.body_free[start]=False
    node.recovery(1.,start)
    assert commands[-1].linear.x==commands[-1].linear.y==0.
    assert node.margin_escape.started is None


def test_unknown_inside_body_footprint_remains_blocked(monkeypatch):
    node,commands,start=captured_node(monkeypatch)
    g=np.array(node.map.data).reshape(node.grid.shape)
    g[start[0]+4,start[1]]=-1
    node.map.data=g.ravel();node.map_revision+=1
    Mission.process_map(node)
    assert node.grid[start]==0 and not node.body_free[start]
    node.recovery(1.,start)
    assert commands[-1].linear.x==commands[-1].linear.y==0.


def test_escape_budget_cannot_restart_when_still_in_same_recovery(monkeypatch):
    node,commands,start=captured_node(monkeypatch)
    node.recovery(1.,start)
    node.recovery(6.,start)
    assert commands[-1].linear.x==commands[-1].linear.y==0.
    assert node.margin_escape.started==1.


def test_escape_speed_cap_also_limits_old_acceleration_state(monkeypatch):
    node,commands,start=captured_node(monkeypatch)
    node.recovery(1.,start)
    node.previous_world=(.4,0.)
    node.recovery(1.1,start)
    assert math.hypot(commands[-1].linear.x,commands[-1].linear.y)<=.06+1e-12


@pytest.mark.parametrize('stale_stamp',[False,True])
def test_margin_escape_requires_scan_arrival_and_timestamp_under_200ms(monkeypatch,stale_stamp):
    from rclpy.time import Time
    node,commands,start=captured_node(monkeypatch)
    if stale_stamp:node.scan.header.stamp=Time(seconds=.5).to_msg()
    else:node.scan_time=.5
    node.recovery(1.,start)
    assert commands[-1].linear.x==commands[-1].linear.y==0.
    assert node.margin_escape.started is None


def test_escape_distance_and_time_bounds_and_full_scan_coverage():
    policy=MarginEscape()
    assert policy.permit(10.,(0.,0.),True,True)
    assert policy.permit(14.,(.3,0.),True,True)
    assert not policy.permit(14.,(.36,0.),True,True)
    assert not policy.contains((.36,0.))
    assert not policy.permit(15.,(0.,0.),True,True)
    assert scan_disc_clear([1.]*360,2*math.pi/359,.12,.28)
    assert not scan_disc_clear([1.]*180,math.pi/179,.12,.28)
    assert not scan_disc_clear([1.]*360,0.,.12,.28)
    assert not scan_disc_clear([1.]*360,math.nan,.12,.28)


def test_exact_body_sweep_handles_subcell_pose_and_corner_clearance():
    grid=np.zeros((12,12),dtype=int);grid[5,3]=100
    # The cell centre at column 6.5 would clear a 0.25m radius, but this
    # continuous pose is closer to the occupied rectangle than that centre.
    assert not metric_segment_clear(grid,(5.5,6.2),(5.5,6.2),.25,.1)
    assert metric_segment_clear(grid,(5.5,6.7),(8.,6.7),.25,.1)
    assert not metric_segment_clear(grid,(3.,5.),(7.,5.),.15,.1)
    grid[5,3]=-1
    assert not metric_segment_clear(grid,(5.5,6.2),(5.5,6.2),.25,.1)
    assert not metric_segment_clear(grid,(.5,.5),(1.,1.),.25,.1)


def test_recovery_timeout_has_one_owner_instead_of_double_counting(monkeypatch):
    from mecanum_bot_navigation.recovery_policy import ProgressWatchdog
    calls=[]
    params={'total_mission_budget':1680.,'stuck_timeout':12.,'mission_budget':1500.}
    info=NS(resolution=1.,origin=NS(position=NS(x=0.,y=0.),orientation=NS(x=0.,y=0.,z=0.,w=1.)))
    node=NS(last_tick=12.9,status=NS(publish=lambda message:None),state='RECOVERY',
            recovery_return_state='EXPLORATION',reason='',completion_reason='',started=0.,docking=False,progress_watchdog=ProgressWatchdog(12.),
            replans=0,velocity=0.,memory=NS(completed=[],reject=lambda *args:calls.append('reject')),
            candidate_count=0,route=[],dock_pose=None,active_clearance=.3,
            home_connected=True,home_route_distance=1.,motion_limit_reason='stopped',
            p=lambda key:params[key],localization=lambda now:True,sensors_ready=lambda now:True,
            home=(0.,0.,0.),pose=(1.,1.,0.),process_map=lambda:False,map=NS(info=info),
            recovery_policy=NS(normal_progress=lambda *args:None,failure=lambda:calls.append('failure')),
            progress_time=0.,last_actual_motion=0.,last_visual=13.,last_save=13.,
            exploration_started=0.,deadline=MissionDeadline(),active_goal=None,events=[],
            recovery=lambda now,start:calls.append('recovery'),stop=lambda:None,recoveries=0)
    monkeypatch.setattr(production.time,'monotonic',lambda:13.)
    Mission.tick(node)
    assert calls==['recovery']
