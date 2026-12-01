import importlib.util
from pathlib import Path
from types import SimpleNamespace as NS
import math
import numpy as np
from mecanum_bot_navigation.local_costmap import connectivity_view_goal
from mecanum_bot_navigation.navigation import GridPlanner
from mecanum_bot_navigation.navigation import scan_segment_clear,frontier_goals,ExplorationMemory
from mecanum_bot_navigation.astar_planner import inflate_obstacles_metric
from mecanum_bot_navigation.grid_utils import world_to_grid
from mecanum_bot_navigation import autonomous_mission as production

ROOT=Path(__file__).resolve().parents[3]
import sys
sys.path.insert(0,str(ROOT/'tools'))
from replay_connectivity_gap import captured_fixture


def test_captured_live_gap_gets_safe_observation_motion_instead_of_static_wait(monkeypatch):
    node,commands,_=captured_fixture();monkeypatch.setattr(production.rclpy,'ok',lambda:True)
    start=world_to_grid(*node.pose[:2],node.map.info)
    assert not node.home_connected and node.free[start]
    node.connectivity_recovery(1.,start)
    assert node.connectivity_goal is not None and node.connectivity_stage_count==1
    assert 0<math.hypot(commands[-1].linear.x,commands[-1].linear.y)<=.15
    points=[node.pose[:2]]+node.route
    assert all(node.clear(a,b) for a,b in zip(points,points[1:]))
    assert not node.failures


def test_remote_blockage_viewpoint_stays_in_current_normal_component():
    body=np.zeros((25,100),dtype=bool);body[5:20,2:98]=True
    normal=body.copy();normal[:,60:64]=False
    goal=connectivity_view_goal(normal,body,(12,10),(12,90),.05)
    assert goal is not None and goal[1]<60 and normal[goal]
    assert GridPlanner(normal).path((12,10),goal)
    assert GridPlanner(normal).path((12,10),(12,90)) is None


def test_unknown_or_physical_barrier_cannot_be_used_even_for_guide():
    body=np.ones((10,30),dtype=bool);body[:,15]=False
    assert connectivity_view_goal(body,body,(5,2),(5,25),.05) is None


def test_observation_is_not_requested_when_home_is_connected():
    free=np.ones((10,30),dtype=bool)
    assert connectivity_view_goal(free,free,(5,2),(5,25),.05) is None


def test_observation_replans_do_not_reset_absolute_time_limit(monkeypatch):
    node,commands,_=captured_fixture();monkeypatch.setattr(production.rclpy,'ok',lambda:True)
    start=world_to_grid(*node.pose[:2],node.map.info)
    node.connectivity_recovery(1.,start)
    node.connectivity_recovery(121.,start)
    assert node.failures==['HOME connectivity observation exceeded 120 seconds']
    assert node.connectivity_failure_since==1.


def test_temporary_full_obstruction_waits_safely_for_absolute_deadline(monkeypatch):
    node,commands,_=captured_fixture();monkeypatch.setattr(production.rclpy,'ok',lambda:True)
    monkeypatch.setattr(production,'connectivity_view_goal',lambda *args:None)
    start=world_to_grid(*node.pose[:2],node.map.info)
    node.connectivity_recovery(1.,start)
    node.connectivity_recovery(21.,start)
    assert not node.failures and node.connectivity_goal is None
    assert not any((commands[-1].linear.x,commands[-1].linear.y,commands[-1].angular.z))
    node.connectivity_recovery(121.,start)
    assert node.failures==['HOME connectivity observation exceeded 120 seconds']


def test_observation_dwell_is_not_an_uncommanded_motion_failure(monkeypatch):
    node,commands,_=captured_fixture();monkeypatch.setattr(production.rclpy,'ok',lambda:True)
    start=world_to_grid(*node.pose[:2],node.map.info)
    node.connectivity_recovery(1.,start)
    node.pose=(*node.connectivity_goal,node.pose[2])
    node.connectivity_recovery(2.,start)
    node.connectivity_recovery(22.,start)
    assert not node.failures
    assert not any((commands[-1].linear.x,commands[-1].linear.y,commands[-1].angular.z))


def test_failed_frontier_cooldown_is_temporary_and_bounded():
    from mecanum_bot_navigation.navigation import FrontierGoal
    memory=ExplorationMemory(retry_seconds=20.)
    goal=FrontierGoal((1,1),(1.,1.),frozenset({(2,2)}),1.)
    memory.reject(goal,10.)
    assert memory.cooldown_remaining(16.)==14.
    assert not memory.eligible(goal.world,goal.unknown_cells,16.)
    assert memory.cooldown_remaining(30.)==0.
    assert memory.eligible(goal.world,goal.unknown_cells,30.)


def test_live_scan_cruise_requires_clear_entire_capsule_and_valid_coverage():
    angles=-math.pi+np.arange(360)*2*math.pi/360
    side=np.abs(np.sin(angles));ranges=np.full(360,np.inf)
    valid=side>1e-9;ranges[valid]=.5/side[valid];ranges[ranges>12]=np.inf
    assert scan_segment_clear(ranges,-math.pi,2*math.pi/360,.12,12.,(.65,0.),.35)
    assert not scan_segment_clear(ranges,-math.pi,2*math.pi/360,.12,12.,(.65,.3),.35)
    ranges[180]=.7
    assert not scan_segment_clear(ranges,-math.pi,2*math.pi/360,.12,12.,(.65,0.),.35)
    ranges[180]=np.nan
    assert not scan_segment_clear(ranges,-math.pi,2*math.pi/360,.12,12.,(.65,0.),.35)


def test_long_frontier_cluster_cannot_hide_its_reachable_observation_point():
    d=np.load(Path(__file__).parent/'data/long_frontier_projection.npz')
    g=d['planning_grid'];res=float(d['resolution']);ox,oy,_=d['origin'];pose=d['current']
    start=(math.floor((pose[1]-oy)/res),math.floor((pose[0]-ox)/res))
    free=(g==0)&~inflate_obstacles_metric(g,.35,res)&~inflate_obstacles_metric(np.where(g<0,100,0),.25,res)
    world=lambda c:(ox+(c[1]+.5)*res,oy+(c[0]+.5)*res)
    goals,_=frontier_goals(g,free,start,res,world,ExplorationMemory(),0.)
    assert goals and max(goal.world[0] for goal in goals)>pose[0]+1.


def test_cruise_speed_upgrade_needs_both_fresh_arrival_and_fresh_stamp(monkeypatch):
    from rclpy.time import Time
    from rclpy.clock import ClockType
    angles=-math.pi+np.arange(360)*2*math.pi/360
    side=np.abs(np.sin(angles));ranges=np.full(360,np.inf)
    valid=side>1e-9;ranges[valid]=.5/side[valid];ranges[ranges>12]=np.inf
    params=dict(speed=.45,tight_space_speed=.2,narrow_space_speed=.15,
                scan_cruise_speed=.3,robot_radius=.25,safety_margin=.1)
    scan=NS(ranges=ranges,angle_min=-math.pi,angle_increment=2*math.pi/360,
            range_min=.12,range_max=12.,header=NS(stamp=Time(seconds=100.).to_msg()))
    node=NS(p=lambda key:params[key],pose=(10.5,10.5,0.),fractional=lambda p:(p[1],p[0]),
            preferred_free=np.zeros((30,30),dtype=bool),active_clearance=.3,velocity=.15,
            scan=scan,scan_time=100.,get_clock=lambda:NS(now=lambda:Time(seconds=100.,clock_type=ClockType.ROS_TIME)))
    monkeypatch.setattr(production.time,'monotonic',lambda:100.)
    assert production.Mission.tracking_speed(node,(11.15,10.5))==.3
    monkeypatch.setattr(production.time,'monotonic',lambda:100.3)
    assert production.Mission.tracking_speed(node,(11.15,10.5))==.15
    monkeypatch.setattr(production.time,'monotonic',lambda:100.)
    scan.header.stamp=Time(seconds=99.).to_msg()
    assert production.Mission.tracking_speed(node,(11.15,10.5))==.15
