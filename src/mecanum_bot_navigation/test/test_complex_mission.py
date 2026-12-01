"""Captured failure regression and invariants for the 28-minute mission."""
import math
from pathlib import Path
from types import SimpleNamespace as NS
import numpy as np
import pytest

from mecanum_bot_navigation.astar_planner import astar, inflate_obstacles_metric
from mecanum_bot_navigation.mission_policy import ClearancePolicy, MissionDeadline, connected
from mecanum_bot_navigation.navigation import (clearance_penalty, simplify_path,
    segment_clear, ExplorationMemory, FrontierGoal, GridPlanner, lookahead_target, frontier_goals)
from mecanum_bot_navigation.autonomous_mission import Mission


def test_captured_large_maze_disconnect_is_repaired_with_bounded_clearance():
    data=np.load(Path(__file__).parent/'data/complex_disconnected_map.npz')
    grid=data['grid'];res=float(data['resolution']);ox,oy,_=data['origin']
    cell=lambda p:(math.floor((p[1]-oy)/res),math.floor((p[0]-ox)/res))
    start,home=cell(data['current']),cell(data['home'])
    unknown=inflate_obstacles_metric(np.where(grid<0,100,0),.25,res)
    masks=[(r,(grid==0)&~inflate_obstacles_metric(grid,r,res)&~unknown) for r in [.35,.32,.30]]
    assert not connected(masks[0][1],start,home), 'Must reproduce the real failure first'
    radius,free,reachable=ClearancePolicy().select(masks,start,home,0.)
    assert reachable and radius==.32
    cells=astar(np.where(free,0,100),start,home,inflate_radius_cells=0)
    assert cells and cells[-1]==home
    assert all(grid[c]==0 and not unknown[c] for c in cells)
    physical=~inflate_obstacles_metric(grid,.25,res)
    assert all(physical[c] for c in cells)


def test_clearance_hysteresis_requires_continuously_healthy_nominal_map():
    nominal=np.ones((5,5),dtype=bool);narrow=nominal.copy()
    broken=nominal.copy();broken[:,2]=False
    policy=ClearancePolicy(hold_seconds=15.)
    args=((2,0),(2,4))
    assert policy.select([(.35,broken),(.32,narrow)],*args,0.)[0]==.32
    assert policy.select([(.35,nominal),(.32,narrow)],*args,10.)[0]==.32
    assert policy.select([(.35,broken),(.32,narrow)],*args,14.)[0]==.32
    assert policy.select([(.35,nominal),(.32,narrow)],*args,20.)[0]==.32
    assert policy.select([(.35,nominal),(.32,narrow)],*args,30.)[0]==.35


def test_clearance_policy_never_invents_connection_through_unknown_or_walls():
    free=np.ones((5,5),dtype=bool);free[:,2]=False
    _,mask,reachable=ClearancePolicy().select([(.35,free),(.30,free)],(2,0),(2,4),0.)
    assert not reachable and not mask[2,2]


def test_centre_weighted_route_avoids_corridor_edges_and_keeps_hard_safety():
    free=np.zeros((11,30),dtype=bool);free[1:10,1:29]=True
    preferred=np.zeros_like(free);preferred[4:7,1:29]=True
    penalty=clearance_penalty(free,.05,preferred)
    path=astar(np.where(free,0,100),(2,2),(2,27),inflate_radius_cells=0,traversal_penalty=penalty)
    assert path and max(r for r,c in path)>=4
    assert all(free[c] for c in path)
    compact=simplify_path(path,free,preferred)
    assert len(compact)>2, 'Smoothing must not undo centre preference with an edge shortcut'
    assert all(segment_clear(free,tuple(v+.5 for v in a),tuple(v+.5 for v in b)) for a,b in zip(compact,compact[1:]))
    for bad in [-np.ones_like(penalty),np.full_like(penalty,np.nan),np.zeros((1,1))]:
        with pytest.raises(ValueError):astar(np.where(free,0,100),(2,2),(2,27),traversal_penalty=bad)


def test_return_budget_includes_route_time_docking_and_uncertainty():
    budget=MissionDeadline()
    assert budget.reserve(30.)==290.
    assert not budget.should_return(1300.,1200.,1500.,30.)
    assert budget.should_return(1400.,1300.,1500.,30.)
    assert budget.should_return(1500.,1500.,1500.,1.)
    assert math.isinf(budget.reserve(None))
    with pytest.raises(ValueError):MissionDeadline(return_speed=0.)


def test_recovery_clear_does_not_reset_physical_progress_clock():
    node=NS(state='RECOVERY',recovery_started=0.,recovery_return_state='EXPLORATION',
            p=lambda key:12.,free=np.ones((3,3),dtype=bool),physical_free=np.ones((3,3),dtype=bool),clearance_scores=np.ones((3,3)),stop=lambda:None,
            recovery_policy=NS(clear=lambda valid,now:True),events=[],started=0.,
            progress_time=3.,progress_pose=(0.,0.,0.),pose=(0.,0.,0.))
    Mission.recovery(node,10.,(1,1))
    assert node.state=='EXPLORATION'
    assert node.progress_time==3., 'A stationary recovery must not hide a stall'


def test_stationary_odometry_cannot_gain_progress_from_map_frame_corrections():
    node=NS(motion_anchor=None,progress_time=0.,last_actual_motion=0.,pose=(0.,0.,0.))
    Mission.observe_motion(node,(1.,1.),0.)
    node.pose=(3.,2.,0.)  # SLAM correction; the body has not moved in odometry.
    Mission.observe_motion(node,(1.,1.),10.)
    assert node.progress_time==0.
    Mission.observe_motion(node,(1.2,1.),11.)
    assert node.progress_time==11. and node.last_actual_motion==11.


def test_whole_mission_deadline_stops_even_during_recovery_without_sensors(monkeypatch):
    from mecanum_bot_navigation import autonomous_mission as module
    failures=[]
    node=NS(last_tick=1679.9,status=NS(publish=lambda message:None),state='RECOVERY',
            reason='',started=0.,replans=0,velocity=0.,memory=NS(completed=[]),
            candidate_count=0,route=[],dock_pose=None,active_clearance=.32,
            home_connected=True,home_route_distance=30.,motion_limit_reason='stopped',
            p=lambda key:1680.,fail=failures.append)
    monkeypatch.setattr(module.time,'monotonic',lambda:1680.)
    Mission.tick(node)
    assert failures and 'deadline' in failures[0]


def test_observation_memory_uses_union_of_nearby_observations():
    memory=ExplorationMemory()
    left=frozenset((i,0) for i in range(5));right=frozenset((i,1) for i in range(5))
    memory.complete(FrontierGoal((1,1),(0.,0.),left,0.))
    memory.complete(FrontierGoal((1,2),(.1,0.),right,0.))
    assert not memory.eligible((.05,0.),left|right,100.)
    assert memory.eligible((.05,0.),left|right|frozenset((i,2) for i in range(5)),100.)


def test_cached_solver_matches_independent_astar_on_random_weighted_maps():
    rng=np.random.default_rng(731)
    for _ in range(30):
        free=rng.random((16,19))>.24;free[1,1]=free[-2,-2]=True
        penalty=rng.random(free.shape)*2.
        for weighted in (False,True):
            planner=GridPlanner(free,penalty)
            path=planner.path((1,1),(14,17),weighted)
            reference=astar(np.where(free,0,100),(1,1),(14,17),inflate_radius_cells=0,
                            traversal_penalty=penalty if weighted else None)
            assert (path is None)==(reference is None)
            if path is None:continue
            def cost(route):
                return sum(math.dist(a,b)*(1.+((penalty[a]+penalty[b])/2 if weighted else 0.))
                           for a,b in zip(route,route[1:]))
            assert math.isclose(cost(path),cost(reference),rel_tol=1e-12)
            assert all(segment_clear(free,tuple(v+.5 for v in a),tuple(v+.5 for v in b))
                       for a,b in zip(path,path[1:]))
    blocked=np.eye(2,dtype=bool)
    assert GridPlanner(blocked).path((0,0),(1,1)) is None
    assert GridPlanner(np.ones((1,1),dtype=bool)).path((0,0),(0,0))==[(0,0)]


def test_preferred_lookahead_keeps_margin_but_cannot_deadlock_at_soft_boundary():
    target=lookahead_target((0.,0.),[(1.,0.),(1.,1.)],1.6,
                            lambda a,b:True,lambda a,b:b[1]<.05)
    assert math.dist(target,(1.,0.))<.1
    # There is no usable preferred segment here, but the hard-safe path exists.
    target=lookahead_target((0.,0.),[(0.,0.),(1.,1.)],.65,
                            lambda a,b:True,lambda a,b:math.dist(a,b)<.02)
    assert math.dist((0.,0.),target)>.5


def test_recovery_seeks_clearance_reserve_instead_of_nearest_barely_free_cell():
    free=np.ones((11,11),dtype=bool)
    scores=np.tile([.01,.025,.05,.075,.1,.125,.1,.075,.05,.025,.01],(11,1))
    info=NS(resolution=.05,origin=NS(position=NS(x=0.,y=0.),orientation=NS(x=0.,y=0.,z=0.,w=1.)))
    driven=[]
    node=NS(state='RECOVERY',recovery_started=0.,p=lambda key:.1 if key=='recovery_speed' else 12.,
            free=free,physical_free=free,home_component_mask=free,clearance_scores=scores,map=NS(info=info),
            pose=(.125,.275,0.),clear=lambda *a,**kw:True,
            recovery_policy=NS(clear=lambda valid,now:False),dt=.05,stop=lambda:None,
            drive=lambda target,speed,dt,physical=False:driven.append((target,speed,physical)))
    Mission.recovery(node,1.,(5,2))
    assert driven and driven[0][0][0]>.2
    assert driven[0][1]==.1 and driven[0][2] is True


def test_observation_goal_approaches_frontier_instead_of_stopping_far_behind_it():
    grid=np.full((50,70),100,dtype=int);grid[5:45,5:50]=0;grid[5:45,50:]=-1
    res=.05
    free=(grid==0)&~inflate_obstacles_metric(grid,.35,res)&~inflate_obstacles_metric(np.where(grid<0,100,0),.25,res)
    goals,_=frontier_goals(grid,free,(25,12),res,lambda c:((c[1]+.5)*res,(c[0]+.5)*res),ExplorationMemory(),0.)
    # Remain near the frontier while allowing the new 15 cm soft observation
    # reserve above the 25 cm unknown keepout (plus half a grid cell).
    assert goals and 50*res-goals[0].world[0]<=.45
    assert all(free[g.cell] for g in goals)


def test_return_recovery_is_published_in_return_trajectory():
    published=[]
    node=NS(state='RECOVERY',recovery_return_state='RETURN_TO_HOME',
            explore_path=NS(poses=[]),return_path=NS(poses=[]),pose=(1.,2.,0.),
            home=(0.,0.,0.),memory=NS(completed=[]),home_pub=None,robot_pub=NS(publish=lambda msg:None),visited_pub=None,
            get_clock=lambda:NS(now=lambda:__import__('rclpy.time',fromlist=['Time']).Time(seconds=1.)),
            p=lambda name:{'footprint_length':.35,'footprint_width':.35}[name],
            marker=lambda *args:None,return_pub=NS(publish=lambda path:published.append('return')),
            explore_pub=NS(publish=lambda path:published.append('explore')))
    node.path_message=lambda points:NS(header='map',poses=[NS(pose=NS(position=NS(x=x,y=y))) for x,y in points])
    Mission.visualize(node)
    assert published==['return'] and len(node.return_path.poses)==1 and not node.explore_path.poses
