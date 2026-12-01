"""Regression tests for target churn after route invalidation."""
import math
from types import SimpleNamespace as NS
import numpy as np
from mecanum_bot_navigation.autonomous_mission import Mission
from mecanum_bot_navigation.astar_planner import astar
from mecanum_bot_navigation.navigation import (FrontierGoal, GridPlanner,
    first_route_obstruction, segment_clear)
from mecanum_bot_navigation.planning_policy import GoalRetry, RouteChangeGate
from unittest.mock import patch


def metadata():
    return NS(resolution=.1,origin=NS(position=NS(x=-2.,y=-3.),
              orientation=NS(x=0.,y=0.,z=0.,w=1.)))


def test_same_inputs_produce_identical_astar_and_tracking_paths():
    grid=np.zeros((21,21),dtype=int);grid[5:16,9:12]=100
    free=grid==0;penalty=np.where(free,.2,0.)
    reference=astar(grid,(10,2),(10,18),inflate_radius_cells=0)
    tracking=GridPlanner(free,penalty).path((10,2),(10,18),weighted=True)
    assert reference and tracking
    for _ in range(20):
        assert astar(grid,(10,2),(10,18),inflate_radius_cells=0)==reference
        assert GridPlanner(free.copy(),penalty.copy()).path((10,2),(10,18),weighted=True)==tracking


def test_world_anchor_survives_map_resize_and_replanning():
    goal=FrontierGoal((999,999),(1.25,2.35),frozenset(),1.)
    calls=[];node=NS(active_goal=goal,goal_retry=GoalRetry(),map=NS(info=metadata()),
                    same_goal_replans=0,plan=lambda cell,**kw:calls.append((cell,kw)) or True)
    for now,ox,expected in [(1.,-2.,(53,32)),(2.,-3.,(53,42))]:
        node.map.info.origin.position.x=ox
        Mission.replan_active_goal(node,now)
        assert calls[-1][0]==expected
        assert calls[-1][1]['exact_goal']==goal.world
        assert node.active_goal is goal
    assert node.same_goal_replans==2


def test_real_tick_replans_committed_goal_without_reranking_frontiers():
    from mecanum_bot_navigation.recovery_policy import ProgressWatchdog
    # This is the old failure trigger: the route has disappeared but the
    # observation target has neither been reached nor explicitly rejected.
    goal=FrontierGoal((999,999),(2.,1.),frozenset(),1.)
    params=dict(total_mission_budget=1680.,mission_budget=1500.,stuck_timeout=12.,
                goal_tolerance=.14,waypoint_tolerance=.09,lookahead=.65,frontier_min_cells=4)
    calls=[];node=NS(state='EXPLORATION',active_goal=goal,route=[],pose=(1.,1.,0.),
        goal_retry=GoalRetry(),route_gate=RouteChangeGate(),same_goal_replans=0,docking=False,progress_watchdog=ProgressWatchdog(12.),
        map=NS(info=metadata()),free=np.ones((80,80),dtype=bool),grid=np.zeros((80,80),dtype=int),
        started=0.,last_tick=9.9,last_actual_motion=10.,progress_time=10.,
        last_visual=10.,last_save=10.,last_plan=0.,exploration_started=0.,
        home=(0.,0.,0.),home_route_distance=None,home_connected=True,
        connectivity_failure_since=None,completion_reason='',reason='',replans=0,
        velocity=0.,candidate_count=0,dock_pose=None,active_clearance=.35,motion_limit_reason='',
        memory=NS(completed=[]),status=NS(publish=lambda msg:None),
        recovery_policy=NS(normal_progress=lambda *args:None),p=lambda k:params[k],
        localization=lambda now:True,sensors_ready=lambda now:True,process_map=lambda:True,
        tracking_clear=lambda a,b:True,tracking_speed=lambda target:.3,stop=lambda:None,
        preferred_free=np.ones((80,80),dtype=bool),fractional=lambda p:(p[1],p[0]))
    def plan(cell,**kwargs):
        calls.append((cell,kwargs));node.route=[goal.world];return True
    node.plan=plan
    node.replan_active_goal=lambda now:Mission.replan_active_goal(node,now)
    node.drive=lambda *args:calls.append('drive')
    with patch('mecanum_bot_navigation.autonomous_mission.time.monotonic',return_value=10.), \
         patch('mecanum_bot_navigation.autonomous_mission.frontier_goals',side_effect=AssertionError('Target reranked')):
        Mission.tick(node)
    assert node.active_goal is goal and calls[-1]=='drive'
    assert calls[0][1]['reason']=='same_committed_frontier'


def test_unreachable_goal_needs_bounded_time_and_fresh_maps_before_reselection():
    goal=FrontierGoal((1,1),(1.,1.),frozenset(),1.)
    abandoned=[];node=NS(active_goal=goal,goal_retry=GoalRetry(),map=NS(info=metadata()),
        map_revision=1,plan=lambda *args,**kw:False,stop=lambda:None,
        abandon_goal=lambda now,reason:abandoned.append((now,reason)))
    for now in np.arange(0.,7.,.8):Mission.replan_active_goal(node,float(now))
    assert not abandoned  # Time alone with one stale map cannot reject a goal.
    node.map_revision=2;Mission.replan_active_goal(node,8.)
    assert abandoned==[(8.,'persistently_unreachable_after_fresh_maps')]


def route_fixture():
    params=dict(waypoint_tolerance=.09,lookahead=.65,acceleration=.6)
    node=NS(free=np.ones((10,100),dtype=bool),pose=(.55,.55,0.),route=[(8.55,.55)],
        map=NS(info=NS(resolution=.1)),map_revision=1,velocity=.45,
        route_gate=RouteChangeGate(),goal_retry=GoalRetry(),events=[],started=0.,
        state='EXPLORATION',p=lambda k:params[k],stops=0)
    node.fractional=lambda p:(p[1]/.1,p[0]/.1)
    node.clear=lambda a,b:segment_clear(node.free,node.fractional(a),node.fractional(b))
    node.stop=lambda:setattr(node,'stops',node.stops+1)
    return node


def test_distant_one_map_pulses_keep_route_but_near_obstacle_stops_immediately():
    node=route_fixture();original=list(node.route)
    for revision in range(1,21):
        node.map_revision=revision;node.free[5,60]=revision%2==0
        Mission.validate_active_route(node,float(revision))
        assert node.route==original and not node.stops
    node.free[5,9]=False;node.map_revision+=1
    Mission.validate_active_route(node,21.)
    assert not node.route and node.stops==1
    assert node.events[-1]['reason']=='near_obstruction'


def test_persistent_distant_obstacle_replans_after_two_distinct_maps():
    node=route_fixture();node.free[5,60]=False
    Mission.validate_active_route(node,0.)
    Mission.validate_active_route(node,1.)
    assert node.route  # Repeated control ticks are not fresh map confirmations.
    node.map_revision=2;Mission.validate_active_route(node,1.1)
    assert not node.route and node.events[-1]['reason']=='persistent_distant_obstruction'


def test_distant_obstacle_becomes_immediate_as_drone_approaches():
    node=route_fixture();node.free[5,60]=False
    Mission.validate_active_route(node,0.)
    node.pose=(5.55,.55,0.)
    Mission.validate_active_route(node,.1)
    assert not node.route and node.stops==1


def test_obstruction_distance_respects_bends_corners_and_map_boundary():
    free=np.ones((8,8),dtype=bool);convert=lambda p:(p[1],p[0])
    free[4,5]=False
    assert math.isclose(first_route_obstruction(free,(.5,.5),[(5.5,.5),(5.5,6.5)],convert,1.),8.5)
    free[:]=True;free[0,1]=False
    assert math.isclose(first_route_obstruction(free,(.5,.5),[(3.5,3.5)],convert,1.),math.sqrt(.5))
    free[:]=True
    assert math.isclose(first_route_obstruction(free,(.5,.5),[(9.5,.5)],convert,1.),7.5)
