#!/usr/bin/env python3
"""Replay the saved live disconnection's initial safe observation approach."""
import json
import math
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import patch
from replay_margin_trap import fixture,ROOT
from mecanum_bot_navigation import autonomous_mission as production
from mecanum_bot_navigation.autonomous_mission import Mission
from mecanum_bot_navigation.grid_utils import world_to_grid


def captured_fixture():
    path=ROOT/'src/mecanum_bot_navigation/test/data/live_remote_disconnect.npz'
    with patch.object(production.time,'monotonic',lambda:1.):node,commands,logs=fixture(path)
    node.state='RETURN_TO_HOME';node.active_goal=None
    node.connectivity_failure_since=None;node.connectivity_goal=None
    node.connectivity_goal_revision=-1;node.connectivity_arrived_since=None;node.connectivity_stage_count=0
    node.planning_seconds=0.;node.replans=0;node.initial_return_distance=None
    node.path_message=lambda points:points
    node.route_pub=NS(publish=lambda message:None);node.return_plan_pub=NS(publish=lambda message:None)
    node.save=lambda:None
    node.failures=[];node.fail=node.failures.append
    for name in ['plan','tracking_clear','tracking_speed','connectivity_recovery']:
        setattr(node,name,lambda *args,_name=name,**kwargs:getattr(Mission,_name)(node,*args,**kwargs))
    return node,commands,logs


def replay():
    node,commands,logs=captured_fixture()
    start=world_to_grid(*node.pose[:2],node.map.info)
    assert not node.home_connected and node.free[start]
    with patch.object(production.rclpy,'ok',lambda:True):
        node.connectivity_recovery(1.,start)
    assert node.connectivity_goal is not None and not node.failures
    points=[node.pose[:2]]+node.route
    assert all(node.clear(a,b) for a,b in zip(points,points[1:]))
    command=commands[-1];speed=math.hypot(command.linear.x,command.linear.y)
    assert 0<speed<=.15
    report=dict(capture='20261130_174751',initial_home_connected=False,
                observation_goal_m=node.connectivity_goal,
                straight_distance_to_observation_m=math.dist(node.pose[:2],node.connectivity_goal),
                flown_planning_clearance_m=node.active_clearance,
                initial_command_m_s=speed,all_approach_segments_normal_clearance=True,
                body_only_guide_not_flown=True,observation_time_limit_s=120.,
                scope='Initial approach on captured live inputs; subsequent live observations still required',logs=logs)
    out=ROOT/'validation/connectivity_repair';out.mkdir(parents=True,exist_ok=True)
    (out/'captured_replay.json').write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps(report,indent=2))


if __name__=='__main__':replay()
