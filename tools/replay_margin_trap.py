#!/usr/bin/env python3
"""Exercise real recovery/drive against the exact saved live margin trap.

One captured scan establishes only the initial recovery command. It does not
validate a subsequent physical trajectory or replace a live simulator rerun.
"""
import json
import math
from pathlib import Path
import sys
from types import SimpleNamespace as NS
from unittest.mock import patch
import numpy as np
import yaml

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'src/mecanum_bot_navigation'))
from mecanum_bot_navigation.autonomous_mission import Mission
from mecanum_bot_navigation.mission_policy import ClearancePolicy,MarginEscape
from mecanum_bot_navigation.recovery_policy import RecoveryPolicy
from mecanum_bot_navigation.planning_policy import RouteChangeGate
from mecanum_bot_navigation.grid_utils import world_to_grid
from mecanum_bot_navigation import autonomous_mission as production
from rclpy.time import Time
from rclpy.clock import ClockType


def fixture(path):
    data=np.load(path);grid=data['grid'];res=float(data['resolution']);ox,oy,yaw=data['origin']
    params=yaml.safe_load((ROOT/'src/mecanum_bot_navigation/config/mission.yaml').read_text())['autonomous_mission']['ros__parameters']
    params.setdefault('heading_gain',1.2)
    info=NS(resolution=res,height=grid.shape[0],width=grid.shape[1],
            origin=NS(position=NS(x=ox,y=oy),orientation=NS(x=0.,y=0.,z=math.sin(yaw/2),w=math.cos(yaw/2))))
    commands=[];logs=[]
    ranges=data['scan_ranges'].tolist()
    # This older capture did not store angle metadata. The model's configured
    # full-circle 360-ray scan is used; new captures save the exact metadata.
    angles=data['scan_metadata'] if 'scan_metadata' in data else [-math.pi,2*math.pi/(len(ranges)-1),.12,12.]
    scan=NS(ranges=ranges,angle_min=float(angles[0]),angle_increment=float(angles[1]),range_min=float(angles[2]),
            range_max=float(angles[3]),header=NS(stamp=Time(seconds=1.).to_msg()))
    node=NS(map=NS(info=info,data=grid.ravel()),map_revision=1,processed_revision=-1,
            home=tuple(data['home']),pose=tuple(data['current']),scan=scan,scan_time=1.,
            get_clock=lambda:NS(now=lambda:Time(seconds=1.,clock_type=ClockType.ROS_TIME)),
            p=lambda name:params[name],clearance_policy=ClearancePolicy(),active_clearance=.3,
            margin_escape=MarginEscape(),recovery_policy=RecoveryPolicy(8),recoveries=0,
            state='EXPLORATION',route=[],route_gate=RouteChangeGate(),events=[],started=0.,dt=.05,reason='',
            velocity=0.,previous_world=(0.,0.),motion_limit_reason='stopped',
            cmd=NS(publish=commands.append),get_logger=lambda:NS(info=logs.append,warn=logs.append,error=logs.append))
    for name in ['fractional','clear','stop','drive','recovery','map_yaw']:
        setattr(node,name,lambda *args,_name=name,**kwargs:getattr(Mission,_name)(node,*args,**kwargs))
    node.recovery_targets=[]
    def drive(target,speed,dt,physical=False):
        node.recovery_targets.append(tuple(target))
        Mission.drive(node,target,speed,dt,physical)
    node.drive=drive
    Mission.process_map(node)
    return node,commands,logs


def replay(path):
    node,commands,logs=fixture(path)
    start=world_to_grid(*node.pose[:2],node.map.info)
    with patch.object(production.rclpy,'ok',lambda:True):
        node.recovery(1.,start)
    command=commands[-1]
    speed=math.hypot(command.linear.x,command.linear.y)
    yaw=node.pose[2]
    world_velocity=(math.cos(yaw)*command.linear.x-math.sin(yaw)*command.linear.y,
                    math.sin(yaw)*command.linear.x+math.cos(yaw)*command.linear.y)
    assert not node.physical_free[start] and node.body_free[start]
    assert 0<speed<=.06 and node.margin_escape.started==1.
    assert world_velocity[0]>0, 'Recovery must move away from the blocking left wall'
    assert node.clear(node.pose[:2],tuple(node.pose[i]+world_velocity[i]*.25 for i in (0,1)),physical='escape')
    refuge=node.recovery_targets[-1]
    refuge_cell=world_to_grid(*refuge,node.map.info)
    assert node.free[refuge_cell] and node.home_component_mask[refuge_cell]
    result=dict(capture=str(path),previous_recovery_start_valid=bool(node.physical_free[start]),
                full_body_map_clearance=bool(node.body_free[start]),scan_nearest_m=min(node.scan.ranges),
                required_live_scan_clearance_m=node.p('robot_radius')+node.p('recovery_margin'),
                recovery_command_m_s=speed,world_velocity_m_s=world_velocity,
                refuge_world_m=refuge,refuge_distance_m=math.dist(node.pose[:2],refuge),
                refuge_in_normal_planning_home_component=True,
                escape_time_limit_s=node.margin_escape.max_seconds,
                escape_distance_limit_m=node.margin_escape.max_distance,
                motion_reason=node.motion_limit_reason,
                validation_scope='Initial recovery command on captured live map and scan; not a live rollout',logs=logs)
    out=ROOT/'validation/scan_recovery';out.mkdir(parents=True,exist_ok=True)
    (out/'captured_replay.json').write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps(result,indent=2))
    return node,commands


if __name__=='__main__':
    replay(ROOT/'src/mecanum_bot_navigation/test/data/live_margin_trap.npz')
