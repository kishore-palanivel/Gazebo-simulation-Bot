#!/usr/bin/env python3
"""Inject a temporary obstacle on a live planned route, for simulation tests only.

Truth is used to place the evaluation obstacle in Gazebo's world frame. This
node publishes no navigation/sensor/TF data and never commands robot motion.
"""
import argparse
from collections import deque
import json
import math
from pathlib import Path
import time
import rclpy
from rclpy.qos import qos_profile_sensor_data,QoSProfile,DurabilityPolicy
from nav_msgs.msg import Odometry,Path as NavPath
from geometry_msgs.msg import PoseStamped
from gazebo_msgs.srv import SpawnEntity,DeleteEntity
from std_msgs.msg import String
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'src/mecanum_bot_navigation'))
from mecanum_bot_navigation.evaluation import pose2d,aligned_point


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--output',required=True)
    args=parser.parse_args();rclpy.init();node=rclpy.create_node('live_obstacle_evaluator')
    state=dict(start=time.monotonic(),home=None,truth_home=None,pose=None,path=None,phase=None)
    history=deque(maxlen=500);report=dict(spawned=False,removed=False)
    def truth(msg):
        stamp=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9;p=pose2d(msg.pose.pose)
        history.append((stamp,p));state['pose']=p
    def home(msg):state['home']=msg
    def path(msg):state['path']=msg
    def phase(msg):state['phase']=json.loads(msg.data).get('state')
    durable=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(Odometry,'/evaluation/ground_truth',truth,qos_profile_sensor_data)
    node.create_subscription(PoseStamped,'/mission/home_pose',home,durable)
    node.create_subscription(NavPath,'/mission/planned_path',path,durable)
    node.create_subscription(String,'/mission/state',phase,10)
    spawn=node.create_client(SpawnEntity,'/spawn_entity');delete=node.create_client(DeleteEntity,'/delete_entity')
    future=None;spawned_at=None;delete_future=None
    try:
        while time.monotonic()-state['start']<180.:
            rclpy.spin_once(node,timeout_sec=.05);elapsed=time.monotonic()-state['start']
            if state['truth_home'] is None and state['home'] is not None and history:
                stamp=state['home'].header.stamp.sec+state['home'].header.stamp.nanosec*1e-9
                when,p=min(history,key=lambda x:abs(x[0]-stamp))
                if abs(when-stamp)<.05:state['truth_home']=p
            if future is None and elapsed>20. and state['phase']=='EXPLORATION' and state['truth_home'] is not None and state['path'] is not None and spawn.service_is_ready():
                map_home=pose2d(state['home'].pose)
                for vertex in state['path'].poses:
                    xy=aligned_point((vertex.pose.position.x,vertex.pose.position.y),map_home,state['truth_home'])
                    distance=math.dist(xy,state['pose'][:2])
                    if not 1.4<distance<2.:continue
                    req=SpawnEntity.Request();req.name='validation_temporary_obstacle'
                    req.reference_frame='world';req.initial_pose.position.x=xy[0];req.initial_pose.position.y=xy[1]
                    req.initial_pose.orientation.w=1.
                    req.xml='''<sdf version="1.7"><model name="validation_temporary_obstacle"><static>true</static>
                    <link name="block"><pose>0 0 .3 0 0 0</pose><collision name="collision"><geometry><box><size>.3 .3 .6</size></box></geometry></collision>
                    <visual name="visual"><geometry><box><size>.3 .3 .6</size></box></geometry><material><ambient>1 .2 .1 1</ambient></material></visual></link></model></sdf>'''
                    future=spawn.call_async(req);report.update(position=xy,robot_distance_m=distance,requested_at_s=elapsed);break
            if future is not None and future.done() and spawned_at is None:
                result=future.result();report.update(spawned=bool(result.success),spawn_message=result.status_message)
                if not result.success:break
                spawned_at=time.monotonic();report['spawned_at_s']=elapsed
            if spawned_at is not None and delete_future is None and time.monotonic()-spawned_at>20.:
                req=DeleteEntity.Request();req.name='validation_temporary_obstacle';delete_future=delete.call_async(req)
            if delete_future is not None and delete_future.done():
                result=delete_future.result();report.update(removed=bool(result.success),removed_at_s=elapsed,remove_message=result.status_message);break
    except KeyboardInterrupt:report['interrupted']=True
    finally:
        Path(args.output).write_text(json.dumps(report,indent=2));node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
    return 0 if report['spawned'] and report['removed'] else 2


if __name__=='__main__':raise SystemExit(main())
