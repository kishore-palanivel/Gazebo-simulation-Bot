#!/usr/bin/env python3
"""Execute production mission/filter/guard/controller callbacks without DDS.

Exact-pose/raycast mapping fixture substitutes ONLY for ROS transport, SLAM and
RF2O. All node constructors, timers, guards, controller and mission callbacks run.
This is not Gazebo, SLAM, wheel slip or physical-hardware validation.
"""
import argparse
import copy
import json
import math
import sys
import time
from collections import Counter,defaultdict
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import patch
import numpy as np
import yaml
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'src/mecanum_bot_navigation'))
from offline_trials import Fixture
from rclpy.node import Node
from rclpy.time import Time
from rclpy.clock import ClockType
from geometry_msgs.msg import Twist,TransformStamped
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import OccupancyGrid
from mecanum_bot_navigation import autonomous_mission as mission_module,command_guard as guard_module
from mecanum_bot_navigation.mission_modes import Modes
from mecanum_bot_navigation.controller_node import Controller
from mecanum_bot_navigation.lidar_node import LidarInterface
from mecanum_bot_navigation.navigation import segment_clear
from mecanum_bot_navigation.astar_planner import inflate_obstacles_metric

class CallbackTrial:
    def __init__(self,maze,limit,noise=0.,old_guard=False,fail_scan_at=None,fault=None,dynamic=False):
        self.maze=maze;self.limit=limit;self.noise=noise;self.old_guard=old_guard;self.fail_scan_at=fail_scan_at;self.fault=fault;self.fault_injected=False;self.last_motion_s=0.;self.dynamic=dynamic;self.dynamic_patch=None;self.dynamic_injected=False;self.dynamic_time=None
        self.now=1.;self.pose=np.array([1.,1.,0.]);self.odom_pose=self.pose.copy();self.odom_stamp=1.
        self.bus=defaultdict(list);self.timers=[];self.messages={};self.counts=Counter();self.logs=[];self.command=Twist()
        self.collisions=0;self.distance=0.;self.max_from_home=0.;self.truth_trajectory=[]
        self.fixture=Fixture(ROOT/'src/mecanum_bot_navigation/worlds'/f'{maze}.world')
        self.fixture.angles=np.linspace(-math.pi,math.pi,360);self.pose[:2]=self.fixture.spawn[:2]
        self.odom_pose=self.pose.copy();self.home=self.pose.copy();self.random=np.random.default_rng(126)
        self.output=ROOT/'reports/startup_stall/callback_trials'/f'{maze}_{"before" if old_guard else "after"}{"_scan_loss" if fail_scan_at else ""}{"_"+fault if fault else ""}{"_dynamic" if dynamic else ""}'
        self.output.mkdir(parents=True,exist_ok=True)
        mission=yaml.safe_load((ROOT/'src/mecanum_bot_navigation/config/mission.yaml').read_text())['autonomous_mission']['ros__parameters']
        self.overrides={'autonomous_mission':dict(mission,robot_radius=math.hypot(.35,.35)/2,output_dir=str(self.output/'results'),readiness_settle_time=.2,total_mission_budget=max(1680.,limit),mission_budget=max(1500.,limit-180.)),
                        'command_guard':{'slam_tf_future_tolerance':0. if old_guard else .25}}
        self.saved_map=None

    def node_init(self,node,name,*args,**kwargs):node.fixture_name=name;node.fixture_parameters={}
    def declare(self,node,name,value,*args,**kwargs):node.fixture_parameters[name]=self.overrides.get(node.fixture_name,{}).get(name,value);return NS(value=node.fixture_parameters[name])
    def publisher(self,node,kind,topic,*args,**kwargs):
        def publish(msg):
            self.messages[topic]=msg
            if topic=='/sim/cmd_vel':self.command=msg
            if topic=='/safety/status':self.counts['safety:'+json.loads(msg.data)['reason']]+=1
            for callback in list(self.bus[topic]):callback(msg)
        return NS(publish=publish,get_subscription_count=lambda:max(1,len(self.bus[topic])))
    def subscribe(self,node,kind,topic,callback,*args,**kwargs):self.bus[topic].append(callback);return NS()
    def timer(self,node,period,callback,*args,**kwargs):self.timers.append([period,self.now,callback]);return NS()
    def tf(self,parent,child,_):
        tf=TransformStamped();tf.header.frame_id=parent;tf.child_frame_id=child
        tf.transform.rotation.w=1.
        if parent=='odom':
            tf.header.stamp=Time(seconds=self.odom_stamp).to_msg()
            tf.transform.translation.x=float(self.odom_pose[0]-self.home[0]);tf.transform.translation.y=float(self.odom_pose[1]-self.home[1])
            tf.transform.rotation.z=math.sin(self.odom_pose[2]/2);tf.transform.rotation.w=math.cos(self.odom_pose[2]/2)
        elif parent=='map':
            # Same intentional stamp advance as configured SLAM Toolbox.
            tf.header.stamp=Time(seconds=math.floor(self.now*10+1e-6)/10+.2).to_msg()
        else:raise ValueError('Unexpected fixture TF request')
        return tf
    def observe(self):
        ranges=self.fixture.observe(self.pose)
        scan=LaserScan();scan.header.frame_id='laser_frame';scan.header.stamp=Time(seconds=self.now).to_msg()
        scan.angle_min=-math.pi;scan.angle_max=math.pi;scan.angle_increment=2*math.pi/359
        scan.range_min=.12;scan.range_max=12.
        # Gazebo fixture's bounded noisy returns, with sensor min/max clamping.
        ranges=np.clip(ranges+self.random.normal(0,self.noise,len(ranges)),.12,12.)
        scan.ranges=ranges.tolist()
        for callback in self.bus['/scan_raw']:callback(scan)
    def map_message(self):
        msg=OccupancyGrid();msg.header.frame_id='map';msg.header.stamp=Time(seconds=self.now).to_msg()
        msg.info.resolution=self.fixture.res;msg.info.height,msg.info.width=self.fixture.grid.shape
        msg.info.origin.position.x=self.fixture.origin-self.home[0];msg.info.origin.position.y=self.fixture.origin-self.home[1];msg.info.origin.orientation.w=1.
        msg.data=self.fixture.grid.ravel().astype(int).tolist();self.saved_map=msg
        for callback in self.bus['/map']:callback(msg)
    def run(self):
        fixture=self
        patches=[patch.object(Node,'__init__',lambda node,name,*a,**k:fixture.node_init(node,name)),
                 patch.object(Node,'declare_parameter',lambda node,*a,**k:fixture.declare(node,*a,**k)),
                 patch.object(Node,'get_parameter',lambda node,k:NS(value=node.fixture_parameters[k])),
                 patch.object(Node,'get_clock',lambda node:NS(now=lambda:Time(seconds=fixture.now,clock_type=ClockType.ROS_TIME))),
                 patch.object(Node,'get_logger',lambda node:NS(info=fixture.logs.append,warn=fixture.logs.append,error=fixture.logs.append)),
                 patch.object(Node,'create_publisher',lambda node,*a,**k:fixture.publisher(node,*a,**k)),
                 patch.object(Node,'create_subscription',lambda node,*a,**k:fixture.subscribe(node,*a,**k)),
                 patch.object(Node,'create_service',lambda *a,**k:NS()),
                 patch.object(Node,'create_timer',lambda node,*a,**k:fixture.timer(node,*a,**k)),
                 patch.object(mission_module,'Buffer',lambda:NS(lookup_transform=fixture.tf)),
                 patch.object(mission_module,'TransformListener',lambda *a,**k:NS()),
                 patch.object(guard_module,'Buffer',lambda:NS(lookup_transform=fixture.tf)),
                 patch.object(guard_module,'TransformListener',lambda *a,**k:NS()),
                 patch('rclpy.ok',lambda:True),patch('time.monotonic',lambda:fixture.now)]
        for p in patches:p.start()
        started=time.perf_counter();last_scan=last_map=last_odom=-math.inf;mission=None
        try:
            lidar=LidarInterface();guard=guard_module.CommandGuard();controller=Controller();mission=Modes()
            while self.now-1<self.limit:
                if self.dynamic and not self.dynamic_injected and self.now-1>=45. and mission.route:
                    remaining=.9;previous=self.pose[:2].copy();centre=None
                    for vertex in mission.route:
                        vertex=np.asarray(vertex)+self.home[:2];distance=np.linalg.norm(vertex-previous)
                        if distance>=remaining and distance>1e-8:
                            centre=previous+(vertex-previous)*remaining/distance;break
                        remaining-=distance;previous=vertex
                    if centre is not None and np.linalg.norm(centre-self.pose[:2])>.7:
                        r,c=self.fixture.cell(centre);patch_area=(slice(r-2,r+3),slice(c-2,c+3))
                        if r>2 and c>2 and r+3<self.fixture.truth.shape[0] and c+3<self.fixture.truth.shape[1] and not np.any(self.fixture.truth[patch_area]):
                            self.dynamic_patch=(patch_area,self.fixture.truth[patch_area].copy());self.fixture.truth[patch_area]=100
                            self.fixture.physical=(self.fixture.truth==0)&~inflate_obstacles_metric(self.fixture.truth,.25,self.fixture.res)
                            self.dynamic_injected=True;self.dynamic_time=self.now-1
                if self.dynamic_patch is not None and self.now-1-self.dynamic_time>=8.:
                    patch_area,previous=self.dynamic_patch;self.fixture.truth[patch_area]=previous;self.dynamic_patch=None
                    self.fixture.physical=(self.fixture.truth==0)&~inflate_obstacles_metric(self.fixture.truth,.25,self.fixture.res)
                if self.now-last_odom>=.05-1e-6:self.odom_pose=self.pose.copy();self.odom_stamp=self.now;last_odom=self.now
                if self.now-last_scan>=.1-1e-6:
                    if self.fail_scan_at is None or self.now-1<self.fail_scan_at:self.observe()
                    last_scan=self.now
                if self.now-last_map>=1.-1e-6:self.map_message();last_map=self.now
                if self.fault and not self.fault_injected and self.now-1>=20.:
                    if self.fault=='estop':guard.set_estop(NS(data=True),NS())
                    elif self.fault=='communication':controller.connection(NS(data=False))
                    self.fault_injected=True
                for timer in self.timers:
                    if self.now>=timer[1]-1e-9:
                        timer[1]=self.now+timer[0];timer[2]()
                if mission.state in ('ERROR','MISSION_COMPLETE'):break
                dt=.02;v=self.command;theta=self.pose[2]
                movement=np.array([math.cos(theta)*v.linear.x-math.sin(theta)*v.linear.y,math.sin(theta)*v.linear.x+math.cos(theta)*v.linear.y])*dt
                new=self.pose.copy();new[:2]+=movement;new[2]+=v.angular.z*dt
                if not segment_clear(self.fixture.physical,self.fixture.fractional(self.pose[:2]),self.fixture.fractional(new[:2])):
                    self.collisions+=1;break
                self.distance+=float(np.linalg.norm(movement));self.pose=new
                if np.linalg.norm(movement)>1e-9 or abs(v.angular.z)>1e-9:self.last_motion_s=self.now-1
                self.max_from_home=max(self.max_from_home,float(np.linalg.norm(self.pose[:2]-self.home[:2])))
                if not self.truth_trajectory or np.linalg.norm(self.pose[:2]-np.asarray(self.truth_trajectory[-1])[:2])>.05:self.truth_trajectory.append(self.pose.tolist())
                self.now+=dt
            mission.stop();mission.save()
            coverage=float(100*sum(self.fixture.grid[cell]==0 for cell in self.fixture.evaluation_reachable)/len(self.fixture.evaluation_reachable))
            result={'scope':'production node constructors/timers/callbacks with in-process transport, exact TF, raycast mapping; NOT ROS/DDS, RF2O, SLAM or Gazebo',
                    'maze':self.maze,'state':mission.state,'reason':mission.reason,'success':mission.state=='MISSION_COMPLETE' and mission.exploration_complete and coverage>=99.,'exploration_complete':mission.exploration_complete,
                    'simulated_seconds':self.now-1,'wall_seconds':time.perf_counter()-started,'truth_distance_m':self.distance,
                    'maximum_distance_from_home_m':self.max_from_home,'truth_home_error_m':float(np.linalg.norm(self.pose[:2]-self.home[:2])),
                    'coverage_percent':coverage,'collisions':self.collisions,'plans':mission.replans,'completed_observations':len(mission.memory.completed),
                    'guard_stop_reason':guard.stop_reason,'guard_latched':guard.estop,'guard_reason_counts':dict(self.counts),'range_noise_stddev_m':self.noise,
                    'dynamic_obstacle_injected':self.dynamic_injected,'dynamic_obstacle_time_s':self.dynamic_time,'route_invalidations':sum(e.get('event')=='route_invalidated' for e in mission.events),'slam_tf_lead_s':.2,'configured_guard_lead_tolerance_s':0. if self.old_guard else .25,'scan_loss_at_s':self.fail_scan_at,'fault_type':self.fault,'last_nonzero_actuation_s':self.last_motion_s,'final_actuation_zero':not any((self.command.linear.x,self.command.linear.y,self.command.angular.z))}
            (self.output/'summary.json').write_text(json.dumps(result,indent=2));(self.output/'console.log').write_text('\n'.join(self.logs));(self.output/'truth_trajectory.json').write_text(json.dumps(self.truth_trajectory))
            print(json.dumps(result),flush=True)
            return result
        finally:
            for p in reversed(patches):p.stop()

if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('--maze',action='append');parser.add_argument('--limit',type=float,default=900.);parser.add_argument('--noise',type=float,default=.005);parser.add_argument('--old-guard',action='store_true');parser.add_argument('--fail-scan-at',type=float);parser.add_argument('--fault',choices=['estop','communication']);parser.add_argument('--dynamic-obstacle',action='store_true')
    args=parser.parse_args()
    checks=[]
    for maze in args.maze or ['airmouse_practice']:
        result=CallbackTrial(maze,args.limit,args.noise,args.old_guard,args.fail_scan_at,args.fault,args.dynamic_obstacle).run()
        if args.old_guard:checks.append(not result['success'] and result['truth_distance_m']<.01 and result['guard_stop_reason']=='slam_tf_future')
        elif args.fault:checks.append(result['state']=='ERROR' and result['final_actuation_zero'] and result['last_nonzero_actuation_s']<=20.04 and result['collisions']==0)
        elif args.fail_scan_at is not None:checks.append(result['state']=='ERROR' and result['final_actuation_zero'] and result['last_nonzero_actuation_s']<=args.fail_scan_at+1.04 and result['collisions']==0)
        else:checks.append(result['success'] and result['collisions']==0 and result['truth_home_error_m']<.12 and (not args.dynamic_obstacle or result['dynamic_obstacle_injected']))
    raise SystemExit(0 if all(checks) else 1)
