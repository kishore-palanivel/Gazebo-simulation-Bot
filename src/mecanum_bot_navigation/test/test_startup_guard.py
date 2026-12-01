"""Regression for actual node callbacks, including SLAM Toolbox TF lead."""
import math
from types import SimpleNamespace as NS
from rclpy.time import Time
from rclpy.clock import ClockType
from geometry_msgs.msg import Twist,TransformStamped
from sensor_msgs.msg import LaserScan
from mecanum_bot_navigation.command_guard import CommandGuard
from mecanum_bot_navigation.localization_health import PoseMonitor, slam_correction_monitor

def guard_fixture(lead=.2):
    params=dict(command_timeout=.3,sensor_timeout=1.,max_speed=.45,max_yaw_rate=.7,
                footprint_length=.35,footprint_width=.35,clearance=.05,deceleration=.6,
                mount_x=0.,mount_y=0.,mount_yaw=0.,slam_tf_future_tolerance=.25,odom_tf_future_tolerance=.02)
    scan=LaserScan();scan.header.stamp=Time(seconds=1.).to_msg();scan.header.frame_id='laser_frame'
    scan.angle_min=-math.pi;scan.angle_increment=2*math.pi/359;scan.angle_max=math.pi
    scan.range_min=.12;scan.range_max=12.;scan.ranges=[2.]*360
    def lookup(parent,child,_):
        tf=TransformStamped();tf.header.stamp=Time(seconds=1.+(lead if parent=='map' else 0.)).to_msg()
        tf.transform.rotation.w=1.;return tf
    out=[];cmd=Twist();cmd.linear.x=.2
    node=NS(last_command=1.,last_scan=1.,command=cmd,estop=False,scan=scan,
            p=lambda k:params[k],buffer=NS(lookup_transform=lookup),pose_monitor=PoseMonitor(),
            correction_monitor=PoseMonitor(),get_clock=lambda:NS(now=lambda:Time(seconds=1.,clock_type=ClockType.ROS_TIME)),
            pub=NS(publish=out.append),diagnostics={},stop_reason='',scan_reason='ready',last_status=-math.inf,
            status=NS(publish=lambda msg:None),get_logger=lambda:NS(warn=lambda msg:None,info=lambda msg:None))
    return node,out

def test_slam_toolbox_tf_advance_does_not_block_clear_motion(monkeypatch):
    import mecanum_bot_navigation.command_guard as module
    node,out=guard_fixture(.2);monkeypatch.setattr(module.time,'monotonic',lambda:1.)
    CommandGuard.tick(node)
    assert out[-1].linear.x==.2, 'A valid SLAM scan_stamp + 0.2s transform must not stop the robot'

def test_excess_future_tf_is_still_rejected(monkeypatch):
    import mecanum_bot_navigation.command_guard as module
    node,out=guard_fixture(2.);monkeypatch.setattr(module.time,'monotonic',lambda:1.)
    CommandGuard.tick(node)
    assert out[-1].linear.x==0.

def test_republished_stamp_tolerates_floating_point_noise_but_rejects_real_jump():
    monitor=PoseMonitor();assert monitor.observe((0.,0.,0.),1.)
    assert monitor.observe((1e-10,-1e-10,1e-10),1.)
    assert not monitor.observe((.5,0.,0.),1.)

def test_slam_correction_can_change_before_broadcast_stamp_advances(monkeypatch):
    import mecanum_bot_navigation.command_guard as module
    node,out=guard_fixture()
    # Use the production monitor configuration, including after an E-stop reset.
    CommandGuard.set_estop(node,NS(data=False),NS())
    node.last_command=1.
    node.command.linear.x=.2
    monkeypatch.setattr(module.time,'monotonic',lambda:1.)
    CommandGuard.tick(node)
    original=node.buffer.lookup_transform
    correction=[.02]
    def corrected(parent,child,stamp):
        tf=original(parent,child,stamp)
        if parent=='map':tf.transform.translation.x=correction[0]
        return tf
    node.buffer.lookup_transform=corrected
    CommandGuard.tick(node)
    assert not node.estop and out[-1].linear.x==.2
    # Compare to the first pose at this stamp: tiny changes cannot ratchet
    # an unbounded correction past the guard.
    correction[0]=.29
    CommandGuard.tick(node)
    assert not node.estop
    correction[0]=.31
    CommandGuard.tick(node)
    assert node.estop and node.stop_reason=='slam_same_stamp_changed'
    assert out[-1].linear.x==0.

def test_same_stamp_odometry_change_still_latches(monkeypatch):
    import mecanum_bot_navigation.command_guard as module
    node,out=guard_fixture()
    monkeypatch.setattr(module.time,'monotonic',lambda:1.)
    CommandGuard.tick(node)
    original=node.buffer.lookup_transform
    def changed(parent,child,stamp):
        tf=original(parent,child,stamp)
        if parent=='odom':tf.transform.translation.x=.02
        return tf
    node.buffer.lookup_transform=changed
    CommandGuard.tick(node)
    assert node.estop and node.stop_reason=='odom_same_stamp_changed'
    assert out[-1].linear.x==0.

def test_latched_fault_retains_triggering_tf_after_healthy_samples(monkeypatch):
    import json
    import mecanum_bot_navigation.command_guard as module
    node,out=guard_fixture()
    node.correction_monitor=slam_correction_monitor()
    statuses=[]
    node.status.publish=lambda msg:statuses.append(json.loads(msg.data))
    monkeypatch.setattr(module.time,'monotonic',lambda:1.)
    CommandGuard.tick(node)
    original=node.buffer.lookup_transform
    shift={'map':.31,'odom':0.}
    def changed(parent,child,stamp):
        tf=original(parent,child,stamp)
        tf.transform.translation.x=shift[parent]
        return tf
    node.buffer.lookup_transform=changed
    CommandGuard.tick(node)
    fault=node.diagnostics['latched_fault']
    assert fault['reason']=='slam_same_stamp_changed'
    assert fault['parent']=='map' and fault['child']=='odom'
    assert fault['previous_pose']==[0.,0.,0.]
    assert fault['pose']==[.31,0.,0.]
    assert fault['stamp_s']==fault['previous_stamp_s']
    assert fault['change']['translation_m']==.31
    assert statuses[-1]['latched_fault']==fault
    # A second fault must not change the first reason or captured sample.
    shift.update(map=0.,odom=.02)
    CommandGuard.tick(node)
    assert node.stop_reason=='slam_same_stamp_changed'
    assert node.diagnostics['latched_fault']==fault
    # Then healthy TFs make the current delta zero, but retain the fault.
    shift['odom']=0.
    CommandGuard.tick(node)
    assert node.diagnostics['slam_change_translation_m']==0.
    assert node.diagnostics['latched_fault']==fault
    assert node.estop and out[-1].linear.x==0.
    # Explicit release clears evidence and requires a fresh command.
    CommandGuard.set_estop(node,NS(data=False),NS())
    CommandGuard.tick(node)
    assert node.diagnostics['latched_fault'] is None
    assert node.stop_reason=='command_timeout' and out[-1].linear.x==0.

def test_slam_correction_yaw_and_time_bounds():
    monitor=slam_correction_monitor()
    assert monitor.observe((0.,0.,0.),1.)
    assert monitor.observe((0.,0.,.14),1.)
    assert not monitor.observe((0.,0.,.16),1.)
    assert monitor.reason=='same_stamp_changed'
    assert not monitor.observe((0.,0.,0.),.9)
    assert monitor.reason=='time_reversed'
    assert not monitor.observe((2.,0.,0.),1.02)
    assert monitor.reason=='jump'

def test_expired_scan_reports_timeout_and_stops(monkeypatch):
    import mecanum_bot_navigation.command_guard as module
    node,out=guard_fixture(.2);node.last_scan=-1.
    monkeypatch.setattr(module.time,'monotonic',lambda:1.)
    CommandGuard.tick(node)
    assert out[-1].linear.x==0 and node.stop_reason=='scan_timeout'

def test_real_pose_jump_latches_and_cannot_be_cleared_by_new_commands(monkeypatch):
    import mecanum_bot_navigation.command_guard as module
    node,out=guard_fixture(.2)
    node.pose_monitor.previous=((0,0,0),.99)
    original=node.buffer.lookup_transform
    def jumped(parent,child,t):
        tf=original(parent,child,t)
        if parent=='odom':tf.transform.translation.x=2.
        return tf
    node.buffer.lookup_transform=jumped
    monkeypatch.setattr(module.time,'monotonic',lambda:1.)
    CommandGuard.tick(node)
    assert node.estop and out[-1].linear.x==0 and node.stop_reason=='odom_jump'
    node.buffer.lookup_transform=original
    CommandGuard.tick(node)
    assert node.estop and out[-1].linear.x==0

def test_autonomous_mission_reports_latched_estop_without_replanning():
    from mecanum_bot_navigation.mission_modes import Modes
    failures=[]
    node=NS(home=(0,0,0),state='EXPLORATION',safety_status={'latched':True,'reason':'operator_estop'},motor_status={},fail=failures.append)
    Modes.tick(node)
    assert failures==['Safety interlock: operator_estop']

def test_autonomous_mission_reports_motor_link_loss_without_replanning():
    from mecanum_bot_navigation.mission_modes import Modes
    failures=[]
    node=NS(home=(0,0,0),state='EXPLORATION',safety_status={'reason':'ready'},motor_status={'reason':'communication_lost'},fail=failures.append)
    Modes.tick(node)
    assert failures==['Safety interlock: communication_lost']

def test_original_minimum_approach_can_hide_a_reachable_local_viewpoint():
    import numpy as np
    from mecanum_bot_navigation.astar_planner import inflate_obstacles_metric
    from mecanum_bot_navigation.navigation import frontier_goals,ExplorationMemory
    grid=np.full((20,20),-1,dtype=int);grid[2:18,2:18]=0
    free=(grid==0)&~inflate_obstacles_metric(np.where(grid<0,100,0),.25,.05)
    convert=lambda cell:((cell[1]+.5)*.05,(cell[0]+.5)*.05)
    goals,raw=frontier_goals(grid,free,(10,10),.05,convert,ExplorationMemory(),0.)
    assert not goals and raw==0
    probes,count=frontier_goals(grid,free,(10,10),.05,convert,ExplorationMemory(),0.,min_size=1,min_distance=.12,observation_radius=.9)
    assert probes and count>0 and all(free[g.cell] for g in probes)
