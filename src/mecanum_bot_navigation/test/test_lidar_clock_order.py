"""Gazebo ray stamps can arrive before the independently transported /clock."""
import math
from collections import deque
from types import SimpleNamespace as NS
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from mecanum_bot_navigation.lidar_node import LidarInterface


def fixture(monkeypatch):
    import mecanum_bot_navigation.lidar_node as module
    clock=[1.];steady=[10.];out=[]
    monkeypatch.setattr(module.time,'monotonic',lambda:steady[0])
    params=dict(frame='laser_frame',timeout=1.,clock_wait_timeout=.2,minimum_range=.12,maximum_range=12.)
    node=NS(pending=deque(maxlen=16),last=-math.inf,
            get_parameter=lambda k:NS(value=params[k]),
            get_clock=lambda:NS(now=lambda:Time(seconds=clock[0])),pub=NS(publish=out.append))
    node.flush=lambda:LidarInterface.flush(node)
    node.publish_scan=lambda m:LidarInterface.publish_scan(node,m)
    scan=LaserScan();scan.header.frame_id='laser_frame';scan.header.stamp=Time(seconds=1.068).to_msg()
    scan.angle_min=-math.pi;scan.angle_max=math.pi;scan.angle_increment=2*math.pi/359
    scan.range_min=.12;scan.range_max=12.;scan.ranges=[2.]*360
    return node,scan,clock,steady,out


def test_future_scan_is_withheld_then_published_at_original_stamp(monkeypatch):
    node,scan,clock,steady,out=fixture(monkeypatch)
    LidarInterface.receive(node,scan)
    assert not out and len(node.pending)==1
    clock[0]=1.1;steady[0]+=.1
    node.flush()
    assert len(out)==1 and out[0].header.stamp==scan.header.stamp
    assert not node.pending


def test_paused_clock_does_not_keep_pending_scans_alive(monkeypatch):
    node,scan,clock,steady,out=fixture(monkeypatch)
    LidarInterface.receive(node,scan)
    steady[0]+=.21
    clock[0]=1.1;node.flush()
    assert not out and not node.pending


def test_gross_future_stale_and_invalid_scans_still_rejected(monkeypatch):
    node,scan,clock,steady,out=fixture(monkeypatch)
    scan.header.stamp=Time(seconds=2.).to_msg();LidarInterface.receive(node,scan)
    scan.header.stamp=Time(seconds=0.).to_msg();LidarInterface.receive(node,scan)
    scan.header.stamp=Time(seconds=1.).to_msg();scan.ranges=[float('nan')]*360
    LidarInterface.receive(node,scan)
    assert not out and not node.pending
