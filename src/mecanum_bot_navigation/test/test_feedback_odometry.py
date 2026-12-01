import math
from types import SimpleNamespace as NS
import numpy as np
import pytest
from sensor_msgs.msg import JointState
from rclpy.time import Time
from mecanum_bot_navigation.mecanum import Geometry
from mecanum_bot_navigation.wheel_odometry import WheelOdometry

@pytest.mark.parametrize('v',[(.2,0,0),(-.2,0,0),(0,.2,0),(0,-.2,0),(.2,.2,0),(0,0,.5),(.2,.1,.3)])
def test_odometry_uses_measured_wheels_for_holonomic_motion(v):
 published=[];g=Geometry(.05,.25,.25,120.)
 n=NS(g=g,pose=np.zeros(3),last=1.,get_clock=lambda:NS(now=lambda:Time(seconds=1.1)),pub=NS(publish=published.append),get_parameter=lambda k:NS(value=False))
 msg=JointState();msg.header.stamp=Time(seconds=1.1).to_msg();msg.name=['front_left','front_right','rear_left','rear_right'];msg.velocity=g.inverse(v).tolist()
 WheelOdometry.receive(n,msg)
 assert len(published)==1
 assert np.allclose([published[0].twist.twist.linear.x,published[0].twist.twist.linear.y,published[0].twist.twist.angular.z],v)
 theta=v[2]*.1;a=math.sin(theta)/theta if theta else 1.;b=(1-math.cos(theta))/theta if theta else 0.
 assert np.allclose(n.pose,[.1*(a*v[0]-b*v[1]),.1*(b*v[0]+a*v[1]),theta])

def test_stale_out_of_order_and_missing_feedback_do_not_move_pose():
 g=Geometry(.05,.25,.25,120.);published=[]
 n=NS(g=g,pose=np.zeros(3),last=1.,get_clock=lambda:NS(now=lambda:Time(seconds=2.)),pub=NS(publish=published.append),get_parameter=lambda k:NS(value=False))
 msg=JointState();msg.header.stamp=Time(seconds=1.1).to_msg();msg.name=['front_left','front_right','rear_left','rear_right'];msg.velocity=[1.]*4
 WheelOdometry.receive(n,msg);assert not published and not n.pose.any()
 msg.header.stamp=Time(seconds=2.).to_msg();WheelOdometry.receive(n,msg)
 assert not published and not n.pose.any() # gap is not integrated
 msg.velocity=[math.nan]*4;WheelOdometry.receive(n,msg);assert not published
