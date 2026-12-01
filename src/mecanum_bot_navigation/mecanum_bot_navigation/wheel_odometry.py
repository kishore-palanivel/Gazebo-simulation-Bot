"""Measured, stamped JointState velocity input only; never cmd_vel integration."""
import math
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster
from .mecanum import Geometry
class WheelOdometry(Node):
    def __init__(self):
        super().__init__('wheel_odometry')
        for k,v in dict(wheel_radius=.05,wheelbase=.25,track_width=.25,max_rpm=120.,polarity=[1,1,1,1],publish_tf=True).items():self.declare_parameter(k,v)
        p=lambda k:self.get_parameter(k).value
        self.g=Geometry(p('wheel_radius'),p('wheelbase'),p('track_width'),p('max_rpm'),p('polarity'))
        self.pose=np.zeros(3);self.last=None;self.pub=self.create_publisher(Odometry,'/odom',10);self.tf=TransformBroadcaster(self)
        self.create_subscription(JointState,'/wheel_states',self.receive,10)
    def receive(self,msg):
        names=['front_left','front_right','rear_left','rear_right']
        try:w=[msg.velocity[msg.name.index(k)] for k in names];v=self.g.forward(w)
        except (ValueError,IndexError):return
        stamp=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
        age=self.get_clock().now().nanoseconds*1e-9-stamp
        if not 0<=age<.2:return
        if self.last is None:self.last=stamp;return
        dt=stamp-self.last
        if dt<=0:return
        self.last=stamp
        if dt>.2:return  # do not extrapolate missing feedback
        theta=v[2]*dt
        a=math.sin(theta)/theta if abs(theta)>1e-8 else 1.
        b=(1-math.cos(theta))/theta if abs(theta)>1e-8 else theta/2
        dx,dy=dt*(a*v[0]-b*v[1]),dt*(b*v[0]+a*v[1]);yaw=self.pose[2]
        self.pose+=np.array([math.cos(yaw)*dx-math.sin(yaw)*dy,math.sin(yaw)*dx+math.cos(yaw)*dy,theta])
        out=Odometry();out.header.stamp=msg.header.stamp;out.header.frame_id='odom';out.child_frame_id='base_link'
        out.pose.pose.position.x,out.pose.pose.position.y=map(float,self.pose[:2]);out.pose.pose.orientation.z=math.sin(self.pose[2]/2);out.pose.pose.orientation.w=math.cos(self.pose[2]/2)
        out.twist.twist.linear.x,out.twist.twist.linear.y,out.twist.twist.angular.z=map(float,v)
        # Conservative configurable tuning required from measured floor-slip trials.
        for i in (0,7,35):out.pose.covariance[i]=.05;out.twist.covariance[i]=.1
        for i in (14,21,28):out.pose.covariance[i]=out.twist.covariance[i]=1e6
        self.pub.publish(out)
        if self.get_parameter('publish_tf').value:
            tf=TransformStamped();tf.header=out.header;tf.child_frame_id='base_link';tf.transform.translation.x=out.pose.pose.position.x;tf.transform.translation.y=out.pose.pose.position.y;tf.transform.rotation=out.pose.pose.orientation;self.tf.sendTransform(tf)

def main(args=None):
    rclpy.init(args=args);n=WheelOdometry()
    try:rclpy.spin(n)
    except KeyboardInterrupt:pass
    finally:n.destroy_node();rclpy.try_shutdown()
