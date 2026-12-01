import copy
import math
import time
from collections import deque
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from .lidar import filter_ranges,scan_valid

class LidarInterface(Node):
    def __init__(self):
        super().__init__('lidar_interface')
        for k,v in dict(minimum_range=.12,maximum_range=12.,timeout=1.,input_topic='/scan_raw',frame='laser_frame',clock_wait_timeout=.2).items():self.declare_parameter(k,v)
        self.pub=self.create_publisher(LaserScan,'/scan',qos_profile_sensor_data)
        self.health=self.create_publisher(String,'/lidar/status',1);self.last=-math.inf
        self.pending=deque(maxlen=16)
        self.create_subscription(LaserScan,self.get_parameter('input_topic').value,self.receive,qos_profile_sensor_data)
        self.create_timer(.1,self.tick)
    def receive(self,msg):
        p=lambda k:self.get_parameter(k).value
        if msg.header.frame_id!=p('frame'):return
        now=self.get_clock().now().nanoseconds*1e-9
        stamp=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
        # Sensor and /clock messages use independent DDS subscriptions. Do not
        # discard a valid scan just because its clock update is still in flight.
        # Check data now, then withhold publication until ROS time reaches it.
        if not scan_valid(msg,max(now,stamp),p('timeout')):return
        if stamp-now>p('clock_wait_timeout'):return
        self.pending.append((time.monotonic(),msg))
        self.flush()
    def flush(self):
        p=lambda k:self.get_parameter(k).value
        now=self.get_clock().now().nanoseconds*1e-9
        for _ in range(len(self.pending)):
            received,msg=self.pending.popleft()
            if time.monotonic()-received>=p('clock_wait_timeout'):continue
            stamp=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
            if stamp>now:
                self.pending.append((received,msg));continue
            if scan_valid(msg,now,p('timeout')):self.publish_scan(msg)
    def publish_scan(self,msg):
        p=lambda k:self.get_parameter(k).value
        out=copy.deepcopy(msg);out.range_min=max(msg.range_min,p('minimum_range'));out.range_max=min(msg.range_max,p('maximum_range'))
        if out.range_min>=out.range_max:return
        out.ranges=filter_ranges(msg.ranges,out.range_min,out.range_max,reported_maximum=msg.range_max).tolist()
        self.pub.publish(out);self.last=time.monotonic()
    def tick(self):
        self.flush()
        self.health.publish(String(data='ok' if time.monotonic()-self.last<self.get_parameter('timeout').value else 'timeout_or_invalid'))

def main(args=None):
    rclpy.init(args=args);n=LidarInterface()
    try:rclpy.spin(n)
    except KeyboardInterrupt:pass
    finally:n.destroy_node();rclpy.try_shutdown()
