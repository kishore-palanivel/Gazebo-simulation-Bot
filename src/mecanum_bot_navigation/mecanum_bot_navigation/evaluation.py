"""Read-only Gazebo truth evaluator, isolated from navigation and localization."""
import json
import math
import time
from collections import deque
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.clock import Clock, ClockType
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from gazebo_msgs.msg import ContactsState
from std_msgs.msg import String
from visualization_msgs.msg import Marker
from .navigation import shortest_tree
from .astar_planner import inflate_obstacles
from .grid_utils import world_to_grid, occupancy_grid_to_array


def evaluation_grid(world_path,resolution=.1,radius=.25,body_min_z=.02,body_max_z=.14):
    boxes=[]
    for link in ET.parse(world_path).getroot().findall('./world/model/link'):
        pose=[float(v) for v in link.findtext('pose','0 0 0 0 0 0').split()]
        for collision in link.findall('collision'):
            size=collision.findtext('geometry/box/size')
            if size is None:continue
            size=[float(v) for v in size.split()]
            # Evaluate the ground chassis vertical interval; omit floor and roof.
            if pose[2]-size[2]/2<=body_max_z and pose[2]+size[2]/2>=body_min_z:boxes.append((pose,size))
    if not boxes:raise ValueError('Evaluation world has no supported box walls')
    low=(min(p[0]-s[0]/2 for p,s in boxes),min(p[1]-s[1]/2 for p,s in boxes))
    high=(max(p[0]+s[0]/2 for p,s in boxes),max(p[1]+s[1]/2 for p,s in boxes))
    shape=(math.ceil((high[1]-low[1])/resolution),math.ceil((high[0]-low[0])/resolution))
    yy,xx=np.indices(shape);xx=low[0]+(xx+.5)*resolution;yy=low[1]+(yy+.5)*resolution
    grid=np.zeros(shape,dtype=np.int16)
    for pose,size in boxes:
        grid[(abs(xx-pose[0])<=size[0]/2+resolution/2)&(abs(yy-pose[1])<=size[1]/2+resolution/2)]=100
    free=(grid==0)&~inflate_obstacles(grid,math.ceil(radius/resolution))
    return free,low,resolution


def pose2d(pose):
    q=pose.orientation
    return (pose.position.x,pose.position.y,
            math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z)))


def aligned_point(point, source_home, target_home):
    """Apply the SE(2) transform defined by two corresponding HOME poses."""
    yaw=target_home[2]-source_home[2];c=math.cos(yaw);s=math.sin(yaw)
    x,y=point[0]-source_home[0],point[1]-source_home[1]
    return target_home[0]+c*x-s*y,target_home[1]+s*x+c*y


class Evaluator(Node):
    def __init__(self):
        super().__init__('mission_evaluator')
        self.declare_parameter('world','');self.declare_parameter('output_dir',str(Path.home()/'mecanum_bot_navigation/results'))
        self.started=time.monotonic();self.state='INITIALIZATION';self.home=None;self.map_home=None
        self.pose=None;self.previous=None;self.explore=0.;self.returning=0.;self.contacts_seen=False
        self.in_contact=False;self.collisions=0;self.map=None;self.reachable=None;self.coverage=None
        self.truth_history=deque(maxlen=500);self.home_message=None;self.alignment_error=None
        try:self.free,self.origin,self.res=evaluation_grid(self.get_parameter('world').value)
        except (OSError,ValueError,ET.ParseError) as exc:
            self.free=None;self.get_logger().warn(f'Coverage evaluation unavailable: {exc}')
        self.create_subscription(Odometry,'/evaluation/ground_truth',self.on_odom,qos_profile_sensor_data)
        self.create_subscription(ContactsState,'/evaluation/contacts',self.on_contacts,qos_profile_sensor_data)
        self.create_subscription(String,'/mission/state',self.on_state,10)
        self.create_subscription(OccupancyGrid,'/map',self.on_map,1)
        self.create_subscription(PoseStamped,'/mission/home_pose',self.on_home,
            QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.clock=Clock(clock_type=ClockType.STEADY_TIME);self.create_timer(2.,self.save,clock=self.clock)

    def on_odom(self,msg):
        p=msg.pose.pose.position;self.pose=(p.x,p.y)
        stamp=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
        self.truth_history.append((stamp,pose2d(msg.pose.pose)))
        self.align_home()
        if self.home is not None and self.reachable is None:
            if self.free is not None:
                cell=(math.floor((self.home[1]-self.origin[1])/self.res),math.floor((self.home[0]-self.origin[0])/self.res))
                self.reachable=set(shortest_tree(self.free,cell)[0])
        if self.previous:
            d=math.dist(self.previous,self.pose)
            if d<.5:
                if self.state=='EXPLORATION':self.explore+=d
                elif self.state=='RETURN_TO_HOME':self.returning+=d
        self.previous=self.pose

    def on_contacts(self,msg):
        self.contacts_seen=True;contact=bool(msg.states)
        if contact and not self.in_contact:self.collisions+=1
        self.in_contact=contact

    def on_state(self,msg):
        try:self.state=json.loads(msg.data)['state']
        except (ValueError,KeyError):return
        if self.state in ('MISSION_COMPLETE','ERROR'):self.save()

    def on_home(self,msg):
        if self.home_message is None:
            self.home_message=msg
            self.align_home()

    def align_home(self):
        if self.home is not None or self.home_message is None or not self.truth_history:return
        stamp=self.home_message.header.stamp.sec+self.home_message.header.stamp.nanosec*1e-9
        if self.truth_history[-1][0]<stamp:return
        when,pose=min(self.truth_history,key=lambda item:abs(item[0]-stamp))
        if abs(when-stamp)>.05:return
        self.home=pose;self.map_home=pose2d(self.home_message.pose)
        self.alignment_error=abs(when-stamp)

    def on_map(self,msg):self.map=msg

    def save(self):
        if self.reachable and self.map and self.map_home and self.home:
            grid=occupancy_grid_to_array(self.map);count=0
            for r,c in self.reachable:
                x,y=aligned_point((self.origin[0]+(c+.5)*self.res,
                                  self.origin[1]+(r+.5)*self.res),self.home,self.map_home)
                rr,cc=world_to_grid(x,y,self.map.info)
                if 0<=rr<grid.shape[0] and 0<=cc<grid.shape[1] and grid[rr,cc]==0:count+=1
            self.coverage=100*count/len(self.reachable)
        report=dict(source='Gazebo truth evaluation only; never fed to mission',state=self.state,
            truth_received=self.pose is not None,contact_sensor_received=self.contacts_seen,
            collisions=self.collisions if self.contacts_seen else None,
            reachable_coverage_percent=self.coverage,coverage_resolution_m=.1,
            coverage_alignment='SE(2) at recorded HOME pose',home_alignment_stamp_error_s=self.alignment_error,
            ground_truth_home_error_m=math.dist(self.pose,self.home[:2]) if self.pose and self.home else None,
            ground_truth_exploration_distance_m=self.explore,ground_truth_return_distance_m=self.returning)
        out=Path(self.get_parameter('output_dir').value);out.mkdir(parents=True,exist_ok=True)
        (out/'evaluation.json').write_text(json.dumps(report,indent=2))


def main(args=None):
    rclpy.init(args=args);node=Evaluator()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:
        node.save();node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
