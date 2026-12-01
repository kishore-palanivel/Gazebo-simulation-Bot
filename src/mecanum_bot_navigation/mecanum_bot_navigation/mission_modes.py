"""Mission entry point and explicit goal / return services, preserving base policy."""
import math,time,copy,json
from std_msgs.msg import String
import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped,Twist
from std_srvs.srv import Trigger
from .autonomous_mission import Mission
from .grid_utils import world_to_grid
from .navigation import prune_route,lookahead_target

class Modes(Mission):
    def __init__(self):
        super().__init__()
        self.declare_parameter('mission_mode','complete');self.mode=self.p('mission_mode')
        if self.mode not in ('complete','exploration','shortest_path','return_home'):raise ValueError('Invalid mission mode')
        self.goal=None;self.single_planned=False;self.shortest_only=self.mode=='shortest_path'
        for k in ('mount_x','mount_y','mount_yaw'):self.declare_parameter(k,0.)
        self.create_subscription(PoseStamped,'/navigation/goal',self.set_goal,1)
        self.create_service(Trigger,'/navigation/return_home',self.return_home)
    def transition(self,event):
        if getattr(self,'mode','complete')=='exploration' and event in ('saved','return_requested'):
            self.state='MISSION_COMPLETE';self.stop();self.save();return
        super().transition(event)
    def on_scan(self,msg):
        # Navigation primitives use base-centred polar geometry. Mapping/odometry
        # retain the true laser frame. Rebinning leaves holes unknown (NaN).
        out=copy.deepcopy(msg);out.header.frame_id='base_link'
        x,y,yaw=[self.p(k) for k in ('mount_x','mount_y','mount_yaw')]
        if x or y or yaw:
            angles=msg.angle_min+np.arange(len(msg.ranges))*msg.angle_increment+yaw
            a=np.asarray(msg.ranges);finite=np.isfinite(a)
            ranges=np.full(len(a),np.nan)
            px=x+a[finite]*np.cos(angles[finite]);py=y+a[finite]*np.sin(angles[finite])
            bins=np.round(((np.arctan2(py,px)-msg.angle_min)%(2*math.pi))/msg.angle_increment).astype(int)%len(a)
            for i,r in zip(bins,np.hypot(px,py)):
                ranges[i]=r if np.isnan(ranges[i]) else min(ranges[i],r)
            # No-return beams remain unknown for an offset virtual sensor.
            out.ranges=ranges.tolist()
        super().on_scan(out)
    def set_goal(self,msg):
        if msg.header.frame_id!='map' or not all(math.isfinite(v) for v in (msg.pose.position.x,msg.pose.position.y)):return
        self.goal=(msg.pose.position.x,msg.pose.position.y);self.mode='shortest_path';self.shortest_only=True;self.route=[];self.single_planned=False;self.last_actual_motion=time.monotonic();self.stop()
        if self.state=='MISSION_COMPLETE':self.state='GOAL_NAVIGATION'
    def return_home(self,req,res):
        if self.state=='ERROR':res.success=False;res.message='Mission error is latched; resolve fault and restart';return res
        if self.home is None:res.success=False;res.message='HOME not recorded';return res
        self.mode='return_home';self.shortest_only=False;self.state='SHORTEST_PATH_PLANNING';self.route=[];self.stop();res.success=True;return res
    def tick(self):
        safety=getattr(self,'safety_status',{});motors=getattr(self,'motor_status',{})
        fatal_motor=motors.get('reason') in ('communication_lost','motor_ack_timeout','feedback_timeout','emergency_stop')
        if self.home is not None and self.state not in ('ERROR','MISSION_COMPLETE') and (safety.get('latched') or motors.get('latched') or fatal_motor):
            self.fail('Safety interlock: '+(safety.get('reason','') if safety.get('latched') else motors.get('reason','motor fault')));return
        if self.mode=='shortest_path':
            now=time.monotonic()
            self.status.publish(String(data=json.dumps(dict(state=self.state,mode=self.mode,goal=self.goal,replans=self.replans,elapsed=now-self.started))))
            if self.state in ('ERROR','MISSION_COMPLETE'):self.stop();return
            if not self.localization(now) or not self.sensors_ready(now):self.stop();return
            if self.home is None:self.home=self.pose;self.exploration_started=now
            self.process_map()
            if self.goal is None:self.stop();return
            if now-self.started>self.p('total_mission_budget'):self.fail('Goal deadline');return
            if math.dist(self.pose[:2],self.goal)<self.p('goal_tolerance'):
                self.state='MISSION_COMPLETE';self.stop();self.save();return
            if not self.route or not all(self.clear(a,b) for a,b in zip([self.pose[:2]]+self.route,self.route)):
                if not self.plan(world_to_grid(*self.goal,self.map.info),exact_goal=self.goal,reason='explicit_goal'):
                    self.fail('Goal unreachable');return
                self.state='GOAL_NAVIGATION'
            if now-self.last_visual>.5:self.visualize();self.last_visual=now
            if now-self.last_save>5:self.save();self.last_save=now
            self.route=prune_route(self.pose[:2],self.route,self.p('waypoint_tolerance'),self.tracking_clear)
            target=lookahead_target(self.pose[:2],self.route,self.p('lookahead'),self.tracking_clear)
            if now-self.last_actual_motion>self.p('stuck_timeout'):self.fail('Goal tracking stuck');return
            if target:self.drive(target,self.p('speed'),.05)
            else:self.stop();self.route=[]
            return
        if self.mode=='return_home' and self.home is not None and self.state=='EXPLORATION':self.state='SHORTEST_PATH_PLANNING'
        if self.mode=='exploration' and self.state=='MAPPING_COMPLETE':self.state='MISSION_COMPLETE';self.stop();self.save();return
        super().tick()

def main(args=None):
    rclpy.init(args=args);n=Modes()
    try:rclpy.spin(n)
    except KeyboardInterrupt:pass
    finally:
        if rclpy.ok():n.stop()
        n.save();n.destroy_node();rclpy.try_shutdown()
