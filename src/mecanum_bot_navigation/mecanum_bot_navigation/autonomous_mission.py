"""Simulation mission using scan odometry and SLAM TF, never Gazebo pose."""
import json
import math
import time
import resource
from pathlib import Path as FilePath
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.impl.implementation_singleton import rclpy_implementation as _rclpy
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
from rclpy.time import Time
from rclpy.clock import Clock, ClockType
from geometry_msgs.msg import Twist, PoseStamped, Point
from nav_msgs.msg import OccupancyGrid, Path
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from visualization_msgs.msg import Marker
from tf2_ros import Buffer, TransformListener, TransformException
from .recovery_policy import RecoveryPolicy,ProgressWatchdog
from .mission_policy import (ClearancePolicy, MissionDeadline, MarginEscape,
    reachable_unknown_count,widest_actionable_clearance)
from .local_costmap import scan_costmap,connectivity_view_goal
from .planning_policy import GoalRetry,RouteChangeGate
from .home_alignment import HomeAlignment, scan_points
from .astar_planner import inflate_obstacles_metric
from .navigation import (ExplorationMemory, frontier_goals, segment_clear, simplify_path,
                         FrontierGoal,observation_signature,
                         lookahead_target, tracking_velocity, swept_scan_limit, inside, prune_route, shortest_tree,
                         clearance_penalty, GridPlanner, scan_disc_clear, metric_segment_clear,scan_segment_clear,
                         first_route_obstruction)
from .grid_utils import occupancy_grid_to_array, world_to_grid, grid_to_world

class ReadinessGate:
    """Allow brief TF outages while stopping commands; bound recovery in wall time."""
    def __init__(self):
        self.failed_since = None
        self.ready_since = None

    def observe(self, ready, now, failure_timeout, settle_time):
        if not ready:
            self.ready_since = None
            if self.failed_since is None:
                self.failed_since = now
            return 'expired' if now-self.failed_since >= failure_timeout else 'waiting'
        self.failed_since = None
        if self.ready_since is None:
            self.ready_since = now
        return 'ready' if now-self.ready_since >= settle_time else 'waiting'


STATES = ('INITIALIZATION', 'SENSOR_CHECK', 'EXPLORATION',
          'MAPPING_COMPLETE', 'SHORTEST_PATH_PLANNING', 'RETURN_TO_HOME',
          'MISSION_COMPLETE', 'RECOVERY', 'ERROR')


def next_state(state, event):
    """Pure transition table, also used by unit tests."""
    table = {('INITIALIZATION', 'start'): 'SENSOR_CHECK',
             ('SENSOR_CHECK', 'ready'): 'EXPLORATION',
             ('EXPLORATION', 'complete'): 'MAPPING_COMPLETE',
             ('EXPLORATION', 'return_requested'): 'SHORTEST_PATH_PLANNING',
             ('MAPPING_COMPLETE', 'saved'): 'SHORTEST_PATH_PLANNING',
             ('SHORTEST_PATH_PLANNING', 'planned'): 'RETURN_TO_HOME',
             ('RETURN_TO_HOME', 'home'): 'MISSION_COMPLETE'}
    if event == 'failure':
        return 'ERROR'
    return table.get((state, event), state)


class Mission(Node):
    """Mission orchestration; geometry and controllers live in navigation.py."""
    def __init__(self):
        super().__init__('autonomous_mission')
        defaults = dict(speed=.45, angular_speed=.7, acceleration=.6, heading_gain=1.2,
            robot_radius=.25, footprint_length=.35, footprint_width=.35, safety_margin=.10, tracking_margin=.08,
            recovery_margin=.03, recovery_speed=.10, tight_space_speed=.20, lookahead=.65,
            minimum_safety_margin=.05, narrow_space_speed=.15,
            scan_cruise_speed=.30,
            goal_replan_interval=.75,goal_replan_timeout=6.,record_planning_audits=False,
            waypoint_tolerance=.09, home_tolerance=.12, goal_tolerance=.14,
            sensor_timeout=2., startup_timeout=90., localization_failure_timeout=8.,
            readiness_settle_time=1., stuck_timeout=12., max_recoveries=8,connectivity_timeout=120.,
            mission_budget=1500., frontier_min_cells=4, completion_confirmations=6, frontier_completion_probe=True,
            total_mission_budget=1680., return_speed_estimate=.15,
            return_docking_reserve=60., return_time_reserve=30.,
            output_dir=str(FilePath.home()/'mecanum_bot_navigation/results'))
        for k,v in defaults.items():self.declare_parameter(k,v)
        self.p=lambda k:self.get_parameter(k).value
        for name in ('speed','acceleration','robot_radius','lookahead','sensor_timeout'):
            if self.p(name)<=0:raise ValueError(f'{name} must be positive')
        if not 0 <= self.p('minimum_safety_margin') <= self.p('safety_margin'):
            raise ValueError('Minimum safety margin must be between zero and the nominal safety margin')
        if self.p('minimum_safety_margin') < self.p('recovery_margin'):
            raise ValueError('Planning clearance must not be below physical recovery clearance')
        self.footprint_radius=math.hypot(self.p('footprint_length'),self.p('footprint_width'))/2
        if self.p('robot_radius')<self.footprint_radius:raise ValueError('robot_radius must enclose rectangular footprint')
        self.frontier_completion_probe=self.p('frontier_completion_probe')
        self.record_planning_audits=self.p('record_planning_audits')
        self.connectivity_timeout=self.p('connectivity_timeout')
        self.waiting_frontier_cooldown=False
        self.progress_watchdog=ProgressWatchdog(self.p('stuck_timeout'))
        self.state='INITIALIZATION';self.reason='';self.completion_reason=''
        self.cpu_started=time.process_time();self.shortest_reference=[];self.initial_shortest_return=[]
        self.started=time.monotonic();self.exploration_started=None;self.exploration_end=None
        self.map=self.scan=self.home=self.pose=None
        self.map_time=self.scan_time=0.;self.map_revision=0;self.processed_revision=-1
        self.grid=self.free=self.physical_free=None
        self.route=[];self.active_goal=None;self.return_origin=None
        self.goal_retry=GoalRetry(self.p('goal_replan_interval'),self.p('goal_replan_timeout'))
        self.route_gate=RouteChangeGate();self.goal_abandons=0;self.same_goal_replans=0
        self.route_block_reason='';self.last_replan_reason=''
        self.memory=ExplorationMemory(retry_seconds=45.);self.no_frontiers=0;self.recoveries=0
        self.recovery_policy=RecoveryPolicy(self.p('max_recoveries'))
        self.clearance_policy=ClearancePolicy()
        self.margin_escape=MarginEscape()
        self.deadline=MissionDeadline(self.p('total_mission_budget'),self.p('return_speed_estimate'),
            self.p('return_docking_reserve'),self.p('return_time_reserve'))
        self.home_connected=False;self.home_route_distance=None
        self.active_clearance=self.p('robot_radius')+self.p('safety_margin')
        self.tracking_plan_distance=0.;self.motion_limit_reason='stopped'
        self.local_cleared_cells=0;self.local_scan_hits=0
        self.planning_input=None;self.last_snapshot_history=-math.inf
        self.replans=0;self.planning_seconds=0.;self.planned_distance=0.;self.initial_return_distance=None
        self.explore_distance=0.;self.return_distance=0.;self.last_odom=None
        self.previous_world=(0.,0.);self.velocity=0.;self.progress_pose=None
        self.motion_anchor=None
        self.progress_time=self.started;self.last_actual_motion=self.started;self.recovery_started=None;self.recovery_return_state=None
        self.last_plan=0.;self.last_save=0.;self.last_visual=0.;self.last_tick=self.started
        self.sensor_gate=ReadinessGate();self.localization_gate=ReadinessGate();self.last_localization_warning=0.
        self.connectivity_failure_since=None;self.completion_revision=-1;self.candidate_count=0;self.suppressed_count=0;self.exploration_complete=False
        self.connectivity_goal=None;self.connectivity_goal_revision=-1;self.connectivity_arrived_since=None
        self.connectivity_stage_count=0
        self.buffer=Buffer();self.listener=TransformListener(self.buffer,self)
        self.create_subscription(OccupancyGrid,'/map',self.on_map,
            QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(LaserScan,'/scan',self.on_scan,qos_profile_sensor_data)
        self.cmd=self.create_publisher(Twist,'/mission/cmd_vel',10)
        self.status=self.create_publisher(String,'/mission/state',10)
        self.safety_status={};self.motor_status={}
        self.create_subscription(String,'/safety/status',self.on_safety_status,10)
        self.create_subscription(String,'/motors/status',self.on_motor_status,10)
        durable=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.route_pub=self.create_publisher(Path,'/mission/planned_path',durable)
        self.return_plan_pub=self.create_publisher(Path,'/mission/shortest_return_path',durable)
        self.explore_pub=self.create_publisher(Path,'/mission/exploration_trajectory',durable)
        self.return_pub=self.create_publisher(Path,'/mission/return_trajectory',durable)
        self.home_pub=self.create_publisher(Marker,'/mission/home',10)
        self.home_pose_pub=self.create_publisher(PoseStamped,'/mission/home_pose',durable)
        self.frontiers_pub=self.create_publisher(Marker,'/mission/frontiers',10)
        self.goal_pub=self.create_publisher(Marker,'/mission/target',10)
        self.robot_pub=self.create_publisher(Marker,'/mission/robot',10)
        self.visited_pub=self.create_publisher(Marker,'/mission/completed_observations',10)
        self.explore_path=Path();self.return_path=Path()
        self.output=FilePath(self.p('output_dir'))/time.strftime('%Y%m%d_%H%M%S')
        self.output.mkdir(parents=True,exist_ok=True)
        self.events=[];self.last_localization_time=None
        self.home_alignment=None;self.docking=False;self.dock_pose=None
        self.dock_started=None;self.dock_valid_since=None;self.dock_invalid_since=None
        self.dock_scan=None;self.dock_fit=None
        self.wall_clock=Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(.05,self.safe_tick,clock=self.wall_clock)
        self.transition('start')

    def on_safety_status(self,msg):
        try:self.safety_status=json.loads(msg.data)
        except (ValueError,TypeError):pass

    def on_motor_status(self,msg):
        try:self.motor_status=json.loads(msg.data)
        except (ValueError,TypeError):pass

    def transition(self,event):
        old=self.state;self.state=next_state(self.state,event)
        self.events.append(dict(wall_s=time.monotonic()-self.started,state=self.state,event=event))
        if old!=self.state:self.get_logger().info(f'Mission: {self.state}; {self.reason or event}')

    def on_map(self,msg):
        self.map=msg;self.map_time=time.monotonic();self.map_revision+=1

    def on_scan(self,msg):
        self.scan=msg;self.scan_time=time.monotonic()

    def stop(self):
        self.velocity=0.;self.previous_world=(0.,0.)
        if rclpy.ok():self.cmd.publish(Twist())

    def fail(self,reason):
        self.reason=reason;self.stop();self.get_logger().error(reason)
        self.transition('failure');self.save()

    def marker(self,pub,points,color):
        m=Marker();m.header.frame_id='map';m.header.stamp=self.get_clock().now().to_msg()
        m.type=Marker.SPHERE_LIST;m.action=Marker.ADD;m.pose.orientation.w=1.
        m.scale.x=m.scale.y=m.scale.z=.12
        m.color.r,m.color.g,m.color.b,m.color.a=*color,1.
        m.points=[Point(x=float(x),y=float(y),z=.1) for x,y in points];pub.publish(m)

    def path_message(self,points):
        msg=Path();msg.header.frame_id='map';msg.header.stamp=self.get_clock().now().to_msg()
        for x,y in points:
            pose=PoseStamped();pose.header=msg.header;pose.pose.orientation.w=1.
            pose.pose.position.x=float(x);pose.pose.position.y=float(y);msg.poses.append(pose)
        return msg

    def fractional(self,point):
        """Continuous map coordinates, including a rotated OccupancyGrid origin."""
        info=self.map.info;q=info.origin.orientation
        yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
        dx,dy=point[0]-info.origin.position.x,point[1]-info.origin.position.y
        return ((-math.sin(yaw)*dx+math.cos(yaw)*dy)/info.resolution,
                (math.cos(yaw)*dx+math.sin(yaw)*dy)/info.resolution)

    def clear(self,a,b,physical=False):
        mask=(self.body_free if physical=='escape' else self.physical_free if physical else self.free)
        fa,fb=self.fractional(a),self.fractional(b)
        clear=segment_clear(mask,fa,fb)
        if physical=='escape' and clear:
            clear=metric_segment_clear(self.grid,fa,fb,self.p('robot_radius'),self.map.info.resolution)
        return clear

    def process_map(self):
        if self.processed_revision==self.map_revision:return False
        self.grid=occupancy_grid_to_array(self.map)
        res=self.map.info.resolution
        if res<=0:raise ValueError('Invalid map resolution')
        if hasattr(self,'memory'):
            # Two arrival balls plus one grid diagonal define a distinct view.
            self.memory.viewpoint_separation=2*self.p('goal_tolerance')+math.sqrt(2)*res
        self.planning_input=dict(raw_grid=self.grid.copy(),pose=tuple(self.pose),
            scan_ranges=np.asarray(self.scan.ranges).copy() if self.scan is not None else np.array([]),
            scan_metadata=np.asarray([self.scan.angle_min,self.scan.angle_increment,self.scan.range_min,self.scan.range_max])
                if self.scan is not None else np.array([]),revision=self.map_revision)
        self.local_cleared_cells=0;self.local_scan_hits=0
        if self.scan is not None:
            now=time.monotonic()
            scan_age=(self.get_clock().now()-Time.from_msg(self.scan.header.stamp)).nanoseconds/1e9
            if 0.<=now-self.scan_time<=.2 and -.1<=scan_age<=.2:
                # The SLAM map is retained separately. This short-range layer
                # supplies current obstacle evidence without rewriting SLAM.
                self.grid,self.local_cleared_cells,self.local_scan_hits=scan_costmap(
                    self.grid,self.fractional(self.pose[:2]),self.pose[2]-self.map_yaw(),
                    self.scan.ranges,self.scan.angle_min,self.scan.angle_increment,
                    self.scan.range_min,self.scan.range_max,res,
                    clear_buffer=.08+min(.1,abs(scan_age)*self.velocity))
        required=self.p('robot_radius')+self.p('safety_margin')
        unknown=inflate_obstacles_metric(np.where(self.grid<0,100,0),self.p('robot_radius'),res)
        minimum=self.p('robot_radius')+self.p('minimum_safety_margin')
        radii=sorted({required,max(minimum,required-.03),minimum},reverse=True)
        masks=[(radius,(self.grid==0)&~inflate_obstacles_metric(self.grid,radius,res)&~unknown)
               for radius in radii]
        self.clearance_masks=masks
        start=world_to_grid(*self.pose[:2],self.map.info)
        home=world_to_grid(*self.home[:2],self.map.info)
        old_clearance=self.active_clearance
        self.active_clearance,self.free,self.home_connected=self.clearance_policy.select(
            masks,start,home,time.monotonic())
        if abs(old_clearance-self.active_clearance)>1e-6:
            self.get_logger().info(f'Planning clearance {self.active_clearance:.2f} m; '
                f'HOME connected={self.home_connected}; tight-space speed is limited')
        # Extra tracking reserve controls speed; it must not seal otherwise safe doors.
        preferred=inflate_obstacles_metric(self.grid,required+self.p('tracking_margin'),res)
        self.preferred_free=self.free&~preferred
        self.traversal_penalty=clearance_penalty(self.free,res,self.preferred_free)
        from scipy.ndimage import distance_transform_edt
        self.clearance_scores=distance_transform_edt(self.free)*res
        self.grid_planner=GridPlanner(self.free,self.traversal_penalty)
        physical=inflate_obstacles_metric(self.grid,self.p('robot_radius')+self.p('recovery_margin'),res)
        self.physical_free=(self.grid==0)&~physical&~unknown
        # Used only by bounded, full-scan-confirmed recovery, never exploration.
        body=inflate_obstacles_metric(self.grid,self.p('robot_radius'),res)
        self.body_free=(self.grid==0)&~body&~unknown
        from scipy.ndimage import label
        components,_=label(self.free)
        component=components[home] if inside(self.free,home) else 0
        self.home_component_mask=(components==component) if component else np.zeros_like(self.free)
        home_cells=self.grid_planner.path(start,home) if self.home_connected else None
        self.home_route_distance=(sum(math.dist(a,b)*res for a,b in zip(home_cells,home_cells[1:]))
                                  if home_cells else None)
        self.processed_revision=self.map_revision
        return True

    def adopt_frontier_clearance(self,radius,mask,start,home,now):
        """Adopt an already configured safe tier that exposes a reachable frontier."""
        self.active_clearance=radius;self.free=mask;self.home_connected=True
        self.clearance_policy.radius=radius
        # Preserve the chosen safe tier long enough to reach its observation pose.
        self.clearance_policy.narrow_since=now
        required=self.p('robot_radius')+self.p('safety_margin')
        preferred=inflate_obstacles_metric(self.grid,required+self.p('tracking_margin'),
                                           self.map.info.resolution)
        self.preferred_free=mask&~preferred
        self.traversal_penalty=clearance_penalty(mask,self.map.info.resolution,self.preferred_free)
        from scipy.ndimage import distance_transform_edt,label
        self.clearance_scores=distance_transform_edt(mask)*self.map.info.resolution
        self.grid_planner=GridPlanner(mask,self.traversal_penalty)
        components,_=label(mask);component=components[home] if inside(mask,home) else 0
        self.home_component_mask=(components==component) if component else np.zeros_like(mask)
        home_cells=self.grid_planner.path(start,home)
        self.home_route_distance=(sum(math.dist(a,b)*self.map.info.resolution
                                      for a,b in zip(home_cells,home_cells[1:]))
                                  if home_cells else None)

    def lower_clearance_frontiers(self,start,now):
        """Find a target in the widest alternative tier that still reaches HOME."""
        home=world_to_grid(*self.home[:2],self.map.info)
        to_world=lambda cell:grid_to_world(*cell,self.map.info)
        evaluated={}
        def actionable(radius,mask):
            goals,raw=frontier_goals(self.grid,mask,start,self.map.info.resolution,to_world,
                self.memory,now,self.p('frontier_min_cells'))
            if not goals:
                probe,probe_raw=frontier_goals(self.grid,mask,start,self.map.info.resolution,to_world,
                    self.memory,now,min_size=1,min_distance=.12,observation_radius=.9)
                raw=max(raw,probe_raw);goals=probe
            evaluated[radius]=(goals,raw)
            return bool(goals)
        alternatives=[(radius,mask) for radius,mask in self.clearance_masks
                      if radius<self.active_clearance-1e-9]
        selected=widest_actionable_clearance(alternatives,start,home,actionable)
        if selected is None:return [],0
        radius,mask=selected;goals,raw=evaluated[radius]
        self.adopt_frontier_clearance(radius,mask,start,home,time.monotonic())
        self.events.append(dict(wall_s=now-self.started,state=self.state,
            event='frontier_clearance_fallback',clearance_m=radius,
            reachable_candidates=len(goals),raw_candidates=raw))
        return goals,raw

    def map_yaw(self):
        q=self.map.info.origin.orientation
        return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))

    def tracking_clear(self,a,b):
        """Preferred clearance is a planning cost, never a second hard stop.

        Two preferred endpoints can straddle a required nonpreferred corner.
        Treating that segment as blocked would strand the robot on a waypoint.
        """
        return self.clear(a,b)

    def plan(self,goal,returning=False,exact_goal=None,reason='navigation'):
        start=world_to_grid(*self.pose[:2],self.map.info)
        begin=time.perf_counter()
        # Both searches share the exact hard-clearance mask, including unknown keepout.
        shortest=self.grid_planner.path(start,goal)
        cells=(shortest if getattr(self,'shortest_only',False) else self.grid_planner.path(start,goal,weighted=True)) if shortest else None
        self.planning_seconds+=time.perf_counter()-begin;self.replans+=1
        if cells is None:return False
        self.shortest_reference=[grid_to_world(*c,self.map.info) for c in shortest]
        self.planned_distance=sum(math.dist(a,b)*self.map.info.resolution for a,b in zip(shortest,shortest[1:]))
        self.tracking_plan_distance=sum(math.dist(a,b)*self.map.info.resolution for a,b in zip(cells,cells[1:]))
        compact=simplify_path(cells,self.free,self.preferred_free)
        self.route=[grid_to_world(*c,self.map.info) for c in compact]
        # Start from actual pose rather than driving back to its cell centre.
        if len(self.route)>1 and self.tracking_clear(self.pose[:2],self.route[1]):self.route.pop(0)
        if exact_goal is not None:
            if not self.clear(self.route[-1],exact_goal):
                self.route=[];return False
            if math.dist(self.route[-1],exact_goal)>1e-6:self.route.append(tuple(exact_goal))
        if returning:
            # Append exact HOME only if its continuous segment is safe.
            if self.clear(self.route[-1],self.home[:2]):self.route.append(self.home[:2])
            if self.initial_return_distance is None:
                self.initial_return_distance=self.planned_distance;self.initial_shortest_return=list(self.shortest_reference)
            reference=[grid_to_world(*c,self.map.info) for c in simplify_path(shortest,self.free)]
            self.return_plan_pub.publish(self.path_message(reference))
        if getattr(self,'record_planning_audits',False):
            audits=self.output/'planning_audits';audits.mkdir(exist_ok=True)
            np.savez_compressed(audits/f'{self.replans:05d}.npz',free=self.free,
                shortest=np.asarray(shortest,dtype=np.int32),tracking=np.asarray(cells,dtype=np.int32),
                route=np.asarray([self.fractional(p) for p in [self.pose[:2]]+self.route]),
                resolution=self.map.info.resolution,returning=returning)
        self.route_pub.publish(self.path_message(self.route))
        self.route_gate.reset();self.last_replan_reason=reason
        self.events.append(dict(wall_s=time.monotonic()-self.started,state=self.state,event='route_planned',
            plan_id=self.replans,reason=reason,goal_world=grid_to_world(*goal,self.map.info),
            map_revision=self.map_revision,route=list(self.route)))
        return True

    def commit_goal(self,goal,now):
        self.active_goal=goal;self.goal_retry.selected(now)
        self.events.append(dict(wall_s=now-self.started,state=self.state,event='goal_selected',
            goal_id=self.goal_retry.generation,world=goal.world,score=goal.score))
        self.marker(self.goal_pub,[goal.world],(1.,0.,1.))

    def abandon_goal(self,now,reason,reject=True):
        if self.active_goal is not None:
            if reject:self.memory.reject(self.active_goal,now)
            self.goal_abandons+=1
            self.events.append(dict(wall_s=now-self.started,state=self.state,event='goal_abandoned',
                goal_id=self.goal_retry.generation,world=self.active_goal.world,reason=reason))
        self.active_goal=None;self.goal_retry.reset_failures()

    def replan_active_goal(self,now):
        """Route invalidation is not permission to choose another frontier."""
        if self.active_goal is None or not self.goal_retry.due(now):return
        self.goal_retry.attempted(now)
        # Grid indices can change when SLAM resizes its map; the anchor cannot.
        cell=world_to_grid(*self.active_goal.world,self.map.info)
        if self.plan(cell,exact_goal=self.active_goal.world,reason='same_committed_frontier'):
            self.same_goal_replans+=1;self.goal_retry.reset_failures();return
        self.stop()
        if self.goal_retry.failed(now,self.map_revision):
            self.abandon_goal(now,'persistently_unreachable_after_fresh_maps')
            self.last_plan=now

    def validate_active_route(self,now):
        if not self.route:return
        self.route=prune_route(self.pose[:2],self.route,self.p('waypoint_tolerance'),self.clear)
        distance=first_route_obstruction(self.free,self.pose[:2],self.route,self.fractional,self.map.info.resolution)
        horizon=(self.p('lookahead')+self.velocity*self.velocity/(2*self.p('acceleration'))+
                 self.velocity*.25+self.map.info.resolution*math.sqrt(2))
        decision=self.route_gate.observe(math.isfinite(distance),distance<=horizon,self.map_revision,now)
        if decision=='replan':
            self.events.append(dict(wall_s=now-self.started,state=self.state,event='route_invalidated',
                reason='near_obstruction' if distance<=horizon else 'persistent_distant_obstruction',
                obstacle_distance_m=distance,goal_id=self.goal_retry.generation))
            self.route=[];self.stop()

    def safe_tick(self):
        try:self.tick()
        except Exception as exc:
            self.stop()
            self.get_logger().error(f'Unhandled mission error: {type(exc).__name__}: {exc}')
            if self.state!='ERROR':self.fail(f'{type(exc).__name__}: {exc}')

    def localization(self,now):
        try:
            # Use fresh odometry with latest SLAM correction. A single chained lookup
            # can return an old common time while waiting for the next map correction.
            odom=self.buffer.lookup_transform('odom','base_link',Time())
            correction=self.buffer.lookup_transform('map','odom',Time())
            sim_now=self.get_clock().now()
            for name,tf,limit in (('odometry',odom,self.p('sensor_timeout')),('SLAM',correction,5.)):
                age=(sim_now-Time.from_msg(tf.header.stamp)).nanoseconds/1e9
                if age>limit or age<-.5:raise ValueError(f'{name} TF age {age:.2f}s')
            def yaw(q):return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
            t,q=odom.transform.translation,odom.transform.rotation
            c=correction.transform.translation;theta=yaw(correction.transform.rotation)
            pose=(c.x+math.cos(theta)*t.x-math.sin(theta)*t.y,
                  c.y+math.sin(theta)*t.x+math.cos(theta)*t.y,
                  math.atan2(math.sin(theta+yaw(q)),math.cos(theta+yaw(q))))
            if not all(math.isfinite(v) for v in pose):raise ValueError('Non-finite pose')
            if self.pose and math.dist(pose[:2],self.pose[:2])>.3:
                self.route=[];self.stop()
            self.pose=pose
            current=(t.x,t.y)
            if self.home:self.observe_motion(current,now)
            if self.last_odom and self.home:
                d=math.dist(current,self.last_odom)
                if d<.3:
                    if self.state=='RETURN_TO_HOME':self.return_distance+=d
                    elif self.state in ('EXPLORATION','GOAL_NAVIGATION'):self.explore_distance+=d
            self.last_odom=current
        except (TransformException,ValueError) as exc:
            self.stop()
            status=self.localization_gate.observe(False,now,self.p('localization_failure_timeout'),0.)
            self.reason=f'Waiting for localization: {exc}'
            if now-self.last_localization_warning>2:
                self.get_logger().warn(self.reason);self.last_localization_warning=now
            if (self.home is None and now-self.started>self.p('startup_timeout')) or (self.home and status=='expired'):
                self.fail(self.reason)
            return False
        ready=self.localization_gate.observe(True,now,self.p('localization_failure_timeout'),self.p('readiness_settle_time') if self.home is None else 0.)
        return ready=='ready'

    def observe_motion(self,odometry_xy,now):
        """SLAM frame corrections must not count as physical movement."""
        if self.motion_anchor is None:
            self.motion_anchor=tuple(odometry_xy)
        elif math.dist(odometry_xy,self.motion_anchor)>.12:
            self.motion_anchor=tuple(odometry_xy)
            self.progress_time=now;self.last_actual_motion=now

    def recovery(self,now,start):
        """Safely regain nominal clearance using the physical keepout, never walls."""
        if self.state!='RECOVERY':
            self.recovery_return_state=self.state;self.state='RECOVERY'
            self.recovery_started=now;self.recoveries+=1;self.route=[]
            self.stop()
            self.recovery_policy.enter()
            self.margin_escape.reset()
            self.get_logger().warn('RECOVERY: stopping/recentering after map or tracking change')
            self.events.append(dict(wall_s=now-self.started,state=self.state,event='recovery_enter',
                pose=self.pose,clearance_m=self.active_clearance,home_connected=self.home_connected))
        if now-self.recovery_started>self.p('stuck_timeout'):
            self.stop()
            if self.recovery_policy.failure():
                self.fail('Consecutive recovery failures exceeded limit; inspect localization and clearance')
            else:
                self.recovery_started=now
                self.get_logger().warn('Recovery timed out; remaining stopped while awaiting a safe map correction')
            return
        clear_now=inside(self.free,start) and bool(self.free[start])
        comfortable=clear_now and self.clearance_scores[start]>=.1
        target=None;target_margin=0.
        mode=True;mask=self.physical_free
        if not comfortable and (not inside(mask,start) or not mask[start]):
            body_clear=(inside(self.body_free,start) and bool(self.body_free[start]) and
                        self.clear(self.pose[:2],self.pose[:2],physical='escape'))
            scan_age=(self.get_clock().now()-Time.from_msg(self.scan.header.stamp)).nanoseconds/1e9
            scan_recent=(0.<=now-self.scan_time<=.2 and -.1<=scan_age<=.2)
            scan_clear=(scan_recent and scan_disc_clear(self.scan.ranges,self.scan.angle_increment,self.scan.range_min,
                                      self.p('robot_radius')+self.p('recovery_margin'),self.scan.range_max))
            was_started=self.margin_escape.started is not None
            if self.margin_escape.permit(now,self.pose[:2],body_clear,scan_clear):
                mode='escape';mask=self.body_free
                if not was_started:
                    self.get_logger().warn('Bounded margin escape: body-radius map clearance and live scan confirmed')
                    self.events.append(dict(wall_s=now-self.started,state=self.state,
                        event='scan_confirmed_margin_escape',pose=self.pose))
        if not comfortable and inside(mask,start) and mask[start]:
            radius=math.ceil(.7/self.map.info.resolution);r,c=start
            r0,c0=max(0,r-radius),max(0,c-radius)
            rows,cols=np.where(self.free[r0:r+radius+1,c0:c+radius+1])
            candidates=[]
            for rr,cc in zip(rows+r0,cols+c0):
                distance=math.hypot(rr-r,cc-c)*self.map.info.resolution
                if distance>.7:continue
                margin=float(self.clearance_scores[rr,cc])
                home_priority=0 if self.home_component_mask[rr,cc] else 1
                candidates.append((home_priority,.2*distance-min(.12,margin),distance,(int(rr),int(cc)),margin))
            for _,_,_,cell,margin in sorted(candidates):
                point=grid_to_world(*cell,self.map.info)
                if mode=='escape' and not self.margin_escape.contains(point):continue
                if self.clear(self.pose[:2],point,physical=mode):
                    target=point;target_margin=margin;break
            comfortable=(clear_now and target is not None and
                         self.clearance_scores[start]>=min(.1,target_margin)-self.map.info.resolution/2)
        if comfortable:
            self.stop()
            if self.recovery_policy.clear(True,now):
                self.state=self.recovery_return_state;self.recovery_started=None
                # A map becoming clear is not evidence of physical progress.
                # Resetting the motion timer here allowed unlimited stop/recover loops.
                self.events.append(dict(wall_s=now-self.started,state=self.state,event='recovery_clear'))
            return
        self.recovery_policy.clear(False,now)
        if not inside(mask,start) or not mask[start]:
            self.reason='Waiting for map correction: no body-safe, scan-confirmed margin escape'
            self.stop();return
        if target is not None:
            speed=min(self.p('recovery_speed'),.06) if mode=='escape' else self.p('recovery_speed')
            self.drive(target,speed,self.dt,physical=mode)
            if mode=='escape' and self.motion_limit_reason=='tracking':
                self.motion_limit_reason='bounded scan-confirmed map-margin escape'
            return
        self.stop()

    def sensors_ready(self,now):
        """Stop immediately on stale/missing data and bound waits by wall time."""
        issue=None
        if self.map is None or self.scan is None:
            issue='Waiting for map and laser data'
        elif self.map.header.frame_id!='map' or self.scan.header.frame_id!='base_link':
            self.fail('Unexpected map/laser frame');return False
        elif now-self.scan_time>self.p('sensor_timeout') or now-self.map_time>10.:
            issue='Map or laser arrival is stale'
        else:
            age=(self.get_clock().now()-Time.from_msg(self.scan.header.stamp)).nanoseconds/1e9
            if age>self.p('sensor_timeout') or age<-.5:
                issue=f'Laser timestamp is stale or ahead of clock: age {age:.2f}s'
            elif not self.scan.ranges or not any(
                (math.isfinite(v) and self.scan.range_min<=v<=self.scan.range_max) or v==math.inf
                for v in self.scan.ranges):
                issue='Laser contains no valid measurements'
        if issue is not None:
            self.stop();self.reason=issue
            status=self.sensor_gate.observe(False,now,self.p('localization_failure_timeout'),0.)
            if (self.home is not None and status=='expired') or (self.home is None and now-self.started>self.p('startup_timeout')):
                self.fail(issue)
            return False
        self.sensor_gate.observe(True,now,self.p('localization_failure_timeout'),0.)
        return True

    def connectivity_recovery(self,now,start):
        """Get a new view of a stale map blockage using only normal-clearance paths."""
        if self.connectivity_failure_since is None:
            self.connectivity_failure_since=now;self.route=[]
            self.connectivity_goal=None;self.connectivity_goal_revision=-1
            self.connectivity_arrived_since=None;self.stop()
            self.events.append(dict(wall_s=now-self.started,state=self.state,
                event='home_disconnected',pose=self.pose))
            self.save()
        if now-self.connectivity_failure_since>=getattr(self,'connectivity_timeout',120.):
            self.fail(f'HOME connectivity observation exceeded {getattr(self,"connectivity_timeout",120.):g} seconds');return
        if self.connectivity_goal_revision!=self.processed_revision:
            home=world_to_grid(*self.home[:2],self.map.info)
            cell=connectivity_view_goal(self.free,self.body_free,start,home,self.map.info.resolution)
            self.connectivity_goal_revision=self.processed_revision
            if cell is not None:
                goal=grid_to_world(*cell,self.map.info)
                if self.connectivity_goal is None or math.dist(goal,self.connectivity_goal)>.1:
                    self.route=[];self.connectivity_goal=goal;self.connectivity_arrived_since=None
            elif self.connectivity_goal is not None and not self.clear(self.pose[:2],self.connectivity_goal):
                self.route=[];self.connectivity_goal=None
        if self.connectivity_goal is None:
            self.reason='HOME disconnected: no normal-clearance observation approach'
            self.stop()
            return
        if math.dist(self.pose[:2],self.connectivity_goal)<.1:
            self.stop();self.reason='Refreshing scan at HOME connectivity observation point'
            if self.connectivity_arrived_since is None:self.connectivity_arrived_since=now
            return
        points=[self.pose[:2]]+self.route
        if any(not self.clear(a,b) for a,b in zip(points,points[1:])):self.route=[];self.stop()
        if not self.route:
            if not self.plan(world_to_grid(*self.connectivity_goal,self.map.info)):
                self.stop();return
            self.connectivity_stage_count+=1
            self.events.append(dict(wall_s=now-self.started,state=self.state,
                event='connectivity_observation_plan',goal=self.connectivity_goal))
            self.get_logger().info('Approaching a normal-clearance observation point to recheck HOME connectivity')
        self.route=prune_route(self.pose[:2],self.route,self.p('waypoint_tolerance'),self.clear)
        target=lookahead_target(self.pose[:2],self.route,self.p('lookahead'),self.clear,
            lambda a,b:segment_clear(self.preferred_free,self.fractional(a),self.fractional(b)))
        self.reason='Approaching scan observation point for disconnected HOME route'
        if target is None:self.stop();return
        self.drive(target,min(.15,self.tracking_speed(target)),self.dt)

    def tick(self):
        now=time.monotonic();self.dt=min(.15,max(.001,now-self.last_tick));self.last_tick=now
        self.status.publish(String(data=json.dumps(dict(safety=getattr(self,'safety_status',{}),motors=getattr(self,'motor_status',{}),state=self.state,reason=self.reason,
            elapsed=now-self.started,replans=self.replans,speed=self.velocity,
            completed_observations=len(self.memory.completed),frontier_candidates=self.candidate_count,
            remaining_waypoints=len(self.route),home_scan_pose=self.dock_pose,
            clearance_m=self.active_clearance,home_connected=self.home_connected,
            home_route_distance_m=self.home_route_distance,motion_limit=self.motion_limit_reason,
            remaining_mission_s=max(0.,self.p('total_mission_budget')-(now-self.started))))))
        if self.state in ('ERROR','MISSION_COMPLETE'):
            self.stop();return
        # Includes localization/sensor waits and RECOVERY, not just exploration.
        if now-self.started>=self.p('total_mission_budget'):
            self.fail('Whole-mission deadline reached (28 minutes by default); safe stop');return
        if not self.localization(now):return
        if not self.sensors_ready(now):return
        self.reason=self.completion_reason
        if self.home is None:
            if not self.cmd.get_subscription_count():self.stop();return
            self.home=self.pose;self.progress_pose=self.pose;self.progress_time=now
            home_pose=PoseStamped();home_pose.header.frame_id='map'
            home_pose.header.stamp=self.get_clock().now().to_msg()
            home_pose.pose.position.x=float(self.home[0]);home_pose.pose.position.y=float(self.home[1])
            home_pose.pose.orientation.z=math.sin(self.home[2]/2);home_pose.pose.orientation.w=math.cos(self.home[2]/2)
            self.home_pose_pub.publish(home_pose)
            reference=scan_points(self.scan.ranges,self.scan.angle_min,self.scan.angle_increment,self.scan.range_min)
            self.home_alignment=HomeAlignment(reference)
            np.save(self.output/'home_scan.npy',reference)
            self.exploration_started=now;self.transition('ready')
        changed=self.process_map()
        start=world_to_grid(*self.pose[:2],self.map.info)
        self.recovery_policy.normal_progress(now,now-self.last_actual_motion<1.)
        # RECOVERY owns its retry timeout. Counting the same stopped interval
        # here and again in recovery() consumed two failures per attempt.
        deliberate_wait=(not self.home_connected or
            (getattr(self,'waiting_frontier_cooldown',False) and self.memory.cooldown_remaining(now)>0))
        demand=(self.active_goal is not None or bool(self.route) or self.docking or self.state=='RECOVERY')
        blocked=self.progress_watchdog.blocked(now,self.progress_time,demand,deliberate_wait)
        if self.state!='RECOVERY' and blocked:
            self.abandon_goal(now,'motion_timeout');self.route=[]
            self.recoveries+=1;self.progress_time=now;self.stop()
            self.events.append(dict(wall_s=now-self.started,state=self.state,event='motion_timeout',pose=self.pose))
            if self.recovery_policy.failure():self.fail('Repeated lack of physical progress; guard='+getattr(self,'safety_status',{}).get('reason','unreported')+'; motors='+getattr(self,'motor_status',{}).get('reason','unreported'))
            return
        if now-self.last_visual>.5:
            self.visualize();self.last_visual=now
        if now-self.last_save>5:
            self.save();self.last_save=now
        exploring=(self.state=='EXPLORATION' or
                   (self.state=='RECOVERY' and self.recovery_return_state=='EXPLORATION'))
        if exploring and (now-self.exploration_started>=self.p('mission_budget') or
                (self.home_route_distance is not None and self.deadline.should_return(
                    now-self.started,now-self.exploration_started,self.p('mission_budget'),
                    1.25*self.home_route_distance))):
            self.reason='Return reserve reached; leaving time for known-route HOME return and docking'
            self.completion_reason=self.reason;self.route=[]
            self.abandon_goal(now,'return_reserve',reject=False)
            self.exploration_end=now
            if self.state=='RECOVERY':
                self.recovery_return_state='SHORTEST_PATH_PLANNING'
            else:self.transition('return_requested')
        if self.state=='RECOVERY' or not inside(self.free,start) or not self.free[start]:
            self.recovery(now,start);return
        if not self.home_connected:
            self.connectivity_recovery(now,start);return
        if self.connectivity_failure_since is not None:
            self.events.append(dict(wall_s=now-self.started,state=self.state,
                event='home_reconnected',observation_s=now-self.connectivity_failure_since))
            self.route=[];self.stop();self.connectivity_goal=None;self.connectivity_arrived_since=None
        self.connectivity_failure_since=None
        if self.route and (changed or self.route_gate.blocked_since is not None):
            self.validate_active_route(now)
        if self.state=='MAPPING_COMPLETE':
            self.stop();self.exploration_end=now;self.save();self.transition('saved')
        if self.state in ('SHORTEST_PATH_PLANNING','RETURN_TO_HOME'):
            distance=math.dist(self.pose[:2],self.home[:2])
            if self.docking or distance<.3:
                if self.state=='SHORTEST_PATH_PLANNING':self.transition('planned')
                self.dock(now);return
            if not self.route:
                if not self.plan(world_to_grid(*self.home[:2],self.map.info),returning=True,reason='home_return'):
                    self.fail('No safe known-free A* return path to HOME');return
                self.transition('planned')
        if self.state=='EXPLORATION':
            if self.active_goal and math.dist(self.pose[:2],self.active_goal.world)<self.p('goal_tolerance'):
                self.events.append(dict(wall_s=now-self.started,state=self.state,event='goal_reached',
                    goal_id=self.goal_retry.generation,world=self.active_goal.world))
                signature=observation_signature(self.grid,start,self.map.info.resolution,
                    lambda cell:grid_to_world(*cell,self.map.info))
                self.memory.complete(FrontierGoal(start,tuple(self.pose[:2]),signature,self.active_goal.score))
                self.active_goal=None;self.route=[];self.stop()
                self.goal_retry.reset_failures()
                self.last_plan=now  # allow fresh SLAM observations before selecting another target
            if not self.route and self.active_goal is not None:
                self.replan_active_goal(now)
                if not self.route:self.stop();return
            if not self.route and self.active_goal is None and now-self.last_plan>1.:
                self.stop();self.last_plan=now
                goals,raw=frontier_goals(self.grid,self.free,start,self.map.info.resolution,
                    lambda cell:grid_to_world(*cell,self.map.info),self.memory,now,self.p('frontier_min_cells'))
                if not goals and getattr(self,'frontier_completion_probe',False):
                    # The original 0.3 m approach filter can hide the only
                    # remaining nearby doorway viewpoint. Reuse the SAME
                    # frontier algorithm and masks with a finer approach step.
                    goals,probe_raw=frontier_goals(self.grid,self.free,start,self.map.info.resolution,
                        lambda cell:grid_to_world(*cell,self.map.info),self.memory,now,
                        min_size=1,min_distance=.12,observation_radius=.9)
                    raw=max(raw,probe_raw)
                    if goals:self.events.append(dict(wall_s=now-self.started,state=self.state,
                        event='completion_probe_viewpoint',world=goals[0].world))
                if not goals and len(getattr(self,'clearance_masks',()))>1:
                    goals,clearance_raw=self.lower_clearance_frontiers(start,now)
                    raw=max(raw,clearance_raw)
                self.candidate_count=len(goals);self.suppressed_count=raw
                self.marker(self.frontiers_pub,[g.world for g in goals],(1.,.5,0.))
                if not goals:
                    if raw>0 and self.memory.cooldown_remaining(now)>0:
                        self.waiting_frontier_cooldown=True;self.no_frontiers=0
                        self.reason='Waiting for temporarily failed frontiers to become eligible'
                        self.stop();return
                    self.waiting_frontier_cooldown=False
                    home_cell=world_to_grid(*self.home[:2],self.map.info)
                    reachable,_=shortest_tree(self.free,start)
                    if home_cell not in reachable:
                        self.reason='Map connectivity lost: HOME disconnected; exploration is not complete'
                        self.no_frontiers=0
                        if self.connectivity_failure_since is None:self.connectivity_failure_since=now
                        if now-self.connectivity_failure_since>self.p('stuck_timeout'):
                            self.fail(self.reason)
                        return
                    self.connectivity_failure_since=None
                    # Confirmation window spans repeated fresh maps; residual suppressed
                    # candidates produce an explicit incomplete result, not full coverage.
                    if self.map_revision!=self.completion_revision:
                        self.no_frontiers+=1;self.completion_revision=self.map_revision
                    if self.no_frontiers>=self.p('completion_confirmations'):
                        remaining=reachable_unknown_count(self.grid,start,
                            self.p('robot_radius')+self.p('minimum_safety_margin'),self.map.info.resolution)
                        self.exploration_complete=remaining==0
                        self.events.append(dict(wall_s=now-self.started,state=self.state,
                            event='completion_reachability_check',possible_unknown_cells=remaining))
                        self.reason=('No footprint-reachable unknown region remains' if self.exploration_complete else
                                     'No actionable observation viewpoint; reachable unknown remains')
                        self.completion_reason=self.reason
                        if self.exploration_complete:self.transition('complete')
                        else:
                            self.exploration_end=now;self.transition('return_requested')
                    return
                self.no_frontiers=0
                self.waiting_frontier_cooldown=False
                for goal in goals:
                    if self.plan(goal.cell,exact_goal=goal.world,reason='frontier_selected'):
                        self.commit_goal(goal,now);break
                    self.memory.reject(goal,now)
                if not self.route:return
        if not self.route:self.stop();return
        self.route=prune_route(self.pose[:2],self.route,self.p('waypoint_tolerance'),self.tracking_clear)
        if not self.route:self.stop();return
        target=lookahead_target(self.pose[:2],self.route,self.p('lookahead'),self.tracking_clear,
            lambda a,b:segment_clear(self.preferred_free,self.fractional(a),self.fractional(b)))
        if target is None:
            self.route=[];self.stop();return
        self.drive(target,self.tracking_speed(target),self.dt)

    def tracking_speed(self,target):
        preferred_segment=segment_clear(self.preferred_free,self.fractional(self.pose[:2]),self.fractional(target))
        speed=self.p('speed') if preferred_segment else min(self.p('speed'),self.p('tight_space_speed'))
        # A remote tight HOME connection must not slow every wide corridor.
        if not preferred_segment and self.active_clearance<self.p('robot_radius')+self.p('safety_margin')-1e-6:
            speed=min(speed,self.p('narrow_space_speed'))
        # SLAM's ghost walls can erase the preferred mask in a physically wide
        # corridor. A fresh full scan may independently verify the whole local
        # segment, with a lower cruise cap than the normal 0.45 m/s speed.
        if not preferred_segment and getattr(self,'scan',None) is not None:
            age=(self.get_clock().now()-Time.from_msg(self.scan.header.stamp)).nanoseconds/1e9
            if 0.<=time.monotonic()-self.scan_time<=.2 and -.1<=age<=.2:
                dx,dy=target[0]-self.pose[0],target[1]-self.pose[1]
                c,s=math.cos(self.pose[2]),math.sin(self.pose[2])
                body=(c*dx+s*dy,-s*dx+c*dy)
                if scan_segment_clear(self.scan.ranges,self.scan.angle_min,self.scan.angle_increment,
                        self.scan.range_min,self.scan.range_max,body,
                        self.p('robot_radius')+self.p('safety_margin'),
                        uncertainty=.03+abs(age)*self.velocity):
                    speed=max(speed,min(self.p('speed'),self.p('scan_cruise_speed')))
        return speed

    def dock(self,now):
        """Correct final map drift against HOME's recorded LiDAR geometry."""
        if not self.docking:
            self.docking=True;self.dock_started=now;self.route=[];self.stop()
            self.get_logger().info('HOME docking: aligning live LiDAR to recorded launch scan')
        if now-self.dock_started>60.:
            self.fail('HOME scan alignment did not converge within 60 seconds');return
        if self.scan is not self.dock_scan:
            self.dock_scan=self.scan
            theta=self.home[2];c,s=math.cos(theta),math.sin(theta)
            dx,dy=self.pose[0]-self.home[0],self.pose[1]-self.home[1]
            initial=self.dock_pose or (c*dx+s*dy,-s*dx+c*dy,
                math.atan2(math.sin(self.pose[2]-theta),math.cos(self.pose[2]-theta)))
            points=scan_points(self.scan.ranges,self.scan.angle_min,self.scan.angle_increment,self.scan.range_min)
            self.dock_fit=self.home_alignment.locate(points,initial)
            if self.dock_fit is not None:self.dock_pose=self.dock_fit[0]
        if self.dock_fit is None:
            self.stop();self.dock_valid_since=None
            self.reason='Waiting for observable, consistent HOME scan alignment'
            if self.dock_invalid_since is None:self.dock_invalid_since=now
            if now-self.dock_invalid_since>self.p('localization_failure_timeout'):self.fail(self.reason)
            return
        self.dock_invalid_since=None
        dx,dy,heading=self.dock_pose;distance=math.hypot(dx,dy)
        self.reason=f'HOME scan alignment: distance {distance:.3f} m, heading {heading:.3f} rad'
        if distance<.05 and abs(heading)<.04:
            self.stop()
            if self.dock_valid_since is None:self.dock_valid_since=now
            if now-self.dock_valid_since>=1.:
                self.reason=self.completion_reason
                self.transition('home');self.save()
            return
        self.dock_valid_since=None
        # Fit is in the launch scan frame; convert its displacement to current body.
        c,s=math.cos(heading),math.sin(heading)
        target=(-c*dx-s*dy,s*dx-c*dy)
        yaw=self.pose[2];c,s=math.cos(yaw),math.sin(yaw)
        previous=(c*self.previous_world[0]+s*self.previous_world[1],
                  -s*self.previous_world[0]+c*self.previous_world[1])
        body,_=tracking_velocity((0.,0.,0.),target,previous,.12,self.p('acceleration'),self.dt)
        if distance<.05:body=(0.,0.)
        world=(c*body[0]-s*body[1],s*body[0]+c*body[1])
        endpoint=(self.pose[0]+world[0]*.25,self.pose[1]+world[1]*.25)
        if not self.clear(self.pose[:2],endpoint):self.stop();return
        requested=math.hypot(*body)
        allowed=swept_scan_limit(self.scan.ranges,self.scan.angle_min,self.scan.angle_increment,
            math.atan2(body[1],body[0]),self.p('robot_radius')+self.p('safety_margin'),
            requested,self.p('acceleration'),latency=.25,range_min=self.scan.range_min)
        factor=allowed/requested if requested>1e-9 else 0.
        cmd=Twist();cmd.linear.x=body[0]*factor;cmd.linear.y=body[1]*factor
        cmd.angular.z=max(-.3,min(.3,-.8*heading))
        self.previous_world=(world[0]*factor,world[1]*factor);self.velocity=allowed
        self.cmd.publish(cmd)

    def drive(self,target,speed,dt,physical=False):
        self.motion_limit_reason='tracking'
        body,world=tracking_velocity(self.pose,target,self.previous_world,speed,self.p('acceleration'),dt)
        if physical=='escape' and math.hypot(*world)>.06:
            factor=.06/math.hypot(*world)
            body=tuple(v*factor for v in body);world=tuple(v*factor for v in world)
        # Reject acceleration blending that would cut a corner, then start from rest.
        horizon=.25
        endpoint=(self.pose[0]+world[0]*horizon,self.pose[1]+world[1]*horizon)
        if not self.clear(self.pose[:2],endpoint,physical):
            body,world=tracking_velocity(self.pose,target,(0.,0.),speed,self.p('acceleration'),dt)
            endpoint=(self.pose[0]+world[0]*horizon,self.pose[1]+world[1]*horizon)
            if not self.clear(self.pose[:2],endpoint,physical):
                self.motion_limit_reason='map swept-step clearance';self.stop();return
        if physical=='escape' and not self.margin_escape.contains(endpoint):
            self.motion_limit_reason='margin escape distance bound';self.stop();return
        requested=math.hypot(*body);direction=math.atan2(body[1],body[0])
        allowed=swept_scan_limit(self.scan.ranges,self.scan.angle_min,self.scan.angle_increment,
            direction,self.p('robot_radius')+self.p('recovery_margin'),requested,self.p('acceleration'),
            latency=.25,range_min=self.scan.range_min)
        factor=allowed/requested if requested>1e-9 else 0.
        if allowed+1e-6<requested:self.motion_limit_reason='live laser swept-footprint limit'
        cmd=Twist();cmd.linear.x=body[0]*factor;cmd.linear.y=body[1]*factor
        heading=math.atan2(target[1]-self.pose[1],target[0]-self.pose[0])
        error=math.atan2(math.sin(heading-self.pose[2]),math.cos(heading-self.pose[2]))
        cmd.angular.z=max(-self.p('angular_speed'),min(self.p('angular_speed'),self.p('heading_gain')*error))
        self.previous_world=(world[0]*factor,world[1]*factor);self.velocity=allowed
        self.cmd.publish(cmd)

    def visualize(self):
        returning=(self.state in ('SHORTEST_PATH_PLANNING','RETURN_TO_HOME','MISSION_COMPLETE') or
                   (self.state=='RECOVERY' and self.recovery_return_state in ('SHORTEST_PATH_PLANNING','RETURN_TO_HOME')))
        path=self.return_path if returning else self.explore_path
        if not path.poses or math.dist(self.pose[:2],(path.poses[-1].pose.position.x,path.poses[-1].pose.position.y))>.08:
            path.poses.extend(self.path_message([self.pose[:2]]).poses)
        path.header=self.path_message([]).header
        (self.return_pub if returning else self.explore_pub).publish(path)
        self.marker(self.home_pub,[self.home[:2]],(0.,1.,0.))
        robot=Marker();robot.header.frame_id='map';robot.header.stamp=self.get_clock().now().to_msg();robot.type=Marker.CUBE;robot.action=Marker.ADD
        robot.pose.position.x=float(self.pose[0]);robot.pose.position.y=float(self.pose[1]);robot.pose.position.z=.06
        robot.pose.orientation.z=math.sin(self.pose[2]/2);robot.pose.orientation.w=math.cos(self.pose[2]/2)
        robot.scale.x=self.p('footprint_length');robot.scale.y=self.p('footprint_width');robot.scale.z=.12
        robot.color.r=.2;robot.color.g=.8;robot.color.b=1.;robot.color.a=1.;self.robot_pub.publish(robot)
        self.marker(self.visited_pub,[g.world for g in self.memory.completed],(.1,.7,.7))

    def save(self):
        import csv
        now=time.monotonic()
        metrics=dict(safety=getattr(self,'safety_status',{}),motors=getattr(self,'motor_status',{}),cpu_utilization_percent=100*(time.process_time()-getattr(self,'cpu_started',time.process_time()))/max(now-self.started,1e-9),peak_process_rss_kib=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss,total_distance_m=self.explore_distance+self.return_distance,state=self.state,reason=self.reason,total_mission_s=now-self.started,
            exploration_s=(self.exploration_end or now)-(self.exploration_started or self.started),
            exploration_distance_m=self.explore_distance,planned_return_distance_m=self.initial_return_distance,
            remaining_plan_distance_m=self.planned_distance,actual_return_distance_m=self.return_distance,
            tracking_plan_distance_m=self.tracking_plan_distance,
            active_clearance_m=self.active_clearance,home_connected=self.home_connected,
            local_scan_cleared_cells=self.local_cleared_cells,local_scan_hits=self.local_scan_hits,
            connectivity_observation_plans=self.connectivity_stage_count,
            home_route_distance_m=self.home_route_distance,
            total_budget_s=self.p('total_mission_budget'),
            return_reserve_s=self.deadline.reserve(1.25*self.home_route_distance) if self.home_route_distance is not None else None,
            replans=self.replans,planning_s=self.planning_seconds,recoveries=self.recoveries,
            active_goal_world=self.active_goal.world if self.active_goal else None,
            goal_generation=self.goal_retry.generation,goal_abandons=self.goal_abandons,
            same_goal_replans=self.same_goal_replans,last_replan_reason=self.last_replan_reason,
            consecutive_recovery_failures=self.recovery_policy.consecutive_failures,
            completed_observations=len(self.memory.completed),exploration_policy_complete=self.exploration_complete,
            collisions=None,reachable_coverage_percent=None,
            home_error_m=math.hypot(*self.dock_pose[:2]) if self.docking and self.dock_fit else (math.dist(self.pose[:2],self.home[:2]) if self.pose and self.home else None),
            slam_home_error_m=math.dist(self.pose[:2],self.home[:2]) if self.pose and self.home else None,
            home_scan_pose=self.dock_pose,home_scan_fit_rms_m=self.dock_fit[1] if self.dock_fit else None,
            retrace_distance_m=self.explore_distance,
            home_return_success=self.state=='MISSION_COMPLETE' and self.home is not None and self.pose is not None and (math.hypot(*self.dock_pose[:2]) if self.docking and self.dock_fit else math.dist(self.pose[:2],self.home[:2]))<self.p('home_tolerance'),
            success=self.state=='MISSION_COMPLETE' and (self.exploration_complete or getattr(self,'mode','complete') in ('shortest_path','return_home')))
        for out in (self.output,FilePath(self.p('output_dir'))):
            out.mkdir(parents=True,exist_ok=True)
            (out/'mission.json').write_text(json.dumps(metrics,indent=2))
            with (out/'mission.csv').open('w',newline='') as f:
                writer=csv.DictWriter(f,fieldnames=list(metrics));writer.writeheader();writer.writerow(metrics)
        (self.output/'shortest_path.json').write_text(json.dumps(dict(frame='map',grid_reference=getattr(self,'shortest_reference',[]),initial_return_reference=getattr(self,'initial_shortest_return',[]),grid_distance_m=self.planned_distance),indent=2))
        (self.output/'events.json').write_text(json.dumps(self.events,indent=2))
        (self.output/'trajectories.json').write_text(json.dumps(dict(
            exploration=[(p.pose.position.x,p.pose.position.y) for p in self.explore_path.poses],
            returning=[(p.pose.position.x,p.pose.position.y) for p in self.return_path.poses])))
        if self.map:
            grid=occupancy_grid_to_array(self.map)
            pixels=np.where(grid<0,205,np.where(grid>=50,0,254)).astype(np.uint8)
            with (self.output/'map.pgm').open('wb') as f:
                f.write(f'P5\n{grid.shape[1]} {grid.shape[0]}\n255\n'.encode());f.write(np.flipud(pixels).tobytes())
            origin=self.map.info.origin;q=origin.orientation
            yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
            (self.output/'map.yaml').write_text(f'image: map.pgm\nresolution: {self.map.info.resolution}\norigin: [{origin.position.x}, {origin.position.y}, {yaw}]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n')
            np.savez_compressed(self.output/'navigation_snapshot.npz',grid=grid,
                resolution=self.map.info.resolution,origin=[origin.position.x,origin.position.y,yaw],
                home=np.asarray(self.home or [],dtype=float),current=np.asarray(self.pose or [],dtype=float),
                scan_ranges=np.asarray(self.scan.ranges) if self.scan else [],
                scan_metadata=np.asarray([self.scan.angle_min,self.scan.angle_increment,
                    self.scan.range_min,self.scan.range_max]) if self.scan else [],
                scan_wall_age_s=time.monotonic()-self.scan_time if self.scan else -1.,
                scan_stamp=np.asarray([self.scan.header.stamp.sec,self.scan.header.stamp.nanosec]) if self.scan else [],
                planning_grid=self.grid,
                planning_input_grid=self.planning_input['raw_grid'] if self.planning_input else np.array([]),
                planning_input_pose=self.planning_input['pose'] if self.planning_input else [],
                planning_input_scan=self.planning_input['scan_ranges'] if self.planning_input else [],
                planning_input_scan_metadata=self.planning_input['scan_metadata'] if self.planning_input else [],
                planning_input_revision=self.planning_input['revision'] if self.planning_input else -1,
                route=np.asarray(self.route),active_clearance=self.active_clearance)
            if now-self.last_snapshot_history>=30. or self.state=='ERROR':
                import shutil
                history=self.output/'snapshots';history.mkdir(exist_ok=True)
                shutil.copyfile(self.output/'navigation_snapshot.npz',history/f'{now-self.started:09.2f}_{self.state}.npz')
                self.last_snapshot_history=now


def main(args=None):
    rclpy.init(args=args);node=Mission()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:
        # SIGINT can invalidate the context between ok() and the final publish.
        # Suppress that shutdown-only publish error while still persisting results.
        try:node.stop()
        except _rclpy.RCLError:pass
        node.save();node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
