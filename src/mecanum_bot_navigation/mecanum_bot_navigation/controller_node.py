"""Mock wheel controller; physical backend deliberately fail-closed."""
import math,time,json
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.clock import Clock,ClockType
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from rclpy.qos import qos_profile_sensor_data
from .lidar import scan_valid,safe_velocity
from std_msgs.msg import Float64MultiArray,Bool,String
from std_srvs.srv import SetBool
from .mecanum import Geometry,SlewLimiter,PID
from .motor_hal import MockMotorDriver,PhysicalMotorDriver
class Controller(Node):
    def __init__(self):
        super().__init__('mecanum_controller')
        defaults=dict(backend='mock',wheel_radius=.05,wheelbase=.25,track_width=.25,max_rpm=120.,polarity=[1,1,1,1],wheel_acceleration=15.,wheel_deceleration=25.,command_timeout=.3,feedback_timeout=.2,closed_loop=False,footprint_length=.35,footprint_width=.35,clearance=.05,deceleration=.6,mount_x=0.,mount_y=0.,mount_yaw=0.,sensor_timeout=1.,kp=.1,ki=.01,kd=0.)
        for k,v in defaults.items():self.declare_parameter(k,v)
        p=lambda k:self.get_parameter(k).value
        for name in ('command_timeout','feedback_timeout','sensor_timeout','footprint_length','footprint_width','clearance','deceleration'):
            if not math.isfinite(p(name)) or p(name)<=0:raise ValueError('Positive finite controller parameter required: '+name)
        self.g=Geometry(p('wheel_radius'),p('wheelbase'),p('track_width'),p('max_rpm'),p('polarity'))
        self.hal=MockMotorDriver(p('command_timeout')) if p('backend')=='mock' else PhysicalMotorDriver()
        self.slew=SlewLimiter(p('wheel_acceleration'),p('wheel_deceleration'));self.pids=[PID(p('kp'),p('ki'),p('kd')) for _ in range(4)]
        self.scan=None;self.scan_time=-math.inf
        self.target=np.zeros(4);self.last=-math.inf;self.feedback_time=-math.inf;self.feedback=None;self.estop=False;self.previous=time.monotonic()
        self.wheels=self.create_publisher(Float64MultiArray,'/wheels/setpoints',1);self.effort=self.create_publisher(Float64MultiArray,'/wheels/efforts',1)
        self.sim=self.create_publisher(Twist,'/sim/cmd_vel',1)
        self.status=self.create_publisher(String,'/motors/status',10);self.last_status=-math.inf;self.stop_reason='initializing'
        self.create_subscription(Twist,'/cmd_vel',self.receive,1)
        self.create_subscription(LaserScan,'/scan',self.on_scan,qos_profile_sensor_data)
        self.create_subscription(Float64MultiArray,'/wheels/measured_rad_s',self.measure,1)
        self.create_subscription(Bool,'/motors/connected',self.connection,1)
        self.create_service(SetBool,'/motors/emergency_stop',self.stop_service)
        self.clock=Clock(clock_type=ClockType.STEADY_TIME);self.create_timer(.02,self.tick,clock=self.clock)
    def on_scan(self,msg):
        if msg.header.frame_id=='laser_frame' and scan_valid(msg,self.get_clock().now().nanoseconds*1e-9,self.get_parameter('sensor_timeout').value):
            self.scan=msg;self.scan_time=time.monotonic()
        else:self.scan=None;self.scan_time=-math.inf;self.halt('scan_invalid')
    def connection(self,msg):
        self.hal.connected=msg.data
        if not msg.data:self.last=-math.inf;self.halt('communication_lost')
    def stop_service(self,req,res):
        self.estop=req.data;self.last=-math.inf;self.halt('emergency_stop' if req.data else 'awaiting_fresh_command');res.success=True;return res
    def receive(self,msg):
        try:self.target=self.g.inverse((msg.linear.x,msg.linear.y,msg.angular.z));self.last=time.monotonic()
        except ValueError:self.last=-math.inf;self.halt('invalid_command')
    def measure(self,msg):
        if len(msg.data)==4 and np.isfinite(msg.data).all():self.feedback=np.asarray(msg.data);self.feedback_time=time.monotonic()
        else:self.feedback_time=-math.inf
    def report(self,reason):
        if not hasattr(self,'status'):return
        now=time.monotonic();changed=reason!=self.stop_reason;self.stop_reason=reason
        if changed or now-self.last_status>=.5:
            self.status.publish(String(data=json.dumps(dict(reason=reason,enabled=reason=='ready',latched=self.estop))))
            self.last_status=now
    def halt(self,reason='zero_command'):
        self.hal.stop();self.slew.reset()
        for p in self.pids:p.reset()
        self.wheels.publish(Float64MultiArray(data=[0.]*4));self.effort.publish(Float64MultiArray(data=[0.]*4));self.sim.publish(Twist())
        Controller.report(self,reason)
    def tick(self):
        now=time.monotonic();dt=min(.1,max(.001,now-self.previous));self.previous=now
        fresh=0<=now-self.last<self.get_parameter('command_timeout').value
        closed=self.get_parameter('closed_loop').value
        fresh=fresh and self.scan is not None and 0<=now-self.scan_time<self.get_parameter('sensor_timeout').value
        fresh=fresh and (not closed or 0<=now-self.feedback_time<self.get_parameter('feedback_timeout').value)
        # A zero safety command bypasses ramp limits and PID immediately.
        if self.estop:self.halt('emergency_stop');return
        if not self.hal.connected:self.halt('communication_lost');return
        if not fresh:
            reason='scan_timeout' if self.scan is None or not 0<=now-self.scan_time<self.get_parameter('sensor_timeout').value else 'feedback_timeout' if closed and not 0<=now-self.feedback_time<self.get_parameter('feedback_timeout').value else 'command_timeout'
            self.halt(reason);return
        if not np.any(self.target):self.halt('zero_command');return
        wheels=self.slew.update(self.target,dt)
        # Recheck actual post-ramp actuation: steering changes can retain a
        # component of the previous wheel speeds, unlike the desired cmd_vel.
        p=lambda k:self.get_parameter(k).value
        if not scan_valid(self.scan,self.get_clock().now().nanoseconds*1e-9,p('sensor_timeout')):self.halt('scan_stamp_or_data_invalid');return
        actual=self.g.forward(wheels)
        safe=safe_velocity(self.scan,tuple(actual),p('footprint_length'),p('footprint_width'),p('clearance'),p('deceleration'),p('command_timeout')+.04,(p('mount_x'),p('mount_y'),p('mount_yaw')))
        if np.any(actual) and not any(safe):self.halt('scan_collision_or_blind_sector');return
        try:self.hal.set_speeds(wheels,now)
        except ConnectionError:self.halt('communication_lost');return
        if not self.hal.healthy(now):self.halt('motor_ack_timeout');return
        self.wheels.publish(Float64MultiArray(data=wheels.tolist()))
        if closed:self.effort.publish(Float64MultiArray(data=[pid.step(t,m,dt) for pid,t,m in zip(self.pids,wheels,self.feedback)]))
        # Simulation actuation only. Never published as measured odometry.
        v=self.g.forward(wheels);out=Twist();out.linear.x,out.linear.y,out.angular.z=map(float,v);self.sim.publish(out)
        Controller.report(self,'ready')

def main(args=None):
    rclpy.init(args=args);n=Controller()
    try:rclpy.spin(n)
    except KeyboardInterrupt:pass
    finally:
        if rclpy.ok():n.halt()
        n.hal.close();n.destroy_node();rclpy.try_shutdown()
