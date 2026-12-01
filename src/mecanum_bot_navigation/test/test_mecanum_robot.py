import math
from types import SimpleNamespace as NS
import numpy as np
import pytest
from mecanum_bot_navigation.mecanum import Geometry,PID,SlewLimiter
from mecanum_bot_navigation.motor_hal import MockMotorDriver,PhysicalMotorDriver,serial_command
from mecanum_bot_navigation.lidar import filter_ranges,scan_valid,safe_velocity

def scan(ranges=None):
 return NS(angle_min=-math.pi,angle_max=math.pi-2*math.pi/360,angle_increment=2*math.pi/360,range_min=.12,range_max=12.,ranges=[math.inf]*360 if ranges is None else ranges,header=NS(stamp=NS(sec=1,nanosec=0)))

@pytest.mark.parametrize('v',[(.1,0,0),(-.1,0,0),(0,.1,0),(0,-.1,0),(.1,.1,0),(-.1,.1,0),(0,0,.4),(.1,.1,.2)])
def test_all_mecanum_motion_roundtrips(v):
 g=Geometry(.05,.25,.25,120.,(-1,1,-1,1))
 assert np.allclose(g.forward(g.inverse(v)),v)

def test_wheel_saturation_preserves_body_direction():
 g=Geometry(.05,.25,.25,10.)
 target=np.array([1.,.3,.7]);w=g.inverse(target);v=g.forward(w)
 assert max(abs(w))<=10*2*math.pi/60+1e-12
 assert np.allclose(v/v[0],target/target[0])

def test_slew_brakes_before_reversal():
 s=SlewLimiter(2.,4.)
 assert np.allclose(s.update([2]*4,.1),.2)
 assert np.allclose(s.update([-2]*4,.1),0)
 assert np.allclose(s.update([-2]*4,.1),-.2)
 s.reset();assert not s.value.any()

def test_pid_saturation_antiwindup():
 p=PID(1,1,0)
 for _ in range(100):assert p.step(10,0,.1)==1
 assert p.integral==0
 assert p.step(0,0,.1)==0

def test_hal_failure_and_watchdog():
 h=MockMotorDriver(.3);h.set_speeds([1,2,-1,-2],1)
 assert h.healthy(1.1)
 assert not h.healthy(1.4) and h.command==[0]*4
 h.connected=False
 with pytest.raises(ConnectionError):h.set_speeds([1]*4,2)
 with pytest.raises(RuntimeError):PhysicalMotorDriver()
 assert b'false' in serial_command(1,[1]*4)

def test_invalid_ranges_and_no_return_distinction():
 a=filter_ranges([math.nan,-math.inf,0,.1,.12,1,13,math.inf],.12,12)
 assert np.isnan(a[:4]).all() and np.allclose(a[4:6],[.12,1]) and np.isnan(a[6]) and np.isposinf(a[7])

def test_scan_expiry_future_partial_and_malformed():
 s=scan();assert scan_valid(s,1.1)
 assert not scan_valid(s,3) and not scan_valid(s,.9)
 s.angle_max=0;assert not scan_valid(s,1.1)
 s=scan([math.nan]*360);assert not scan_valid(s,1.1)

@pytest.mark.parametrize('index',[0,45,90,135,180,225,270,315])
@pytest.mark.parametrize('velocity',[(.2,0,0),(-.2,0,0),(0,.2,0),(.2,.2,0),(0,0,.5)])
def test_obstacles_stop_all_directions(index,velocity):
 s=scan();s.ranges[index]=.27
 assert safe_velocity(s,velocity,.35,.35,.05,.6,.3)==(0,0,0)

def test_clear_scan_and_invalid_blind_sector():
 s=scan();v=(.2,.1,.2)
 assert safe_velocity(s,v,.35,.35,.05,.6,.3)==v
 s.ranges[100]=math.nan;assert safe_velocity(s,v,.35,.35,.05,.6,.3)==(0,0,0)

def test_dynamic_obstacle_changes_original_plan():
 from mecanum_bot_navigation.astar_planner import astar
 from mecanum_bot_navigation.navigation import segment_clear
 g=np.zeros((15,15),dtype=int);start=(7,1);goal=(7,13)
 a=astar(g,start,goal,inflate_radius_cells=0);assert a is not None
 g[7,7]=100
 assert not segment_clear(g==0,start,goal)
 b=astar(g,start,goal,inflate_radius_cells=0)
 assert b and (7,7) not in b
 assert all(segment_clear(g==0,(x[0]+.5,x[1]+.5),(y[0]+.5,y[1]+.5)) for x,y in zip(b,b[1:]))

def test_parallel_corridor_is_unobservable():
 from mecanum_bot_navigation.lidar import translational_observability
 s=scan();angle=s.angle_min+np.arange(360)*s.angle_increment
 # Infinite corridor walls y=+-1, reject returns outside sensor maximum.
 ranges=1/np.maximum(abs(np.sin(angle)),1e-12);ranges[ranges>12]=math.inf;s.ranges=ranges
 assert translational_observability(s)<.005
 s.ranges=np.minimum(2/np.maximum(abs(np.cos(angle)),1e-12),1/np.maximum(abs(np.sin(angle)),1e-12))
 assert translational_observability(s)>.05


def test_side_wall_does_not_block_parallel_motion_but_forward_wall_does():
 s=scan();s.ranges[270]=.4
 assert safe_velocity(s,(.4,0,0),.35,.35,.05,.6,.3)==(.4,0,0)
 s.ranges[180]=.4
 assert safe_velocity(s,(.4,0,0),.35,.35,.05,.6,.3)==(0.,0.,0.)

def test_localization_discontinuity_is_rejected():
 from mecanum_bot_navigation.localization_health import PoseMonitor
 m=PoseMonitor();assert m.observe((0,0,0),1)
 assert m.observe((.05,.02,.03),1.1)
 assert not m.observe((2,0,0),1.2)
 assert not m.observe((math.nan,0,0),1.3)
 assert not m.observe((0,0,0),.5)

def test_estop_service_invalidates_pre_stop_command():
 from mecanum_bot_navigation.command_guard import CommandGuard
 published=[];n=NS(command=None,last_command=3.,pub=NS(publish=published.append))
 res=CommandGuard.set_estop(n,NS(data=True),NS())
 assert res.success and n.estop and n.last_command==-math.inf
 assert published[-1].linear.x==0
 CommandGuard.set_estop(n,NS(data=False),NS())
 assert not n.estop and n.last_command==-math.inf

def test_controller_stops_without_ramp_on_safety_zero_and_link_loss(monkeypatch):
 from mecanum_bot_navigation import controller_node as module
 outputs=[];g=Geometry(.05,.25,.25,120.);h=MockMotorDriver()
 p={'command_timeout':.3,'closed_loop':False,'feedback_timeout':.2,'sensor_timeout':1.,'footprint_length':.35,'footprint_width':.35,'clearance':.05,'deceleration':.6,'mount_x':0.,'mount_y':0.,'mount_yaw':0.}
 n=NS(scan=scan(),scan_time=1.,get_clock=lambda:NS(now=lambda:NS(nanoseconds=1000000000)),g=g,hal=h,slew=SlewLimiter(15,25),pids=[PID(.1,.01,0) for _ in range(4)],target=g.inverse((.2,.1,.1)),last=1.,previous=.98,estop=False,
      get_parameter=lambda k:NS(value=p[k]),wheels=NS(publish=outputs.append),effort=NS(publish=lambda m:None),sim=NS(publish=outputs.append))
 n.halt=lambda *args:module.Controller.halt(n,*args)
 monkeypatch.setattr(module.time,'monotonic',lambda:1.)
 module.Controller.tick(n)
 assert any(abs(v)>0 for v in h.command)
 n.target=np.zeros(4);module.Controller.tick(n)
 assert h.command==[0]*4 and not n.slew.value.any()
 n.target=g.inverse((.2,0,0));h.connected=False;module.Controller.tick(n)
 assert h.command==[0]*4 and outputs[-1].linear.x==0


def test_configured_shorter_range_is_distinct_from_invalid_sensor_return():
 a=filter_ranges([6.,13.,math.inf],.12,5.,reported_maximum=12.)
 assert np.isposinf(a[0]) and np.isnan(a[1]) and np.isposinf(a[2])
