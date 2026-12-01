"""X roller arrangement; wheel order FL, FR, RL, RR. SI units, REP-103."""
from dataclasses import dataclass
import math
import numpy as np

@dataclass
class Geometry:
    radius: float
    wheelbase: float
    track: float
    max_rpm: float
    polarity: tuple = (1,1,1,1)
    def __post_init__(self):
        if not all(math.isfinite(v) and v>0 for v in (self.radius,self.wheelbase,self.track,self.max_rpm)):
            raise ValueError('Geometry and RPM must be finite and positive')
        if len(self.polarity)!=4 or any(p not in (-1,1) for p in self.polarity):raise ValueError('Four direction polarities required')
    @property
    def matrix(self):
        k=(self.wheelbase+self.track)/2
        return np.array([[1,-1,-k],[1,1,k],[1,1,-k],[1,-1,k]],float)/self.radius
    def inverse(self,velocity):
        v=np.asarray(velocity,float)
        if v.shape!=(3,) or not np.isfinite(v).all():raise ValueError('Finite vx, vy, wz required')
        w=self.matrix@v;limit=self.max_rpm*2*math.pi/60
        w*=min(1,limit/max(np.max(np.abs(w)),1e-12))
        return w*np.asarray(self.polarity)
    def forward(self,measured_wheels):
        w=np.asarray(measured_wheels,float)
        if w.shape!=(4,) or not np.isfinite(w).all():raise ValueError('Four finite measured speeds required')
        return np.linalg.pinv(self.matrix)@(w*np.asarray(self.polarity))

class SlewLimiter:
    def __init__(self,acceleration,deceleration):
        if min(acceleration,deceleration)<=0:raise ValueError('Positive slew limits required')
        self.acc=acceleration;self.dec=deceleration;self.value=np.zeros(4)
    def reset(self):self.value[:]=0
    def update(self,target,dt):
        target=np.asarray(target,float)
        if not np.isfinite(target).all() or not 0<dt<=.5:raise ValueError('Invalid slew input')
        # Cross zero before reversing; braking can use a separate limit.
        opposite=self.value*target<0
        effective=np.where(opposite,0,target)
        limits=np.where(np.abs(effective)>np.abs(self.value),self.acc,self.dec)*dt
        self.value+=np.clip(effective-self.value,-limits,limits)
        return self.value.copy()

class PID:
    def __init__(self,kp,ki,kd,limit=1.):
        if not all(math.isfinite(v) and v>=0 for v in (kp,ki,kd)) or not math.isfinite(limit) or limit<=0:raise ValueError('Invalid PID configuration')
        self.kp=kp;self.ki=ki;self.kd=kd;self.limit=limit;self.reset()
    def reset(self):self.integral=0.;self.previous=None
    def step(self,target,measured,dt):
        if not all(math.isfinite(v) for v in (target,measured,dt)) or dt<=0:raise ValueError('Invalid feedback')
        e=target-measured;derivative=0 if self.previous is None else (e-self.previous)/dt
        candidate=self.integral+e*dt;raw=self.kp*e+self.ki*candidate+self.kd*derivative
        out=max(-self.limit,min(self.limit,raw))
        if abs(raw)<=self.limit or e*raw<0:self.integral=candidate
        self.previous=e;return out
