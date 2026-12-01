"""Conservative scan validation and footprint-aware all-direction stopping."""
import math
import numpy as np

def filter_ranges(ranges,minimum,maximum,reported_maximum=None):
    if not 0<minimum<maximum:raise ValueError('Invalid range limits')
    a=np.asarray(ranges,float).copy()
    # +inf is a no-return indication. NaN, negative/zero and below-min are unknown.
    a[(~np.isfinite(a))&(~np.isposinf(a))]=np.nan
    a[np.isfinite(a)&(a<minimum)]=np.nan
    reported=maximum if reported_maximum is None else reported_maximum
    a[np.isfinite(a)&(a>reported)]=np.nan
    a[np.isfinite(a)&(a>maximum)]=np.inf
    return a

def scan_valid(scan,now,timeout=1.,minimum_fraction=.95):
    vals=(scan.angle_min,scan.angle_max,scan.angle_increment,scan.range_min,scan.range_max)
    if not all(math.isfinite(v) for v in vals):return False
    if not 0<scan.range_min<scan.range_max or scan.angle_increment<=0 or len(scan.ranges)<8:return False
    if abs((scan.angle_max-scan.angle_min)-(len(scan.ranges)-1)*scan.angle_increment)>2*scan.angle_increment:return False
    if len(scan.ranges)*scan.angle_increment<2*math.pi-.05:return False
    age=now-(scan.header.stamp.sec+scan.header.stamp.nanosec*1e-9)
    if not 0<=age<timeout:return False
    a=np.asarray(scan.ranges)
    valid=(np.isfinite(a)&(a>=scan.range_min)&(a<=scan.range_max))|np.isposinf(a)
    return bool(np.mean(valid)>=minimum_fraction)

def safe_velocity(scan,velocity,length,width,clearance,deceleration,latency,mount=(0,0,0)):
    """Enclose rotating rectangle by its circumcircle; stop on insufficient angular support.

    Any invalid ray stops motion: unknown rays cannot certify a swept volume. This
    intentionally sacrifices availability in blind sectors. z/overhang hazards need
    a separate physical safety system before hardware autonomy can be enabled.
    """
    vx,vy,wz=velocity
    if not all(math.isfinite(v) for v in velocity):return (0.,0.,0.)
    a=np.asarray(scan.ranges,float)
    if len(a)<8 or np.isnan(a).any() or np.isneginf(a).any():return (0.,0.,0.)
    angles=scan.angle_min+np.arange(len(a))*scan.angle_increment+mount[2]
    finite=np.isfinite(a)
    if np.any(a[finite]<scan.range_min):return (0.,0.,0.)
    x=mount[0]+a[finite]*np.cos(angles[finite]);y=mount[1]+a[finite]*np.sin(angles[finite])
    radius=math.hypot(length,width)/2
    speed=math.hypot(vx,vy)
    stop=speed*latency+speed*speed/(2*deceleration)
    if stop+radius+clearance+math.hypot(mount[0],mount[1])>=scan.range_max:return (0.,0.,0.)
    # Rotation is bounded by the circumscribed footprint at every yaw. Check
    # the full translational braking segment, including side and rear obstacles.
    ex,ey=(vx/speed*stop,vy/speed*stop) if speed>1e-12 else (0.,0.)
    length2=ex*ex+ey*ey
    t=np.clip((x*ex+y*ey)/length2,0.,1.) if length2>1e-18 else np.zeros(len(x))
    distance=np.hypot(x-t*ex,y-t*ey)
    if len(distance) and np.min(distance)<=radius+clearance:return (0.,0.,0.)
    return tuple(velocity)

def translational_observability(scan):
    """Normal-direction information ratio; reject open space / parallel-wall degeneracy.

    This is an additional stop heuristic, not a proof that scan matching is correct.
    Adjacent points spanning discontinuities are excluded.
    """
    a=np.asarray(scan.ranges,float);angles=scan.angle_min+np.arange(len(a))*scan.angle_increment
    good=np.isfinite(a)&(a>=scan.range_min)&(a<=scan.range_max)
    a=np.where(good,a,0.);points=np.column_stack((a*np.cos(angles),a*np.sin(angles)))
    tangent=np.diff(points,axis=0);norm=np.linalg.norm(tangent,axis=1)
    valid=good[:-1]&good[1:]&(norm>1e-5)&(norm<.4)
    if np.count_nonzero(valid)<20:return 0.
    t=tangent[valid]/norm[valid,None];normals=np.column_stack((-t[:,1],t[:,0]));e=np.linalg.eigvalsh(normals.T@normals)
    return float(e[0]/max(e[1],1e-12))
