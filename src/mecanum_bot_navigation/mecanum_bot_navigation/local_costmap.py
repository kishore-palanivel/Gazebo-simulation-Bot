"""Short-range laser clearing/marking over SLAM for navigation only.

Never writes to SLAM, clears unknown, or uses world geometry. A known occupied
cell is cleared only if all beams spanning its full angular footprint establish
free space beyond its farthest corner plus an uncertainty buffer. Actual laser
hits are marked afterward, so marking wins over clearing.
"""
import math
import numpy as np
from .navigation import scan_disc_clear,GridPlanner,inside


def connectivity_view_goal(free,body_free,start,home,resolution):
    """Locate a safe observation point before an obstructed HOME connection.

    The body-clearance guide is NEVER returned as a flown route. The returned
    goal stays in the current normal-clearance component and must be planned
    using that normal mask. No occupied or unknown body space is bridged.
    """
    from scipy.ndimage import label
    if not inside(free,start) or not free[start]:return None
    components,_=label(free);component=components[start]
    if inside(free,home) and components[home]==component:return None
    guide=GridPlanner(body_free,np.where(free,0.,100.)).path(start,home,weighted=True)
    if not guide:return None
    prefix=[]
    for cell in guide:
        if components[cell]!=component:break
        prefix.append(cell)
    if not prefix:return None
    goal=prefix[-1]
    if math.dist(start,goal)*resolution<.12:return None
    return goal


def scan_costmap(grid,pose_fractional,yaw,ranges,angle_min,angle_increment,
                 range_min,range_max,resolution,radius=1.5,clear_buffer=.08):
    result=grid.copy()
    if (not all(math.isfinite(v) for v in [*pose_fractional,yaw,angle_min,resolution,radius,clear_buffer,range_min,range_max]) or
            resolution<=0 or radius<=0 or clear_buffer<0 or
            not scan_disc_clear(ranges,angle_increment,range_min,range_min,range_max)):
        return result,0,0
    ranges=np.asarray(ranges,dtype=float)
    valid=np.where(np.isposinf(ranges),range_max,ranges)
    angles=angle_min+np.arange(len(ranges))*angle_increment
    pr,pc=pose_fractional;span=math.ceil(radius/resolution)+1
    r0,c0=max(0,math.floor(pr)-span),max(0,math.floor(pc)-span)
    r1,c1=min(grid.shape[0],math.floor(pr)+span+1),min(grid.shape[1],math.floor(pc)+span+1)
    if r0>=r1 or c0>=c1:return result,0,0
    rows,cols=np.where(grid[r0:r1,c0:c1]>=50)
    half_diagonal=resolution*math.sqrt(2)/2;cleared=0
    for row,col in zip(rows+r0,cols+c0):
        dx=(col+.5-pc)*resolution;dy=(row+.5-pr)*resolution
        distance=math.hypot(dx,dy)
        if distance+half_diagonal>radius:continue
        direction=math.atan2(dy,dx)-yaw
        width=math.asin(min(1.,half_diagonal/max(distance,1e-12)))+abs(angle_increment)
        sector=np.abs(np.arctan2(np.sin(angles-direction),np.cos(angles-direction)))<=width
        if np.count_nonzero(sector)<3:continue
        if float(valid[sector].min())>distance+half_diagonal+clear_buffer:
            result[row,col]=0;cleared+=1
    hits=0
    for index,distance in enumerate(ranges):
        if not math.isfinite(distance) or not range_min<=distance<min(radius,range_max):continue
        angle=yaw+angles[index]
        row=math.floor(pr+distance*math.sin(angle)/resolution)
        col=math.floor(pc+distance*math.cos(angle)/resolution)
        if 0<=row<grid.shape[0] and 0<=col<grid.shape[1]:
            result[row,col]=100;hits+=1
    return result,cleared,hits
