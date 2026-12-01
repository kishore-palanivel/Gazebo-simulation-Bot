"""Local LiDAR registration for HOME docking, without world or truth inputs."""
import math
import numpy as np


def scan_points(ranges, angle_min, angle_increment, range_min=.12, maximum=4.):
    ranges=np.asarray(ranges,dtype=float)
    angles=angle_min+np.arange(len(ranges))*angle_increment
    valid=np.isfinite(ranges)&(ranges>=range_min)&(ranges<=maximum)
    return np.column_stack((ranges[valid]*np.cos(angles[valid]),
                            ranges[valid]*np.sin(angles[valid])))


class HomeAlignment:
    """Bounded point-to-line ICP against the scan recorded while stopped at HOME.

    Only locally continuous reference surfaces provide normals. Reject low overlap,
    large corrections, poor residuals and unobservable geometry instead of treating
    a failed fit as arrival. SLAM supplies the initial local estimate, not truth.
    """
    def __init__(self, points):
        points=np.asarray(points,dtype=float)
        if len(points)<30:raise ValueError('Insufficient HOME scan points')
        before=points-np.roll(points,1,axis=0)
        after=np.roll(points,-1,axis=0)-points
        valid=(np.linalg.norm(before,axis=1)<.3)&(np.linalg.norm(after,axis=1)<.3)
        tangents=before+after;length=np.linalg.norm(tangents,axis=1)
        valid &= length>1e-5
        self.points=points[valid]
        tangents=tangents[valid]/length[valid,None]
        self.normals=np.column_stack((-tangents[:,1],tangents[:,0]))
        if len(self.points)<30:raise ValueError('Insufficient continuous HOME surfaces')

    def locate(self, points, initial):
        source=np.asarray(points,dtype=float)
        if len(source)<30:return None
        pose=np.array(initial,dtype=float)
        if not np.all(np.isfinite(pose)):return None
        initial=pose.copy()
        for _ in range(35):
            c,s=math.cos(pose[2]),math.sin(pose[2])
            rotated=source@np.array([[c,s],[-s,c]])
            moved=rotated+pose[:2]
            distances=np.sum((moved[:,None,:]-self.points[None,:,:])**2,axis=2)
            nearest=np.argmin(distances,axis=1)
            normals=self.normals[nearest]
            errors=np.sum((moved-self.points[nearest])*normals,axis=1)
            valid=(distances[np.arange(len(source)),nearest]<.65**2)&(np.abs(errors)<.5)
            if np.count_nonzero(valid)<30:return None
            # Robust weights retain both wall directions despite doorway occlusions.
            weights=np.sqrt(np.minimum(1.,.08/np.maximum(np.abs(errors[valid]),1e-6)))
            jac=np.column_stack((normals[:,0],normals[:,1],
                -normals[:,0]*rotated[:,1]+normals[:,1]*rotated[:,0]))[valid]
            jac*=weights[:,None]
            delta,_,_,_=np.linalg.lstsq(jac,-errors[valid]*weights,rcond=None)
            delta[:2]=np.clip(delta[:2],-.15,.15);delta[2]=np.clip(delta[2],-.08,.08)
            pose+=delta
            if np.linalg.norm(delta)<1e-5:break
        # Re-evaluate at the fitted pose, using strict final correspondence gates.
        c,s=math.cos(pose[2]),math.sin(pose[2])
        rotated=source@np.array([[c,s],[-s,c]]);moved=rotated+pose[:2]
        distances=np.sum((moved[:,None,:]-self.points[None,:,:])**2,axis=2)
        nearest=np.argmin(distances,axis=1);normals=self.normals[nearest]
        errors=np.sum((moved-self.points[nearest])*normals,axis=1)
        valid=(distances[np.arange(len(source)),nearest]<.20**2)&(np.abs(errors)<.08)
        count=np.count_nonzero(valid)
        if count<30 or count/len(source)<.5:return None
        rms=float(np.sqrt(np.mean(errors[valid]**2)))
        jac=np.column_stack((normals[:,0],normals[:,1],
            -normals[:,0]*rotated[:,1]+normals[:,1]*rotated[:,0]))[valid]
        eigen=np.linalg.eigvalsh(jac.T@jac/count)
        if rms>.045 or eigen[0]<.015:return None
        if np.linalg.norm(pose[:2]-initial[:2])>.8 or abs(pose[2]-initial[2])>.35:return None
        pose[2]=math.atan2(math.sin(pose[2]),math.cos(pose[2]))
        return tuple(pose),rms,count/len(source)
