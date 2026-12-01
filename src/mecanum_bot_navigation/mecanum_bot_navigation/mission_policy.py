"""ROS-independent clearance selection and whole-mission time accounting."""
import math
from scipy.ndimage import label


def reachable_unknown_count(grid,start,radius,resolution):
    """Completion proof only; this optimistic mask must never drive the robot.

    Unknown space matters only if a footprint could enter it without crossing
    known occupied cells. Thin wall gaps and sealed rooms do not prevent a
    reachable-space exploration mission from completing.
    """
    import numpy as np
    from .astar_planner import inflate_obstacles_metric
    mask=~inflate_obstacles_metric(grid,radius,resolution)
    r,c=start
    if not (0<=r<mask.shape[0] and 0<=c<mask.shape[1]) or not mask[start]:return None
    components,_=label(mask)
    return int(np.count_nonzero((components==components[start])&(grid<0)))


def connected(mask, start, home):
    """Four-connectivity equals no-corner-cutting eight-neighbour reachability."""
    if any(not (0 <= r < mask.shape[0] and 0 <= c < mask.shape[1])
           or not mask[r, c] for r, c in (start, home)):
        return False
    components, _ = label(mask)
    return bool(components[start] == components[home])


def widest_actionable_clearance(masks,start,home,actionable):
    """Return the widest HOME-connected safe mask with a usable goal.

    ``actionable(radius, mask)`` evaluates current mission goals, including
    observation-memory and reachability constraints. Clearance is only relaxed
    through the caller's prevalidated tiers; no mask is synthesized here.
    """
    for radius,mask in masks:
        if connected(mask,start,home) and actionable(radius,mask):
            return radius,mask
    return None


class ClearancePolicy:
    """Prefer nominal clearance; use bounded tight-space tiers when necessary.

    Every supplied mask must independently include occupied and unknown keepout.
    A smaller tier never permits an occupied/unknown cell or a physical-radius
    violation. Hysteresis prevents toggling on each noisy map revision.
    """
    def __init__(self, hold_seconds=15.):
        self.radius = None
        self.narrow_since = -math.inf
        self.hold_seconds = hold_seconds

    def select(self, masks, start, home, now):
        # Descending physical clearance, e.g. .35, .32, .30 metres.
        choices = [(radius, mask) for radius, mask in masks
                   if connected(mask, start, home)]
        if not choices:
            # Do not keep exploring a component cut off from HOME.
            return masks[-1][0], masks[-1][1], False
        radius, mask = choices[0]
        if radius < masks[0][0]-1e-9:
            self.narrow_since = now
        if self.radius is not None and radius > self.radius and now-self.narrow_since < self.hold_seconds:
            radius, mask = next(((r, m) for r, m in choices if r <= self.radius), (radius, mask))
        self.radius = radius
        return radius, mask, True


class MissionDeadline:
    """Reserve a conservative known-route return, docking and uncertainty budget."""
    def __init__(self, total_seconds=1680., return_speed=.15,
                 docking_seconds=60., reserve_seconds=30., minimum_return_seconds=120.):
        if total_seconds <= 0 or return_speed <= 0:
            raise ValueError('Mission duration and return speed must be positive')
        self.total_seconds = total_seconds
        self.return_speed = return_speed
        self.docking_seconds = docking_seconds
        self.reserve_seconds = reserve_seconds
        self.minimum_return_seconds = minimum_return_seconds

    def reserve(self, home_distance):
        if home_distance is None or not math.isfinite(home_distance):
            return math.inf
        return max(self.minimum_return_seconds,
                   home_distance/self.return_speed+self.docking_seconds+self.reserve_seconds)

    def should_return(self, elapsed, exploration_elapsed, exploration_limit, home_distance):
        return (exploration_elapsed >= exploration_limit or
                self.total_seconds-elapsed <= self.reserve(home_distance))


class MarginEscape:
    """One bounded attempt to regain the normal recovery margin.

    The caller must separately prove body-radius map clearance and full live
    scan clearance. Neither a new map nor a timeout restarts this allowance.
    """
    def __init__(self, max_seconds=5., max_distance=.35):
        self.max_seconds=max_seconds;self.max_distance=max_distance
        self.reset()

    def reset(self):
        self.started=None;self.origin=None

    def permit(self,now,position,body_clear,scan_clear):
        if not body_clear or not scan_clear:return False
        if self.started is None:
            self.started=now;self.origin=tuple(position)
        return (now-self.started<self.max_seconds and
                math.dist(position,self.origin)<self.max_distance)

    def contains(self,position):
        return self.origin is not None and math.dist(position,self.origin)<=self.max_distance
