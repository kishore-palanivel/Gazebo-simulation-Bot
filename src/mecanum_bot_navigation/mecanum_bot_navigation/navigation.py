"""ROS-independent collision geometry, path tracking and exploration memory.

Positions passed to segment_clear are fractional (row, column) grid coordinates.
Closed-cell supercover traversal includes BOTH side cells at a corner crossing.
"""
from dataclasses import dataclass
import heapq
import math
import numpy as np
from .grid_utils import find_frontier_cells, cluster_frontiers
from .coverage_priority import visible_unknown_area,visible_unknown_indices,coverage_score


def inside(mask, cell):
    r, c = cell
    return 0 <= r < mask.shape[0] and 0 <= c < mask.shape[1]


def supercover(a, b):
    """Cells intersected by a closed segment; conservative on exact boundaries."""
    r, c = math.floor(a[0]), math.floor(a[1])
    er, ec = math.floor(b[0]), math.floor(b[1])
    yield r, c
    dr, dc = b[0]-a[0], b[1]-a[1]
    sr, sc = (1 if dr > 0 else -1), (1 if dc > 0 else -1)
    tr = ((r+1-a[0]) if dr>0 else (a[0]-r))/abs(dr) if dr else math.inf
    tc = ((c+1-a[1]) if dc>0 else (a[1]-c))/abs(dc) if dc else math.inf
    dtr, dtc = (1/abs(dr) if dr else math.inf), (1/abs(dc) if dc else math.inf)
    # Traversal cap protects against malformed floating point inputs.
    for _ in range(abs(er-r)+abs(ec-c)+3):
        if (r,c)==(er,ec):
            break
        if abs(tr-tc)<1e-10:
            yield r+sr,c
            yield r,c+sc
            r,c=r+sr,c+sc
            tr,tc=tr+dtr,tc+dtc
        elif tr<tc:
            r+=sr;tr+=dtr
        else:
            c+=sc;tc+=dtc
        yield r,c


def segment_clear(free, a, b):
    return all(inside(free,cell) and free[cell] for cell in supercover(a,b))


def first_route_obstruction(free,position,route,to_fractional,resolution):
    """Arc distance to entry into the first blocked inflated grid cell."""
    travelled=0.;previous=position
    for point in route:
        a=to_fractional(previous);b=to_fractional(point)
        length=math.dist(a,b)*resolution
        for cell in supercover(a,b):
            if inside(free,cell) and free[cell]:continue
            entry=0.;exit=1.
            for axis in (0,1):
                delta=b[axis]-a[axis]
                if abs(delta)>1e-12:
                    lo=(cell[axis]-a[axis])/delta;hi=(cell[axis]+1-a[axis])/delta
                    entry=max(entry,min(lo,hi));exit=min(exit,max(lo,hi))
            if entry<=exit+1e-10:return travelled+max(0.,entry)*length
            return travelled  # Conservative fallback on a boundary-touch cell.
        travelled+=length;previous=point
    return math.inf


def metric_segment_clear(grid,a,b,radius,resolution):
    """Exact swept-disc clearance from nonfree cell rectangles.

    Fractional (row,column) endpoints avoid treating the current pose as its
    cell centre when the emergency recovery mask has no spare map margin.
    """
    if resolution<=0 or radius<=0:raise ValueError('Invalid metric clearance')
    a=np.asarray(a,dtype=float);b=np.asarray(b,dtype=float);rad=radius/resolution
    if not np.all(np.isfinite(a)) or not np.all(np.isfinite(b)):return False
    low=np.minimum(a,b)-rad;high=np.maximum(a,b)+rad
    if np.any(low<0) or np.any(high>np.asarray(grid.shape)):return False
    r0,c0=np.floor(low).astype(int);r1,c1=np.ceil(high).astype(int)
    rr,cc=np.where(grid[r0:r1,c0:c1]!=0)
    if not len(rr):return True
    lo=np.column_stack((rr+r0,cc+c0)).astype(float);hi=lo+1.
    delta=b-a;length2=float(delta@delta)
    def endpoint_distance(point):
        gap=np.maximum(np.maximum(lo-point,point-hi),0.)
        return np.sum(gap*gap,axis=1)
    distance2=np.minimum(endpoint_distance(a),endpoint_distance(b))
    entry=np.zeros(len(lo));exit=np.ones(len(lo));intersects=np.ones(len(lo),dtype=bool)
    for axis in (0,1):
        if abs(delta[axis])<1e-12:
            intersects&=(a[axis]>=lo[:,axis])&(a[axis]<=hi[:,axis])
        else:
            t0=(lo[:,axis]-a[axis])/delta[axis];t1=(hi[:,axis]-a[axis])/delta[axis]
            entry=np.maximum(entry,np.minimum(t0,t1));exit=np.minimum(exit,np.maximum(t0,t1))
    intersects&=entry<=exit
    for corner in (lo,hi,np.column_stack((lo[:,0],hi[:,1])),np.column_stack((hi[:,0],lo[:,1]))):
        t=np.clip(((corner-a)@delta)/length2,0.,1.) if length2>1e-18 else np.zeros(len(lo))
        gap=corner-(a+t[:,None]*delta)
        distance2=np.minimum(distance2,np.sum(gap*gap,axis=1))
    distance2[intersects]=0.
    return not bool(np.any(distance2<rad*rad-1e-12))


def simplify_path(cells, free, preferred_free=None):
    """Greedy visibility pruning, preserving inflated-map collision clearance."""
    if not cells:
        return []
    result=[cells[0]];i=0
    while i<len(cells)-1:
        j=len(cells)-1
        while j>i+1:
            a,b=tuple(v+.5 for v in cells[i]),tuple(v+.5 for v in cells[j])
            mask=free if preferred_free is None else preferred_free
            if segment_clear(mask,a,b):break
            j-=1
        result.append(cells[j]);i=j
    return result


def clearance_penalty(free, resolution, preferred_free=None, reserve=.15):
    """Softly prefer corridor centres; hard safety stays in the free mask."""
    from scipy.ndimage import distance_transform_edt
    distance=distance_transform_edt(free)*resolution
    penalty=3.*np.clip(1.-distance/reserve,0.,1.)
    if preferred_free is not None:penalty=np.where(preferred_free,0.,penalty+.5)
    return penalty


class GridPlanner:
    """Cached eight-neighbour graph with C-backed shortest-path searches.

    Preserves the exact cardinal/diagonal costs and no-corner-cutting rule of
    A*. The zero-penalty route is the shortest-distance reference; the optional
    nonnegative penalty chooses a separate centre-biased tracking route.
    """
    def __init__(self, free, penalty=None):
        self.free=np.asarray(free,dtype=bool)
        self.penalty=None if penalty is None else np.asarray(penalty)
        if self.penalty is not None and (self.penalty.shape!=self.free.shape or
                not np.all(np.isfinite(self.penalty)) or np.any(self.penalty<0)):
            raise ValueError('Grid penalties must be finite, nonnegative and match free space')
        self.graphs={}

    def graph(self, weighted=False):
        from scipy.sparse import csr_matrix
        weighted=bool(weighted and self.penalty is not None)
        if weighted in self.graphs:return self.graphs[weighted]
        h,w=self.free.shape;indices=np.arange(h*w).reshape(h,w)
        rows=[];cols=[];costs=[]
        for dr,dc in ((1,0),(0,1),(1,1),(1,-1)):
            a=(slice(0,h-dr),slice(max(0,-dc),min(w,w-dc)))
            b=(slice(dr,h),slice(max(0,dc),min(w,w+dc)))
            valid=self.free[a]&self.free[b]
            if dr and dc:
                valid=valid&self.free[a[0],b[1]]&self.free[b[0],a[1]]
            src,dst=indices[a][valid],indices[b][valid]
            cost=np.full(len(src),math.hypot(dr,dc))
            if weighted:cost*=1.+(self.penalty[a][valid]+self.penalty[b][valid])/2
            rows.extend([src,dst]);cols.extend([dst,src]);costs.extend([cost,cost])
        graph=csr_matrix((np.concatenate(costs),(np.concatenate(rows),np.concatenate(cols))),shape=(h*w,h*w))
        self.graphs[weighted]=graph
        return graph

    def search(self,start,weighted=False):
        from scipy.sparse.csgraph import dijkstra
        if not inside(self.free,start) or not self.free[start]:return None,None
        return dijkstra(self.graph(weighted),directed=True,
                        indices=np.ravel_multi_index(start,self.free.shape),return_predecessors=True)

    def path(self,start,goal,weighted=False):
        if not inside(self.free,goal) or not self.free[goal]:return None
        distances,parents=self.search(start,weighted)
        if distances is None:return None
        current=int(np.ravel_multi_index(goal,self.free.shape))
        if not np.isfinite(distances[current]):return None
        source=int(np.ravel_multi_index(start,self.free.shape));path=[]
        while current!=source:
            path.append(tuple(int(v) for v in np.unravel_index(current,self.free.shape)))
            current=int(parents[current])
            if current<0:raise RuntimeError('Broken predecessor chain')
        path.append(tuple(start));return path[::-1]

    def distances(self,start):
        values,_=self.search(start)
        if values is None:return {}
        return {tuple(int(v) for v in np.unravel_index(i,self.free.shape)):float(values[i])
                for i in np.flatnonzero(np.isfinite(values))}


def shortest_tree(free, start):
    """One Dijkstra sweep for frontier geodesic distances and reachability."""
    if not inside(free,start) or not free[start]:
        return {},{}
    distances={start:0.};parents={};queue=[(0.,start)]
    while queue:
        distance,(r,c)=heapq.heappop(queue)
        if distance>distances[(r,c)]:continue
        for dr,dc in ((1,0),(-1,0),(0,1),(0,-1),(1,1),(1,-1),(-1,1),(-1,-1)):
            n=(r+dr,c+dc)
            if not inside(free,n) or not free[n]:continue
            if dr and dc and (not free[r+dr,c] or not free[r,c+dc]):continue
            nd=distance+math.hypot(dr,dc)
            if nd<distances.get(n,math.inf):
                distances[n]=nd;parents[n]=(r,c);heapq.heappush(queue,(nd,n))
    return distances,parents


@dataclass
class FrontierGoal:
    cell: tuple
    world: tuple
    unknown_cells: frozenset
    score: float


class ExplorationMemory:
    """Completed observations persist in world coordinates across map resizing.

    A completed neighbourhood is eligible again only if it exposes previously unseen
    unknown cells, not because a cluster centroid moved into another rounding bin.
    Failed goals have bounded cooldown rather than being declared explored.
    """
    def __init__(self, exclusion_radius=.65, retry_seconds=20.,viewpoint_separation=.2):
        self.completed=[]
        self.failed=[]
        self.exclusion_radius=exclusion_radius
        self.retry_seconds=retry_seconds
        self.viewpoint_separation=viewpoint_separation

    def complete(self, goal):
        self.completed.append(goal)

    def reject(self, goal, now):
        if goal is not None:self.failed.append((goal.world,now))

    def cooldown_remaining(self, now):
        """A temporary rejection cannot establish exploration completion."""
        return max(0.,max((stamp+self.retry_seconds-now for _,stamp in self.failed),default=0.))

    def eligible(self, world, unknown_cells, now):
        for point,stamp in self.failed:
            if now-stamp<self.retry_seconds and math.dist(point,world)<self.exclusion_radius:return False
        nearby=[old for old in self.completed if math.dist(old.world,world)<self.exclusion_radius]
        if nearby:
            seen=frozenset().union(*(old.unknown_cells for old in nearby))
            # Identical potential information from a different lateral view is
            # still useful: the earlier view may be occluded. Only suppress an
            # already attempted pose, not its entire neighbourhood.
            if (len(unknown_cells-seen)<5 and
                    min(math.dist(old.world,world) for old in nearby)<self.viewpoint_separation):return False
        return True


def observation_signature(grid,cell,resolution,to_world):
    width=grid.shape[1];scale=max(.1,resolution)
    indices=visible_unknown_indices(grid,cell,resolution,radius=1.2,unknown_depth=resolution)
    points=(to_world((int(i//width),int(i%width))) for i in indices)
    return frozenset((round(x/scale),round(y/scale)) for x,y in points)


def frontier_goals(grid, free, start, resolution, to_world, memory, now,
                   min_size=4, min_distance=.3, observation_radius=.6,
                   observation_reserve=.15, clearance_weight=8.):
    """Rank reachable observation points by geodesic cost and new information.

    Frontiers themselves need not be drivable: project them to a nearby safe
    observation point. Unknown cells are never entered by the planner.
    """
    distances=GridPlanner(free).distances(start)
    if not distances:return [],0
    # Uniformly sampling a long cluster can miss its only reachable observation
    # approach. Project every frontier cell to the reachable component first.
    from scipy.ndimage import distance_transform_edt
    reachable=np.zeros_like(free,dtype=bool)
    for cell in distances:reachable[cell]=True
    projected_distance,projected_indices=distance_transform_edt(~reachable,return_indices=True)
    # An observation pose on the first valid inflated cell has almost no map
    # noise reserve. Approach cost alone repeatedly selected those edge poses.
    # This is a soft preference: narrow approaches remain eligible and safe.
    slack=distance_transform_edt(np.pad(free,1,constant_values=False))[1:-1,1:-1]*resolution
    observation_penalty=clearance_weight*np.maximum(0.,observation_reserve-slack)/resolution
    clusters=[g for g in cluster_frontiers(find_frontier_cells(grid)) if len(g)>=min_size]
    goals=[];raw_candidates=0
    h,w=grid.shape
    raw_free=grid==0
    radius=max(1,math.ceil(observation_radius/resolution))
    for cluster in clusters:
        # A few representatives cover elongated frontiers without thousands of A* calls.
        reps=cluster[::max(1,len(cluster)//12)]
        choices=[]
        # Use the full local frontier, not a moving 12-point subsample. Remote
        # changes in a long cluster must not make an old local view seem new.
        for r,c in cluster:
            if projected_distance[r,c]>radius:continue
            cell=(int(projected_indices[0,r,c]),int(projected_indices[1,r,c]))
            if distances[cell]*resolution<min_distance:continue
            if segment_clear(raw_free,(cell[0]+.5,cell[1]+.5),(r+.5,c+.5)):
                choices.append((distances[cell]+2.*math.hypot(cell[0]-r,cell[1]-c),cell))
        for r,c in reps:
            for rr in range(max(0,r-radius),min(h,r+radius+1),2):
                for cc in range(max(0,c-radius),min(w,c+radius+1),2):
                    cell=(rr,cc)
                    if cell not in distances or math.hypot(rr-r,cc-c)>radius:continue
                    if distances[cell]*resolution<min_distance:continue
                    # Line of sight to frontier free cell must not cross walls/unknown.
                    if not segment_clear(raw_free,(rr+.5,cc+.5),(r+.5,c+.5)):continue
                    # A cheap pose far behind the frontier often reveals no new
                    # geometry. Prefer approaching the actual visible frontier,
                    # subject to the unchanged unknown/body keepout.
                    choices.append((distances[cell]+2.*math.hypot(rr-r,cc-c),cell))
        if not choices:continue
        ranked={(cost+float(observation_penalty[cell]),cell) for cost,cell in choices}
        for cost,cell in sorted(ranked):
            world=to_world(cell)
            # Observation memory must describe what this viewpoint can see.
            # A radius-only signature credits unknown cells behind walls to an
            # earlier visit and suppresses the lateral view needed at a junction.
            unknown=observation_signature(grid,cell,resolution,to_world)
            raw_candidates+=1
            if not memory.eligible(world,unknown,now):continue
            # Cluster length can be inflated by thin SLAM gaps along a wall.
            # Rank actual potential scan coverage against approach effort while
            # retaining the existing safe observation point for this cluster.
            gain=visible_unknown_area(grid,cell,resolution)
            goals.append(FrontierGoal(cell,world,unknown,
                coverage_score(cost*resolution-.1*math.sqrt(len(cluster)),gain)))
            break
    return sorted(goals,key=lambda g:g.score),raw_candidates


def lookahead_target(position, route, distance, clear, preferred_clear=None):
    """Farthest visible point within a path-length horizon, never around a wall."""
    if not route:return None
    previous=position;travel=0.;best=None;preferred=None
    for point in route:
        length=math.dist(previous,point)
        remaining=distance-travel
        if length>remaining and length>0:
            point=tuple(previous[i]+(point[i]-previous[i])*remaining/length for i in (0,1))
            length=remaining
        # Sample long segments as well as vertices. A preferred portion of a
        # bend may end before its next waypoint; a soft preference must never
        # leave the only target at the robot's current position.
        steps=max(1,math.ceil(length/.1)) if preferred_clear is not None else 1
        blocked=False
        for step in range(1,steps+1):
            candidate=tuple(previous[i]+(point[i]-previous[i])*step/steps for i in (0,1))
            if not clear(position,candidate):blocked=True;break
            best=candidate
            if preferred_clear is not None and preferred_clear(position,candidate):preferred=candidate
        if blocked:break
        travel+=length;previous=point
        if travel>=distance-1e-9:break
    if preferred is not None and math.dist(position,preferred)>=.08:return preferred
    return best


def tracking_velocity(pose, target, previous_world, speed, acceleration, dt, gain=1.6):
    """Holonomic planar controller: no grid-cell-sized speed cap or yaw deadlock."""
    dx,dy=target[0]-pose[0],target[1]-pose[1]
    length=math.hypot(dx,dy)
    desired=min(speed,gain*length)
    vx,vy=(desired*dx/length,desired*dy/length) if length>1e-9 else (0.,0.)
    delta=math.hypot(vx-previous_world[0],vy-previous_world[1]);limit=acceleration*dt
    if delta>limit:
        vx=previous_world[0]+(vx-previous_world[0])*limit/delta
        vy=previous_world[1]+(vy-previous_world[1])*limit/delta
    yaw=pose[2]
    return (math.cos(yaw)*vx+math.sin(yaw)*vy,-math.sin(yaw)*vx+math.cos(yaw)*vy),(vx,vy)


def swept_scan_limit(ranges, angle_min, angle_increment, direction, radius,
                     max_speed, deceleration, latency=.2, range_min=.12):
    """Speed whose swept circular footprint can stop before measured obstacles.

    Side walls beyond the footprint do not trigger a forward stop. NaNs and missing
    directional coverage stop motion. Infinite readings are valid open rays.
    """
    closest=math.inf;valid=0
    for i,d in enumerate(ranges):
        angle=angle_min+i*angle_increment-direction
        if math.cos(angle)>.8 and ((math.isfinite(d) and d>=range_min) or d==math.inf):valid+=1
        if not math.isfinite(d) or d<range_min:continue
        forward,lateral=d*math.cos(angle),d*math.sin(angle)
        if forward<=0 or abs(lateral)>=radius:continue
        collision_distance=max(0.,forward-math.sqrt(max(0.,radius**2-lateral**2)))
        closest=min(closest,collision_distance)
    if not valid:return 0.
    if closest==math.inf:return max_speed
    # v*latency + v^2/(2*a) <= distance
    return min(max_speed,max(0.,math.sqrt((deceleration*latency)**2+2*deceleration*closest)-deceleration*latency))


def scan_disc_clear(ranges,angle_increment,range_min,radius,range_max=math.inf):
    """Require full-circle valid laser coverage before a map-margin escape.

    The sensors_ready gate separately enforces freshness and frame identity.
    Invalid or too-short rays cannot establish the footprint as clear.
    """
    step=abs(angle_increment)
    if len(ranges)<16 or not math.isfinite(step) or step<=0 or range_max<radius:return False
    if (len(ranges)-1)*step<2*math.pi-2*step:return False
    return all(d==math.inf or (math.isfinite(d) and max(range_min,radius)<=d<=range_max) for d in ranges)


def scan_segment_clear(ranges,angle_min,angle_increment,range_min,range_max,target,radius,uncertainty=.03):
    """Conservative live-scan capsule check for a locally faster cruise speed.

    A beam-spacing allowance and measurement/pose uncertainty enlarge the tube.
    This is a soft speed permission; map checks and swept braking still apply.
    """
    if not scan_disc_clear(ranges,angle_increment,range_min,range_min,range_max):return False
    target=np.asarray(target,dtype=float);length=float(np.linalg.norm(target))
    if not np.all(np.isfinite(target)) or length<.1 or length>1.:return False
    clearance=radius+uncertainty+(length+radius)*abs(angle_increment)
    if length+clearance>=range_max:return False
    angle=angle_min+np.arange(len(ranges))*angle_increment
    distance=np.where(np.isposinf(ranges),range_max,np.asarray(ranges,dtype=float))
    points=np.column_stack((distance*np.cos(angle),distance*np.sin(angle)))
    t=np.clip((points@target)/(length*length),0.,1.)
    closest=points-t[:,None]*target
    return bool(np.all(np.sum(closest*closest,axis=1)>=clearance*clearance))


def prune_route(position, route, tolerance, clear):
    """Consume passed vertices using projection, with visibility before skipping.

    Lookahead may pass a vertex without entering its small tolerance circle. Keeping
    that vertex would make the lookahead horizon fold back onto the robot and stall.
    """
    result=list(route)
    while len(result)>1:
        first,second=result[:2]
        passed=sum((position[i]-first[i])*(second[i]-first[i]) for i in (0,1))>0
        if (math.dist(position,first)<tolerance or passed) and clear(position,second):result.pop(0)
        else:break
    if len(result)==1 and math.dist(position,result[0])<tolerance:result=[]
    return result
