"""Compare A* cost against an independently implemented Dijkstra reference."""
import heapq
import math
import numpy as np
from mecanum_bot_navigation.astar_planner import astar


def dijkstra(grid, start, goal):
    queue=[(0.,start)];seen=set()
    while queue:
        cost,(r,c)=heapq.heappop(queue)
        if (r,c) in seen: continue
        seen.add((r,c))
        if (r,c)==goal:return cost
        for dr in (-1,0,1):
            for dc in (-1,0,1):
                nr,nc=r+dr,c+dc
                if (dr==dc==0) or not (0<=nr<grid.shape[0] and 0<=nc<grid.shape[1]):continue
                if grid[nr,nc]!=0:continue
                if dr and dc and (grid[r+dr,c]!=0 or grid[r,c+dc]!=0):continue
                heapq.heappush(queue,(cost+math.hypot(dr,dc),(nr,nc)))
    return None


def test_random_maps_against_dijkstra():
    rng=np.random.default_rng(42)
    for _ in range(50):
        grid=np.where(rng.random((12,12))<0.22,100,0)
        grid[0,0]=grid[-1,-1]=0
        path=astar(grid,(0,0),(11,11),inflate_radius_cells=0)
        expected=dijkstra(grid,(0,0),(11,11))
        if expected is None:assert path is None
        else:assert math.isclose(sum(math.dist(a,b) for a,b in zip(path,path[1:])),expected)
