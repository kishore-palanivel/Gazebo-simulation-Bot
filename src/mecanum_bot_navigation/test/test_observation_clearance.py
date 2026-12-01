"""Observation target selection must avoid brittle map-edge poses when possible."""
import numpy as np
from scipy.ndimage import distance_transform_edt
from mecanum_bot_navigation.astar_planner import inflate_obstacles_metric
from mecanum_bot_navigation.navigation import frontier_goals,ExplorationMemory,segment_clear


def scene():
    grid=np.full((32,50),-1,dtype=int);grid[:,:31]=0
    grid[0,:31]=100;grid[31,:31]=100;grid[:,0]=100
    free=(grid==0)&~inflate_obstacles_metric(grid,.3,.1)&~inflate_obstacles_metric(np.where(grid<0,100,0),.25,.1)
    return grid,free


def test_observation_keeps_reserve_instead_of_shortest_boundary_pose():
    grid,free=scene();slack=distance_transform_edt(free)*.1
    args=(grid,free,(4,5),.1,lambda c:(c[1]*.1,c[0]*.1),ExplorationMemory(),0.)
    before,_=frontier_goals(*args,clearance_weight=0.)
    after,_=frontier_goals(*args)
    assert before and after and slack[before[0].cell]<.15
    assert slack[after[0].cell]>=.15
    assert free[after[0].cell] and grid[after[0].cell]==0
    # The observation still directly sees a nearby free/unknown boundary.
    r,c=after[0].cell
    assert (30-c)*.1<=.6
    assert segment_clear(grid==0,(r+.5,c+.5),(r+.5,30.5))


def test_narrow_approach_is_kept_when_extra_reserve_is_unavailable():
    grid,free=scene();free[:15]=False;free[16:]=False
    assert distance_transform_edt(free).max()*.1<.15
    goals,_=frontier_goals(grid,free,(15,5),.1,lambda c:(c[1]*.1,c[0]*.1),ExplorationMemory(),0.)
    assert goals and all(free[g.cell] for g in goals)
    # No physical safety mask is widened to create the observation.
    assert all(grid[g.cell]==0 for g in goals)
