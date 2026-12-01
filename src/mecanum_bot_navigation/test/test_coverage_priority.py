"""Spend exploration time on visible unknown regions rather than small map gaps."""
import numpy as np
from mecanum_bot_navigation.coverage_priority import visible_unknown_area,visible_unknown_indices,coverage_score
from mecanum_bot_navigation.navigation import frontier_goals,ExplorationMemory
from mecanum_bot_navigation.astar_planner import inflate_obstacles_metric


def test_known_wall_occludes_unknown_and_map_is_not_modified():
    grid=np.zeros((81,81),dtype=int);grid[:,41:]=-1;grid[:,40]=100
    before=grid.copy()
    assert visible_unknown_area(grid,(40,25),.1)==0.
    assert np.array_equal(grid,before)
    grid[37:44,40]=0
    assert visible_unknown_area(grid,(40,25),.1)>0.


def test_observation_memory_does_not_claim_unknown_behind_a_corner():
    from mecanum_bot_navigation.navigation import FrontierGoal
    grid=np.zeros((80,80),dtype=int);grid[:35,40]=100;grid[25:35,44:52]=-1
    old=(30,32);lateral=(38,36);resolution=.05
    world=lambda cell:((cell[1]+.5)*resolution,(cell[0]+.5)*resolution)
    signature=lambda indices:frozenset((round(world(divmod(int(i),80))[0]/.1),
                                       round(world(divmod(int(i),80))[1]/.1)) for i in indices)
    before=signature(visible_unknown_indices(grid,old,resolution,radius=1.2))
    after=signature(visible_unknown_indices(grid,lateral,resolution,radius=1.2))
    assert not before and len(after)>5
    memory=ExplorationMemory();memory.complete(FrontierGoal(old,world(old),before,0.))
    assert memory.eligible(world(lateral),after,1.)
    # The old radius-only memory would suppress this still-unseen view.
    blind=signature(np.flatnonzero(grid<0))
    old_memory=ExplorationMemory(viewpoint_separation=.65);old_memory.complete(FrontierGoal(old,world(old),blind,0.))
    assert not old_memory.eligible(world(lateral),after,1.)


def test_large_unseen_region_is_prioritized_over_nearby_sliver():
    grid=np.full((60,90),100,dtype=int)
    grid[25:36,5:66]=0;grid[18:44,66:87]=-1;grid[25:27,30:32]=-1
    free=(grid==0)&~inflate_obstacles_metric(grid,.3,.1)&~inflate_obstacles_metric(np.where(grid<0,100,0),.25,.1)
    original=free.copy()
    goals,_=frontier_goals(grid,free,(30,25),.1,lambda c:(c[1]*.1,c[0]*.1),ExplorationMemory(),0.)
    assert len(goals)==2
    assert goals[0].cell[1]>50 and goals[1].cell[1]<40
    assert all(free[g.cell] and grid[g.cell]==0 for g in goals)
    assert np.array_equal(free,original)


def test_unknown_depth_is_bounded_and_zero_gain_frontiers_stay_eligible():
    grid=np.full((101,101),-1,dtype=int);grid[48:53,48:53]=0
    shallow=visible_unknown_area(grid,(50,50),.05,unknown_depth=.25)
    deep=visible_unknown_area(grid,(50,50),.05,unknown_depth=2.)
    assert 0<shallow<deep
    assert np.isfinite(coverage_score(1.,0.))
    assert coverage_score(1.,.5)<coverage_score(1.,.01)
    assert coverage_score(1.,.5)<coverage_score(10.,.5)


def test_map_edges_and_rotation_of_scan_pattern_cannot_add_outside_information():
    grid=np.zeros((11,11),dtype=int)
    assert visible_unknown_area(grid,(0,0),.1)==0.
    grid[-1,-1]=-1
    assert 0<visible_unknown_area(grid,(5,5),.1)<=.01+1e-10


def test_useful_local_frontier_beats_large_optimistic_gain_across_maze():
    # Mirrors the observed trial-1 detour: the gain/travel ratio chose a 40 m
    # approach instead of finishing a useful 16 m approach in the current area.
    assert coverage_score(16.,.225)<coverage_score(40.,.775)
    # Equal information should preserve the established travel ordering.
    assert coverage_score(2.,.2)<coverage_score(5.,.2)
