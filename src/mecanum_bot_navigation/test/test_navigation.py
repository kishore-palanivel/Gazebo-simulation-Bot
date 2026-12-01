import math
import numpy as np
from mecanum_bot_navigation.navigation import (segment_clear,simplify_path,lookahead_target,
    tracking_velocity,swept_scan_limit,ExplorationMemory,FrontierGoal,shortest_tree,frontier_goals)
from mecanum_bot_navigation.grid_utils import bfs_reachable_free_cells


def test_supercover_prevents_smoothing_through_corner():
    free=np.ones((6,6),dtype=bool);free[0,1]=False
    assert not segment_clear(free,(.5,.5),(2.5,2.5))
    assert segment_clear(free,(.5,.5),(4.5,.5))
    free[3,0]=False
    assert not segment_clear(free,(.5,.5),(4.5,.5))


def test_smooth_path_preserves_clearance():
    free=np.ones((8,8),dtype=bool);free[3,:6]=False
    cells=[(1,c) for c in range(1,8)]+[(r,7) for r in range(2,7)]
    path=simplify_path(cells,free)
    assert len(path)<len(cells)
    assert all(segment_clear(free,tuple(v+.5 for v in a),tuple(v+.5 for v in b)) for a,b in zip(path,path[1:]))


def test_lookahead_removes_grid_cell_speed_cap():
    route=[(i*.05,0.) for i in range(1,41)]
    target=lookahead_target((0.,0.),route,.65,lambda a,b:True)
    previous=(0.,0.)
    for _ in range(30):body,previous=tracking_velocity((0.,0.,0.),target,previous,.45,.6,.05)
    assert math.isclose(body[0],.45)
    assert body[1]==0.


def test_lookahead_does_not_see_through_wall():
    target=lookahead_target((0.,0.),[(.3,0.),(.3,.8)],1.,lambda a,b:b[1]<.1)
    assert target==(.3,0.)


def test_holonomic_body_frame_rotation_and_acceleration():
    body,world=tracking_velocity((0.,0.,math.pi/2),(2.,0.),(0.,0.),.45,.6,.1)
    assert math.isclose(world[0],.06)
    assert math.isclose(body[1],-.06)


def test_swept_footprint_ignores_clear_side_wall_but_stops_in_front():
    rays=[math.inf]*361
    rays[270]=.5 # +90 degrees, outside .28m footprint
    assert swept_scan_limit(rays,-math.pi,math.pi/180,0.,.28,.45,.6)==.45
    rays[180]=.25
    assert swept_scan_limit(rays,-math.pi,math.pi/180,0.,.28,.45,.6)==0.
    assert swept_scan_limit([math.nan]*361,-math.pi,math.pi/180,0.,.28,.45,.6)==0.


def test_completed_targets_not_selected_again_without_new_unknown():
    mem=ExplorationMemory();unknown=frozenset((i,0) for i in range(10))
    goal=FrontierGoal((1,1),(1.,1.),unknown,1.)
    mem.complete(goal)
    assert not mem.eligible((1.1,1.1),unknown,100.)
    assert mem.eligible((1.1,1.1),unknown|frozenset((i,1) for i in range(10)),100.)
    mem.reject(FrontierGoal((2,2),(3.,3.),unknown,2.),0.)
    assert not mem.eligible((3.,3.),unknown,1.)
    assert mem.eligible((3.,3.),unknown,21.)


def test_blocked_seed_is_not_reachable():
    grid=np.zeros((4,4),dtype=int);blocked=np.zeros_like(grid,dtype=bool);blocked[0,0]=True
    assert bfs_reachable_free_cells(grid,(0,0),blocked)==set()
    grid[0,0]=-1
    assert bfs_reachable_free_cells(grid,(0,0))==set()


def test_frontiers_project_to_safe_reachable_observation_cells():
    grid=np.full((30,30),-1,dtype=int);grid[2:28,2:20]=0
    free=grid==0;free[:,:4]=False;free[:,18:]=False
    goals,_=frontier_goals(grid,free,(15,10),.1,lambda c:(c[1]*.1,c[0]*.1),ExplorationMemory(),0.)
    assert goals
    distances,_=shortest_tree(free,(15,10))
    assert all(g.cell in distances and free[g.cell] for g in goals)


def test_passed_bend_cannot_fold_lookahead_back_onto_robot():
    from mecanum_bot_navigation.navigation import prune_route
    position=(6.6731559965,1.1826027970)
    route=[(6.475,.925),(6.975,1.575),(6.975,1.625)]
    new=prune_route(position,route,.09,lambda a,b:True)
    assert new[0]==route[1]
    target=lookahead_target(position,new,.65,lambda a,b:True)
    assert math.dist(position,target)>.3
    assert prune_route(position,route,.09,lambda a,b:False)==route
