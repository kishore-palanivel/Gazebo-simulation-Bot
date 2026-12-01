"""Regression against the actual laptop map that falsely ended exploration."""
import math
from pathlib import Path
import numpy as np
from mecanum_bot_navigation.astar_planner import inflate_obstacles_metric,astar
from mecanum_bot_navigation.navigation import shortest_tree,frontier_goals,ExplorationMemory


def test_metric_clearance_does_not_double_round_into_half_metre():
    grid=np.zeros((31,31),dtype=int);grid[15,15]=100
    blocked=inflate_obstacles_metric(grid,.35,.05)
    assert blocked[15,22] # distance to cell rectangle .325m
    assert not blocked[15,23] # distance .375m, outside .35m keepout
    assert blocked[20,20] # diagonal rectangle distance .318m


def test_laptop_map_has_safe_home_route_and_unexplored_frontiers():
    data=np.load(Path(__file__).parent/'data/laptop_disconnected_map.npz')
    grid=data['grid'];res=float(data['resolution']);ox,oy,_=data['origin']
    cell=lambda p:(math.floor((p[1]-oy)/res),math.floor((p[0]-ox)/res))
    world=lambda c:(ox+(c[1]+.5)*res,oy+(c[0]+.5)*res)
    free=(grid==0)&~inflate_obstacles_metric(grid,.35,res)&~inflate_obstacles_metric(np.where(grid<0,100,0),.25,res)
    start,home=cell(data['current']),cell(data['home'])
    assert home in shortest_tree(free,start)[0]
    assert astar(np.where(free,0,100),start,home,inflate_radius_cells=0)
    goals,_=frontier_goals(grid,free,start,res,world,ExplorationMemory(),0.)
    assert goals, 'This real partial map must not be declared exploration-complete'
