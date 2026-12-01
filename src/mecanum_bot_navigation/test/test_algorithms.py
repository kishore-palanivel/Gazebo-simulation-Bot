import math
from types import SimpleNamespace as NS
import numpy as np
from mecanum_bot_navigation.astar_planner import astar, inflate_obstacles
from mecanum_bot_navigation.grid_utils import find_frontier_cells, world_to_grid, grid_to_world
from mecanum_bot_navigation.autonomous_mission import next_state


def test_blocked_endpoints():
    grid = np.zeros((5,5),dtype=int)
    for value in (-1,100):
        grid[4,4] = value
        assert astar(grid,(0,0),(4,4),inflate_radius_cells=0) is None
    assert astar(grid,(-1,0),(0,0)) is None


def test_no_corner_cutting():
    grid=np.array([[0,100],[100,0]])
    assert astar(grid,(0,0),(1,1),inflate_radius_cells=0) is None


def test_optimal_empty_grid():
    path=astar(np.zeros((8,8),dtype=int),(0,0),(7,5),inflate_radius_cells=0)
    assert math.isclose(sum(math.dist(a,b) for a,b in zip(path,path[1:])),5*math.sqrt(2)+2)


def test_inflation_preserved_at_start():
    grid=np.zeros((7,7),dtype=int);grid[3,3]=100
    assert inflate_obstacles(grid,2)[3,1]
    assert astar(grid,(3,2),(0,0),inflate_radius_cells=2) is None


def test_frontier():
    grid=np.array([[-1,-1,-1],[-1,0,-1],[100,100,100]])
    assert find_frontier_cells(grid)==[(1,1)]
    assert not find_frontier_cells(np.zeros((5,5),dtype=int))


def test_grid_rotation_and_negative():
    info=NS(resolution=0.1,origin=NS(position=NS(x=0.,y=0.),orientation=NS(x=0.,y=0.,z=0.,w=1.)))
    assert world_to_grid(-0.01,-0.01,info)==(-1,-1)
    info.origin.orientation.z=math.sin(0.4);info.origin.orientation.w=math.cos(0.4)
    assert world_to_grid(*grid_to_world(4,7,info),info)==(4,7)


def test_mission_transitions():
    state='INITIALIZATION'
    for event in ('start','ready','complete','saved','planned','home'):
        state=next_state(state,event)
    assert state=='MISSION_COMPLETE'
    assert next_state('RETURN_TO_HOME','failure')=='ERROR'
    assert next_state('SENSOR_CHECK','home')=='SENSOR_CHECK'
