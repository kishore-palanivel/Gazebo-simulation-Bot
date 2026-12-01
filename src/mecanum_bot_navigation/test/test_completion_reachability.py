import numpy as np
from mecanum_bot_navigation.mission_policy import reachable_unknown_count
from mecanum_bot_navigation.navigation import ExplorationMemory,FrontierGoal


def maze(window):
    grid=np.zeros((40,60),dtype=int);grid[:,30:]=-1
    grid[0,:]=grid[-1,:]=100;grid[:,0]=grid[:,-1]=100
    grid[:,29]=100;grid[window,29]=0
    return grid


def test_visible_but_nontraversable_window_is_not_reachable_unknown():
    grid=maze(slice(19,22));before=grid.copy()
    assert reachable_unknown_count(grid,(20,10),.2,.05)==0
    assert np.array_equal(grid,before)


def test_unknown_room_with_footprint_wide_entry_prevents_completion():
    assert reachable_unknown_count(maze(slice(10,30)),(20,10),.2,.05)>0


def test_invalid_start_cannot_certify_completion():
    assert reachable_unknown_count(maze(slice(10,30)),(0,0),.2,.05) is None


def test_parallax_view_is_not_suppressed_by_a_completed_neighbourhood():
    memory=ExplorationMemory(viewpoint_separation=.2)
    unknown=frozenset((i,0) for i in range(10))
    memory.complete(FrontierGoal((1,1),(1.,1.),unknown,0.))
    assert not memory.eligible((1.05,1.05),unknown,10.)
    assert memory.eligible((1.3,1.1),unknown,10.)
