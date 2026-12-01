"""Live return-disconnect regression and conservative laser-layer invariants."""
import importlib.util
import math
from pathlib import Path
from types import SimpleNamespace as NS
import numpy as np
import pytest
from mecanum_bot_navigation.local_costmap import scan_costmap
from mecanum_bot_navigation.navigation import GridPlanner
from mecanum_bot_navigation.grid_utils import world_to_grid
from mecanum_bot_navigation.autonomous_mission import Mission,next_state
from mecanum_bot_navigation import autonomous_mission as production

ROOT=Path(__file__).resolve().parents[3]
spec=importlib.util.spec_from_file_location('captured_layer_fixture',ROOT/'tools/replay_margin_trap.py')
helper=importlib.util.module_from_spec(spec);spec.loader.exec_module(helper)


def test_actual_late_return_failure_regains_nominal_home_path(monkeypatch):
    monkeypatch.setattr(production.time,'monotonic',lambda:1.)
    data=Path(__file__).parent/'data/live_return_disconnect.npz'
    node,_,_=helper.fixture(data)
    start=world_to_grid(*node.pose[:2],node.map.info);home=world_to_grid(*node.home[:2],node.map.info)
    assert node.home_connected and node.active_clearance==.35
    assert node.grid_planner.path(start,home)
    raw=np.load(data)['grid']
    assert np.array_equal(np.asarray(node.map.data).reshape(raw.shape),raw)
    assert node.local_cleared_cells>0 and node.local_scan_hits>0
    assert not np.any((raw<0)&(node.grid==0)), 'Unknown cannot become free from this layer'
    node.scan_time=.5;node.map_revision+=1
    Mission.process_map(node)
    assert not node.home_connected and node.local_cleared_cells==0


def test_layer_clears_only_directly_verified_known_ghosts_within_radius():
    grid=np.zeros((101,101),dtype=int)
    grid[50,60]=100;grid[50,90]=100;grid[50,59]=-1
    fixed,cleared,hits=scan_costmap(grid,(50.5,50.5),0.,[2.]*360,-math.pi,2*math.pi/360,.12,12.,.05)
    assert fixed[50,60]==0 and cleared==1
    assert fixed[50,90]==100 and fixed[50,59]==-1 and hits==0
    assert grid[50,60]==100, 'The original SLAM array must not be mutated'


def test_occluded_cell_stays_blocked_and_live_hit_is_marked():
    grid=np.zeros((101,101),dtype=int);grid[50,65]=100
    rays=[2.]*360;rays[178:183]=[.5]*5
    fixed,_,hits=scan_costmap(grid,(50.5,50.5),0.,rays,-math.pi,2*math.pi/360,.12,12.,.05)
    assert fixed[50,65]==100
    assert hits and np.any(fixed[49:52,59:62]>=50)


def test_rotated_body_scan_is_projected_into_grid_axes():
    grid=np.zeros((101,101),dtype=int);grid[60,50]=grid[50,60]=100
    rays=[2.]*360;rays[178:183]=[.3]*5
    fixed,_,_=scan_costmap(grid,(50.5,50.5),math.pi/2,rays,-math.pi,2*math.pi/360,.12,12.,.05)
    assert fixed[60,50]==100 and fixed[50,60]==0


@pytest.mark.parametrize('bad',[math.nan,-math.inf,.05])
def test_invalid_scan_cannot_clear_a_map_cell(bad):
    grid=np.zeros((101,101),dtype=int);grid[50,60]=100
    rays=[2.]*360;rays[0]=bad
    result,cleared,_=scan_costmap(grid,(50.5,50.5),0.,rays,-math.pi,2*math.pi/360,.12,12.,.05)
    assert cleared==0 and np.array_equal(result,grid)


def test_remote_tight_connection_does_not_slow_a_verified_wide_segment():
    params=dict(speed=.45,tight_space_speed=.2,narrow_space_speed=.15,robot_radius=.25,safety_margin=.1)
    node=NS(preferred_free=np.ones((10,10),dtype=bool),pose=(2.5,2.5,0.),
            fractional=lambda p:(p[1],p[0]),p=lambda key:params[key],active_clearance=.3)
    assert Mission.tracking_speed(node,(5.5,2.5))==.45
    node.preferred_free[2,4]=False
    assert Mission.tracking_speed(node,(5.5,2.5))==.15
    node.active_clearance=.35
    assert Mission.tracking_speed(node,(5.5,2.5))==.2


def test_budget_return_is_not_labeled_mapping_complete():
    assert next_state('EXPLORATION','return_requested')=='SHORTEST_PATH_PLANNING'
    assert next_state('EXPLORATION','complete')=='MAPPING_COMPLETE'
