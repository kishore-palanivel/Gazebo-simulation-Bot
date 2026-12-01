"""The acceptance auditor must reject unsafe or suboptimal recorded results."""
import importlib.util
from pathlib import Path
import numpy as np

spec=importlib.util.spec_from_file_location('validate_live_plans',Path(__file__).resolve().parents[1]/'tools/validate_live_plans.py')
module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)


def audit(tmp_path,shortest,route,free=None):
    folder=tmp_path/'results/run/planning_audits';folder.mkdir(parents=True)
    if free is None:free=np.ones((5,5),dtype=bool)
    np.savez_compressed(folder/'001.npz',free=free,shortest=np.array(shortest),tracking=np.array(shortest),
                        route=np.array(route),resolution=.1,returning=True)
    return module.audit_trial(tmp_path)


def test_live_auditor_accepts_matching_dijkstra_cost(tmp_path):
    result=audit(tmp_path,[(0,c) for c in range(5)],[(.5,.5),(.5,4.5)])
    assert result['passed'] and result['return_plans']==1
    assert result['results'][0]['astar_cost_m']==.4


def test_live_auditor_rejects_safe_but_suboptimal_grid_route(tmp_path):
    result=audit(tmp_path,[(0,0),(1,0),(1,1),(1,2),(1,3),(1,4),(0,4)],[(.5,.5),(.5,4.5)])
    assert not result['passed'] and not result['results'][0]['optimal']


def test_live_auditor_rejects_smoothing_through_a_wall(tmp_path):
    free=np.ones((5,5),dtype=bool);free[2,2]=False
    result=audit(tmp_path,[(0,c) for c in range(5)],[(.5,.5),(4.5,4.5)],free)
    assert not result['passed'] and not result['results'][0]['smoothed_route_safe']


def test_missing_plans_are_not_certified(tmp_path):
    assert not module.audit_trial(tmp_path)['passed']
