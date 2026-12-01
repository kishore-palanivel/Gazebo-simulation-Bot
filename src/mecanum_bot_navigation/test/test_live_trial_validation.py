"""Acceptance boundaries must not count incomplete telemetry as success."""
import importlib.util
from pathlib import Path
import pytest

spec = importlib.util.spec_from_file_location(
    'run_live_trial', Path(__file__).resolve().parents[3] / 'tools/run_live_trial.py')
runner = importlib.util.module_from_spec(spec)
spec.loader.exec_module(runner)


def reports():
    return ({'success': True, 'state': 'MISSION_COMPLETE'},
            dict(state='MISSION_COMPLETE', truth_received=True, contact_sensor_received=True,
                 ground_truth_home_error_m=.10, reachable_coverage_percent=95., collisions=0))


def test_requested_per_run_boundaries():
    mission, evaluation = reports()
    assert runner.validate_mission(mission, evaluation) is True
    evaluation['ground_truth_home_error_m'] = .10001
    assert runner.validate_mission(mission, evaluation) is False


@pytest.mark.parametrize('key,value', [
    ('ground_truth_home_error_m', None), ('ground_truth_home_error_m', float('nan')),
    ('reachable_coverage_percent', float('inf')), ('truth_received', False),
    ('contact_sensor_received', False)])
def test_missing_or_invalid_evidence_cannot_pass(key, value):
    mission, evaluation = reports()
    evaluation[key] = value
    assert runner.validate_mission(mission, evaluation) is None


@pytest.mark.parametrize('key,value', [
    ('collisions', 1), ('reachable_coverage_percent', 94.99), ('state', 'ERROR')])
def test_failed_outcomes(key, value):
    mission, evaluation = reports()
    evaluation[key] = value
    assert runner.validate_mission(mission, evaluation) is False


def test_no_live_data_is_unverified():
    assert runner.validate_mission(None, None) is None
