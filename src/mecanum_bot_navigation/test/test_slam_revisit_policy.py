"""Revisit matching must correct drift without searching a neighbouring maze bay."""
from pathlib import Path
import yaml


def parameters():
    config=Path(__file__).resolve().parents[1]/'config/slam.yaml'
    return yaml.safe_load(config.read_text())['slam_toolbox']['ros__parameters']


def test_revisit_search_cannot_span_the_previous_wrong_room_offset():
    p=parameters()
    assert p['do_loop_closing'] and not p['use_scan_barycenter']
    # Candidate radius plus translational search half-width stays below the
    # reference corridor pitch, and far below the observed 2.1 m false closure.
    assert p['loop_search_maximum_distance']+p['loop_search_space_dimension']/2<1.05
    assert p['loop_match_minimum_response_fine']>=.75
    assert p['ceres_loss_function']=='HuberLoss'


def test_local_revisit_chain_has_enough_scan_support_at_cruise_speed():
    p=parameters()
    # Include one 15 Hz laser period for sampling quantization.
    maximum_spacing=max(p['minimum_travel_distance'],.45*(p['minimum_time_interval']+1/15))
    assert p['loop_match_minimum_chain_size']*maximum_spacing<=2*p['loop_search_maximum_distance']
    assert p['scan_buffer_size']>=p['loop_match_minimum_chain_size']
