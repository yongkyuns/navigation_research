"""Negative control: continue straight through the existing turn/outage fork."""
import json
from unittest.mock import patch

import numpy as np
import pytest

from experiments.curve_paths.evaluate import JoinedTracker, normalized_graph, replay
from experiments.planar_paths.adapter import PlanarPathTracker
from routefusion import simulate


ORIGINAL_TRUTH = simulate.Case.truth


def straight_truth(case, t):
    if case.name != 'turn_outage':
        return ORIGINAL_TRUTH(case, t)
    distance = case.speed*t
    group = 'main' if distance <= 300. else 'east_branch'
    return (np.array([distance, 0.]), np.array([case.speed, 0.]), 0.,
            np.zeros(2), 0., group)


def latch_epochs(result):
    correct, wrong, offroad = set(), set(), set()
    for epoch, truth in zip(result['epochs'], result['truth']):
        assert epoch['t'] == truth['t']
        if epoch['status'] != 'LATCHED':
            continue
        if truth['true_group'] is None:
            offroad.add(epoch['t'])
        elif truth['map_available']:
            target = correct if epoch['route_group'] == truth['true_group'] else wrong
            target.add(epoch['t'])
    return correct, wrong, offroad


@pytest.mark.parametrize('seed', range(100, 110))
def test_joined_curve_does_not_add_wrong_exit_latch_epochs_when_driving_straight(seed):
    # Only physical motion/road truth changes. The existing outage, GNSS bias,
    # sensor noise and RNG progression are shared by both tracker arms.
    with patch.object(simulate.Case, 'truth', straight_truth):
        control = replay('turn_outage', seed, PlanarPathTracker, graph=normalized_graph)
        joined = replay('turn_outage', seed, JoinedTracker, control, normalized_graph)
    assert joined.result['raw_bit_checks'] == 720
    for key in ('initial_raw_sha256', 'input_sha256', 'truth_sha256',
                'raw_event_sha256', 'raw_trace_sha256'):
        assert joined.result[key] == control.result[key]
    expected, actual = latch_epochs(control.result), latch_epochs(joined.result)
    assert actual[1] <= expected[1], f'New wrong-exit latch epochs: {sorted(actual[1]-expected[1])}'
    assert actual[2] <= expected[2]
    assert joined.result['metrics']['offmap_latch_count'] <= control.result['metrics']['offmap_latch_count']
    assert sum(e['status']=='OFF_MAP' for e in joined.result['epochs']) <= sum(
        e['status']=='OFF_MAP' for e in control.result['epochs'])
    record = dict(seed=seed, raw_bit_checks=joined.result['raw_bit_checks'], arms={})
    for name, owner, epochs in [('control', control, expected), ('joined', joined, actual)]:
        record['arms'][name] = dict(rmse_m=owner.result['metrics']['output_rmse_m'],
            correct_latched=len(epochs[0]), wrong_latched=len(epochs[1]),
            wrong_latch_epochs=sorted(epochs[1]), offroad_latched=len(epochs[2]),
            off_map_status=sum(e['status']=='OFF_MAP' for e in owner.result['epochs']))
    print('straight_exit '+json.dumps(record, sort_keys=True))
