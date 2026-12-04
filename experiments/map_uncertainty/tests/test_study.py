"""Independent controls for the offline map-prior experiment."""
import copy

import numpy as np
import pytest
from scipy.stats import truncnorm

from experiments.curve_paths.evaluate import JoinedTracker, normalized_graph
from experiments.map_uncertainty.study import PriorTracker, run_replay, score
from experiments.planar_paths.evaluate import encode, replay, state_bytes
from routefusion.filter import MB, N, PXY, PlanarFilter
from routefusion.tiles import Edge, TileStore


def fixture():
    x = np.zeros(N)
    x[PXY] = [100., 4.]
    covariance = np.eye(N)
    covariance[PXY, PXY] *= 9.
    covariance[MB, MB] *= 9.
    nav = PlanarFilter(x, covariance)
    source = TileStore()
    source.add(Edge('road', [[0., 0.], [1024., 0.]], half_width=2., group='main'))
    source.cover([-256., -256.], [1280., 256.])
    return nav, source


@pytest.mark.parametrize('sigma', [0., -1., np.nan, np.inf, -np.inf])
def test_invalid_prior_rejected_before_navigation_or_map_mutation(sigma):
    nav, source = fixture()
    before = state_bytes(nav)
    graph = {key: edge.to_dict() for key, edge in source.edges.items()}
    loaded = source.loaded.copy()
    ownership = copy.deepcopy(source.tile_edges)
    with pytest.raises(ValueError, match='finite and positive'):
        PriorTracker(nav, source, map_sigma_m=sigma)
    assert state_bytes(nav) == before
    assert {key: edge.to_dict() for key, edge in source.edges.items()} == graph
    assert source.loaded == loaded and source.tile_edges == ownership


@pytest.mark.parametrize('sigma', [6., 12.])
def test_prior_changes_only_fresh_branch_map_variance(sigma):
    nav, source = fixture()
    before = state_bytes(nav)
    tracker = PriorTracker(nav, source, map_sigma_m=sigma)
    ordinary = JoinedTracker(nav.clone(), source)._seed()
    seeded = tracker._seed()
    assert len(ordinary) == len(seeded) == 1
    reference, branch = ordinary[0], seeded[0]
    expected_covariance = reference.nav.P.copy()
    expected_covariance[10:12, 10:12] = np.diag([sigma**2, sigma**2])
    np.testing.assert_array_equal(branch.nav.x, reference.nav.x)
    np.testing.assert_array_equal(branch.nav.P, expected_covariance)
    assert state_bytes(nav) == before
    assert branch.edge_id == reference.edge_id
    assert branch.used_cells == reference.used_cells == ()
    assert branch.history == reference.history
    np.linalg.cholesky(branch.nav.P)

    # Requesting another seed cannot refresh an existing conditioned branch.
    tracker._map_update(branch)
    tracker.branches = [branch]
    conditioned = state_bytes(branch.nav)
    cells = branch.used_cells
    tracker._seed()
    assert tracker.branches == [branch]
    assert state_bytes(branch.nav) == conditioned and branch.used_cells == cells
    assert state_bytes(nav) == before


@pytest.mark.parametrize('sigma', [3., 6., 12.])
def test_map_factor_matches_independent_truncated_normal_and_does_not_repeat(sigma):
    nav, source = fixture()
    tracker = PriorTracker(nav, source, map_sigma_m=sigma)
    branch = tracker._seed()[0]
    initial_x, initial_p = branch.nav.x.copy(), branch.nav.P.copy()
    # The road is horizontal, the vehicle is stationary, and both endpoints
    # are remote. Only the cross-road interval has finite numerical influence.
    h = np.zeros(N)
    h[1], h[11] = 1., -1.
    variance = float(h @ initial_p @ h + .75**2)
    mean = float(h @ initial_x)
    std = np.sqrt(variance)
    conditional_mean, conditional_variance = truncnorm.stats(
        (-2. - mean) / std, (2. - mean) / std,
        loc=mean, scale=std, moments='mv')
    cross_covariance = initial_p @ h
    expected_x = initial_x + cross_covariance * (conditional_mean - mean) / variance
    expected_p = initial_p + np.outer(cross_covariance, cross_covariance) * (
        conditional_variance - variance) / variance**2
    assert np.isfinite(tracker._map_update(branch))
    np.testing.assert_allclose(branch.nav.x, expected_x, rtol=0., atol=2e-13)
    np.testing.assert_allclose(branch.nav.P, expected_p, rtol=0., atol=2e-12)
    assert branch.nav.P[1, 11] > 0.  # Physical/map error covariance is retained.
    np.testing.assert_array_equal(branch.nav.P, branch.nav.P.T)
    np.linalg.cholesky(branch.nav.P)
    assert branch.nav.P[11, 11] < sigma**2
    assert len(branch.used_cells) == 1
    after, used = state_bytes(branch.nav), branch.used_cells
    assert tracker._map_update(branch) == 0.
    assert state_bytes(branch.nav) == after and branch.used_cells == used


@pytest.mark.parametrize('changed', ['mean', 'cross_covariance'])
def test_non_independent_initial_map_state_is_not_silently_replaced(changed):
    nav, source = fixture()
    if changed == 'mean':
        nav.x[11] = 1.
    else:
        nav.P[1, 11] = nav.P[11, 1] = .5
    before = state_bytes(nav)
    tracker = PriorTracker(nav, source, map_sigma_m=6.)
    with pytest.raises(ValueError, match='unused independent map prior'):
        tracker._seed()
    assert state_bytes(nav) == before and tracker.branches == []


@pytest.mark.parametrize('name', ['map_offset', 'turn_outage'])
def test_three_metre_prior_exactly_reproduces_inherited_joined_tracker(name):
    original = replay(name, 100, JoinedTracker, graph=normalized_graph)
    controlled = run_replay(name, 100, 3., original)
    assert controlled.initial_raw == original.initial_raw
    assert controlled.raw_states == original.raw_states
    assert controlled.result['epochs'] == original.result['epochs']
    assert controlled.result['outputs_sha256'] == original.result['outputs_sha256']
    assert controlled.result['canonical_graph_sha256'] == original.result['canonical_graph_sha256']
    assert controlled.result['raw_bit_checks'] == 720


@pytest.fixture(scope='module', params=[False, True], ids=['continuous', 'outage'])
def matched_runs(request):
    outage = request.param
    clean = run_replay('control', 300, 3., offsets=(0., 0.), outage=outage)
    map_positive = run_replay('control', 300, 3., clean, offsets=(6., 0.), outage=outage)
    map_negative = run_replay('control', 300, 12., clean, offsets=(-6., 0.), outage=outage)
    gnss = run_replay('control', 300, 6., offsets=(0., 6.), outage=outage)
    both = run_replay('control', 300, 12., gnss, offsets=(6., 6.), outage=outage)
    return outage, clean, map_positive, map_negative, gnss, both


def test_offsets_preserve_initial_imu_velocity_covariance_time_and_map_coverage(matched_runs):
    outage, clean, map_positive, map_negative, gnss, both = matched_runs
    for owner in (map_positive, map_negative, gnss, both):
        assert owner.initial_raw == clean.initial_raw
        assert owner.result['motion_sha256'] == clean.result['motion_sha256']
        assert owner.graph['loaded'] == clean.graph['loaded']
        assert owner.result['truth'] == clean.result['truth']
        assert owner.predict_count == 600 and owner.epoch_count == 120
    for owner in (map_positive, map_negative):
        assert owner.raw_states == clean.raw_states
        np.testing.assert_array_equal(owner.pvt_positions, clean.pvt_positions)
    assert both.raw_states == gnss.raw_states
    np.testing.assert_array_equal(both.pvt_positions, gnss.pvt_positions)
    # The source adds bias before noise, so changing a constant can alter the
    # last floating-point bit; validate the declared physical increment.
    increment = np.asarray(gnss.pvt_positions) - np.asarray(clean.pvt_positions)
    np.testing.assert_allclose(increment, np.tile([0., 6.], (len(increment), 1)),
                               rtol=0., atol=2e-14)
    assert len(clean.pvt_positions) == (89 if outage else 120)
    for row in clean.result['truth']:
        assert row['gnss_available'] == (not outage or not 45 <= row['t'] <= 75)
    for owner, north in ((map_positive, 6.), (map_negative, -6.), (gnss, 0.), (both, 6.)):
        for observed, reference in zip(owner.graph['source_edges'], clean.graph['source_edges']):
            observed, reference = copy.deepcopy(observed), copy.deepcopy(reference)
            points, reference_points = np.array(observed.pop('points')), np.array(reference.pop('points'))
            assert observed == reference
            np.testing.assert_array_equal(points - reference_points,
                                          np.tile([0., north], (len(points), 1)))


def test_scoring_translated_truth_preserves_outputs_and_covariance(matched_runs):
    _, owner, *_ = matched_runs
    before = encode(owner.result)
    ordinary = score(owner.result)
    translated = score(owner.result, north_truth_shift=6.)
    assert encode(owner.result) == before
    assert translated['all']['signed_north_error_m'] == pytest.approx(
        ordinary['all']['signed_north_error_m'] - 6., abs=1e-13)
    for window in ('all', 'before_45s', '45_to_75s', 'after_75s'):
        for invariant in ('epochs', 'latched', 'ambiguous', 'correction_rms_m', 'mean_horizontal_sigma_m'):
            assert translated[window][invariant] == ordinary[window][invariant]
    assert translated['all']['rmse_m'] != ordinary['all']['rmse_m']
    # Independently compute quadratic errors via Cholesky whitening rather
    # than copying the study's batched inverse-covariance contraction.
    squared_errors, quadratic = [], []
    for epoch, truth in zip(owner.result['epochs'], owner.result['truth']):
        error = np.array(epoch['position']) - [truth['true_e'], truth['true_n'] + 6.]
        covariance = np.array(epoch['covariance'])
        np.testing.assert_array_equal(covariance, covariance.T)
        whitened = np.linalg.solve(np.linalg.cholesky(covariance), error)
        squared_errors.append(error @ error)
        quadratic.append(whitened @ whitened)
    assert translated['all']['rmse_m'] == pytest.approx(np.sqrt(np.mean(squared_errors)))
    assert translated['all']['mean_nees_2d'] == pytest.approx(np.mean(quadratic))
    assert translated['all']['coverage95'] == np.mean(np.asarray(quadratic) <= 5.991464547)
