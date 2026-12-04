"""Independent checks against the actual planar projection and update code."""
import json

import numpy as np
import pytest

from experiments.map_uncertainty.observability import (
    measurement_jacobian, proof_summary, translated_state,
)
from routefusion.filter import GB, MB, N, PXY, VXY, PlanarFilter, PVT
from routefusion.tiles import Edge, TileStore
from routefusion.tracker import Branch, RouteTracker


def fixture():
    x = np.zeros(N)
    x[PXY], x[VXY], x[GB], x[MB] = [40., 3.], [8., 0.], [2., -1.], [1., -.5]
    return PlanarFilter(x, np.eye(N))


@pytest.mark.parametrize('normal_rows,rank', [([[0., 1.]], 3), ([[0., 1.], [-1., 0.]], 4)])
def test_measurement_rank_retains_two_common_translation_directions(normal_rows, rank):
    h = measurement_jacobian(normal_rows)
    basis = np.vstack((np.eye(2), -np.eye(2), np.eye(2)))
    assert np.linalg.matrix_rank(h) == rank
    np.testing.assert_array_equal(h @ basis, np.zeros((len(h), 2)))


@pytest.mark.parametrize('points', [[[0., 0.], [100., 0.]], [[0., 0.], [0., 100.]]])
def test_cross_track_jacobian_matches_actual_projection(points):
    edge = Edge('road', points)
    nav = fixture()
    state = np.r_[nav.x[PXY], nav.x[GB], nav.x[MB]]
    projection = edge.project(state[:2]-state[4:])
    h = measurement_jacobian([projection.normal])

    def measurements(z):
        return np.r_[z[:2]+z[2:4], edge.project(z[:2]-z[4:]).cross]

    eps = 1e-4
    finite_difference = np.column_stack([
        (measurements(state+np.eye(6)[i]*eps)-measurements(state-np.eye(6)[i]*eps))/(2*eps)
        for i in range(6)])
    np.testing.assert_allclose(h, finite_difference, rtol=0, atol=1e-9)


def test_actual_gnss_update_preserves_observation_translation():
    nav = fixture()
    shifted = nav.clone()
    shift = np.array([4., -6.])
    shifted.x = translated_state(nav.x, shift)
    pvt = PVT(1, 1., np.array([42.5, 2.25]), np.array([8.1, .1]), np.eye(4))
    original_score, translated_score = nav.update_pvt(pvt), shifted.update_pvt(pvt)
    assert original_score == translated_score
    np.testing.assert_allclose(shifted.x, translated_state(nav.x, shift), rtol=0, atol=1e-14)
    # Mixture moment matching subtracts translated component means; roundoff
    # need not be bit-identical despite the same mathematical covariance.
    np.testing.assert_allclose(nav.P, shifted.P, rtol=0, atol=1e-14)


def test_actual_road_factor_preserves_translation_and_cell_ownership():
    nav = fixture()
    shifted = nav.clone()
    shift = np.array([4., -6.])
    shifted.x = translated_state(nav.x, shift)
    store = TileStore()
    store.add(Edge('road', [[0., 0.], [100., 0.]]))
    tracker = RouteTracker(nav.clone(), store)
    a, b = Branch('road', nav, 0.), Branch('road', shifted, 0.)
    original_score, translated_score = tracker._map_update(a), tracker._map_update(b)
    assert np.isfinite(original_score) and original_score == translated_score
    assert a.used_cells == b.used_cells and len(a.used_cells) == 1
    np.testing.assert_allclose(b.nav.x, translated_state(a.nav.x, shift), rtol=0, atol=1e-14)
    np.testing.assert_array_equal(a.nav.P, b.nav.P)


def test_mean_reversion_and_initial_prior_break_full_filter_invariance():
    summary = proof_summary()
    json.dumps(summary, allow_nan=False)
    np.testing.assert_array_equal(summary['same_epoch_gnss_prediction_difference_m'], [0., 0.])
    assert summary['road_projection_difference_max_m'] == 0
    expected = summary['expected_mean_reversion_difference_m']
    assert np.linalg.norm(expected) > 0
    np.testing.assert_allclose(summary['after_one_second_gnss_prediction_difference_m'], expected,
                               rtol=0, atol=1e-14)
    # Actual initialization: sigma_p=3m, sigma_g=15m, sigma_m=3m.
    expected_penalty = (4.**2 + 6.**2) * (1./3.**2 + 1./15.**2 + 1./3.**2)
    assert summary['initial_prior_translation_mahalanobis_squared'] == pytest.approx(expected_penalty)
    assert summary['ranks']['straight']['nullity'] == 3
    assert summary['ranks']['orthogonal_normals']['nullity'] == 2
