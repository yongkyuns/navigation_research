"""Observation-level translation ambiguity in the existing planar model.

This is a local measurement witness, not a full nonlinear observability proof.
Initial priors and the receiver-bias temporal model supply additional assumptions.
"""
from __future__ import annotations

import numpy as np

from routefusion.filter import GB, MB, PXY
from routefusion.simulate import Case, initial_filter
from routefusion.tiles import Edge


def translated_state(x, shift):
    """Keep p+g and p-m fixed while changing the physical position."""
    result = x.copy()
    result[PXY] += shift
    result[GB] -= shift
    result[MB] += shift
    return result


def measurement_jacobian(normals):
    """GNSS position and local road cross-track rows in [p, g, m] order.

    Finite-edge extent, heading, process dynamics and priors are excluded from
    this rank count. Along-edge extent also preserves the common translation.
    """
    normals = np.asarray(normals, dtype=float).reshape(-1, 2)
    eye = np.eye(2)
    return np.vstack((np.hstack((eye, eye, np.zeros((2, 2)))),
                      np.hstack((normals, np.zeros_like(normals), -normals))))


def proof_summary():
    """Return a reproducible, JSON-serializable witness using current code."""
    nav = initial_filter(Case('map_offset'), np.random.default_rng(0))
    nav.x[PXY] = [40., 3.]
    nav.x[GB] = [2., -1.]
    nav.x[MB] = [1., -.5]
    shift = np.array([4., -6.])
    alternative = nav.clone()
    alternative.x = translated_state(nav.x, shift)
    edges = [Edge('east', [[0., 0.], [100., 0.]]),
             Edge('north', [[0., 0.], [0., 100.]])]
    original = [edge.project(nav.x[PXY] - nav.x[MB]) for edge in edges]
    translated = [edge.project(alternative.x[PXY] - alternative.x[MB]) for edge in edges]
    basis = np.vstack((np.eye(2), -np.eye(2), np.eye(2)))
    ranks = {}
    for name, projections in [('straight', original[:1]), ('orthogonal_normals', original)]:
        h = measurement_jacobian([p.normal for p in projections])
        rank = int(np.linalg.matrix_rank(h))
        ranks[name] = dict(rows=len(h), rank=rank, nullity=6-rank,
            translation_null_residual_max=float(np.max(np.abs(h @ basis))))

    displacement = alternative.x - nav.x
    prior_penalty = float(displacement @ np.linalg.solve(nav.P, displacement))
    before = alternative.x[PXY] + alternative.x[GB] - nav.x[PXY] - nav.x[GB]
    tau = nav.config.gnss_bias_tau_s
    nav.predict(np.zeros(2), 0., 1.)
    alternative.predict(np.zeros(2), 0., 1.)
    after = alternative.x[PXY] + alternative.x[GB] - nav.x[PXY] - nav.x[GB]
    expected = (1.-np.exp(-1./tau))*shift
    return dict(
        scope='Local GNSS-position/road-cross-track measurement witness; not full-filter observability',
        state_order=['p_e', 'p_n', 'g_e', 'g_n', 'm_e', 'm_n'],
        shift_m=shift.tolist(), translation_basis=basis.tolist(), ranks=ranks,
        same_epoch_gnss_prediction_difference_m=before.tolist(),
        road_projection_difference_max_m=max(max(abs(a.cross-b.cross), abs(a.s-b.s),
            float(np.max(np.abs(a.point-b.point)))) for a, b in zip(original, translated)),
        bias_time_constant_s=tau,
        after_one_second_gnss_prediction_difference_m=after.tolist(),
        expected_mean_reversion_difference_m=expected.tolist(),
        initial_prior_translation_mahalanobis_squared=prior_penalty,
        conclusion='The measurements alone do not assign a common translation to vehicle, receiver bias, or map error. '
                   'Finite initial priors and Gauss-Markov bias mean reversion break full temporal invariance; '
                   'that preference comes from model assumptions, not an independent absolute observation.')
