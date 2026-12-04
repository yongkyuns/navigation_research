"""Branch-prior sensitivity and matched fixtures; no production estimator change."""
from __future__ import annotations

import hashlib
from unittest.mock import patch

import numpy as np

from experiments.curve_paths.evaluate import JoinedTracker, normalized_graph
from experiments.planar_paths.evaluate import encode, replay, state_bytes
from routefusion import simulate
from routefusion.filter import GB, MB, PXY
from routefusion.tiles import Edge, TileStore

MAP_SIGMAS = (3.0, 6.0, 12.0)
OFFSETS = ((0.0, 0.0), (6.0, 0.0), (-6.0, 0.0), (0.0, 6.0),
           (0.0, -6.0), (6.0, 6.0), (6.0, -6.0))
BLOCK = np.r_[np.arange(2), np.arange(8, 12)]


class PriorTracker(JoinedTracker):
    """Change only a new branch's independent persistent map prior.

    The map-free state is unchanged. Existing branches retain their evolving
    full covariance and map mean; no prior is refreshed at a new road cell.
    Diagnostics are retained by this offline research wrapper only.
    """

    def __init__(self, nav, source, *args, map_sigma_m=3.0, **kwargs):
        if not np.isfinite(map_sigma_m) or map_sigma_m <= 0:
            raise ValueError('Map sigma must be finite and positive')
        self.map_sigma_m = float(map_sigma_m)
        self.allocation = []
        self.motion_hash = hashlib.sha256(state_bytes(nav))
        self.pvt_positions = []
        super().__init__(nav, source, *args, **kwargs)

    def _seed(self):
        branches = super()._seed()
        if self.map_sigma_m == 3.0:
            return branches  # Preserve the historical arm byte for byte.
        other = np.r_[np.arange(10), np.arange(12, 14)]
        for branch in branches:
            nav = branch.nav
            if np.any(nav.x[MB]) or np.any(nav.P[MB, :][:, other]):
                raise ValueError('Seeding requires an unused independent map prior')
            nav.P[MB, MB] = np.eye(2) * self.map_sigma_m**2
        return branches

    def predict(self, accel_body, gyro_z, dt):
        self.motion_hash.update(encode(dict(accel=accel_body.tolist(), gyro=gyro_z, dt=dt)))
        super().predict(accel_body, gyro_z, dt)

    def step(self, t, pvt=None):
        self.motion_hash.update(encode(dict(t=t, pvt=None if pvt is None else
            dict(epoch=pvt.epoch, t=pvt.t, velocity=pvt.velocity.tolist(),
                 covariance=pvt.covariance.tolist()))))
        if pvt is not None:
            self.pvt_positions.append(pvt.position.copy())
        out = super().step(t, pvt)
        branch = (max(self.branches, key=lambda b: b.log_weight) if self.branches else None)
        self.allocation.append(None if branch is None else dict(
            group=self.tiles.edges[branch.edge_id].group, published=out.status == 'LATCHED',
            position=branch.nav.x[PXY].tolist(), gnss_bias=branch.nav.x[GB].tolist(),
            map_error=branch.nav.x[MB].tolist(),
            covariance=branch.nav.P[np.ix_(BLOCK, BLOCK)].tolist()))
        return out


def tracker_type(sigma):
    class ConfiguredTracker(PriorTracker):
        def __init__(self, nav, source, *args, **kwargs):
            super().__init__(nav, source, *args, map_sigma_m=sigma, **kwargs)
    return ConfiguredTracker


def shifted_graph(case, north):
    original = normalized_graph(case)
    # The fixture uses the original straight map_offset case (nominal +6 m).
    delta = np.array([0.0, north - 6.0])
    result = TileStore(original.tile_size, original.version, original.origin_wgs84)
    for edge in original.edges.values():
        result.add(Edge(edge.id, edge.points + delta, edge.successors,
                        edge.half_width, edge.layer, edge.group))
    result.loaded = original.loaded.copy()
    assert len(result.loaded) == 56
    return result


def run_replay(name, seed, sigma, expected=None, *, offsets=None, outage=False):
    if offsets is None:
        owner = replay(name, seed, tracker_type(sigma), expected, normalized_graph)
    else:
        map_n, gnss_n = offsets
        with patch.object(simulate.Case, 'gnss_bias', lambda self, t: np.array([0.0, gnss_n])), \
             patch.object(simulate.Case, 'gnss_available', lambda self, t: not(outage and 45 <= t <= 75)):
            owner = replay('map_offset', seed, tracker_type(sigma), expected,
                           lambda case: shifted_graph(case, map_n))
    owner.result['allocation'] = owner.allocation
    owner.result['motion_sha256'] = owner.motion_hash.hexdigest()
    owner.result['map_sigma_m'] = sigma
    return owner


def score(result, north_truth_shift=0.0):
    epochs, truth = result['epochs'], result['truth']
    actual = np.array([[t['true_e'], t['true_n'] + north_truth_shift] for t in truth])
    position = np.array([e['position'] for e in epochs])
    raw = np.array([e['fallback_position'] for e in epochs])
    error, raw_error = position - actual, raw - actual
    cov = np.array([e['covariance'] for e in epochs])
    nees = np.einsum('ni,ni->n', error, np.linalg.solve(cov, error[..., None])[..., 0])
    t = np.array([e['t'] for e in epochs])
    windows = {'all': np.ones(len(t), dtype=bool), 'before_45s': t < 45,
               '45_to_75s': (t >= 45) & (t <= 75), 'after_75s': t > 75}
    values = {}
    for name, mask in windows.items():
        rows = [e for e, include in zip(epochs, mask) if include]
        values[name] = dict(epochs=int(mask.sum()),
            rmse_m=float(np.sqrt(np.mean(np.sum(error[mask]**2, axis=1)))),
            raw_rmse_m=float(np.sqrt(np.mean(np.sum(raw_error[mask]**2, axis=1)))),
            signed_north_error_m=float(np.mean(error[mask, 1])),
            correction_rms_m=float(np.sqrt(np.mean(np.sum((position[mask]-raw[mask])**2, axis=1)))),
            mean_horizontal_sigma_m=float(np.mean(np.sqrt(np.trace(cov[mask], axis1=1, axis2=2)))),
            mean_nees_2d=float(np.mean(nees[mask])), coverage95=float(np.mean(nees[mask] <= 5.991464547)),
            latched=sum(e['status'] == 'LATCHED' for e in rows),
            ambiguous=sum(e['status'] == 'AMBIGUOUS' for e in rows))
    for key in ('false_latch_count', 'offmap_latch_count', 'max_correction_change_m'):
        values['all'][key] = result['metrics'][key]
    values['final_conditional_allocation'] = result['allocation'][-1]
    return values
