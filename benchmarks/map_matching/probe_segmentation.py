"""Controlled straight-road representation probe; no estimator implementation changes.

This is deliberately limited to the complete, static four-edge synthetic maps in
parallel_bias and map_offset. It is not a runtime graph canonicalizer: merging
edges in a partially loaded map can hide a missing-successor boundary.
"""
from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path
import sys
from unittest.mock import patch

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "routefusion_prototype"))
from routefusion import simulate
from routefusion.tiles import Edge, TileStore
from routefusion.tracker import RouteTracker

SCENARIOS = ("parallel_bias", "map_offset")
ORIGINAL_GRAPH = simulate.Case.graph


def tile_groups(store):
    return {key: {store.edges[eid].group for eid in ids}
            for key, ids in store.tile_edges.items()}


def merge_straight_case(source):
    """Remove exactly the two known degree-2 splits, or reject the experiment."""
    expected = {f"{group}_{part}" for group in ("main", "parallel") for part in (0, 1)}
    if set(source.edges) != expected or not set(source.tile_edges) <= source.loaded:
        raise ValueError("Probe requires the complete static four-edge synthetic map")
    result = TileStore(source.tile_size, source.version, source.origin_wgs84)
    for group in ("main", "parallel"):
        first, last = (source.edges[f"{group}_{part}"] for part in (0, 1))
        incoming = [edge.id for edge in source.edges.values() if last.id in edge.successors]
        if (first.successors != (last.id,) or last.successors or incoming != [first.id]
                or first.group != group or last.group != group
                or first.half_width != last.half_width or first.layer != last.layer
                or first.points.shape != (2, 2) or last.points.shape != (2, 2)
                or not np.array_equal(first.points[-1], last.points[0])):
            raise ValueError("Probe cannot cross a junction, semantic change or endpoint gap")
        a, b = first.delta[0], last.delta[0]
        if a @ b <= 0 or a[0] * b[1] - a[1] * b[0] != 0:
            raise ValueError("Probe requires exactly collinear forward road segments")
        result.add(Edge(first.id, np.array([first.points[0], last.points[-1]]),
                        (), first.half_width, first.layer, first.group))
    result.loaded = source.loaded.copy()
    if tile_groups(result) != tile_groups(source):
        raise ValueError("Equivalent representation changed tile road-group coverage")
    return result


def observed_run(name, seed, *, merged=False):
    states, covariances = [], []

    class Observer(RouteTracker):
        def step(self, *args, **kwargs):
            result = super().step(*args, **kwargs)
            states.append(self.base.x.copy())
            covariances.append(self.base.P.copy())
            return result

    def graph(case):
        source = ORIGINAL_GRAPH(case)
        return merge_straight_case(source) if merged else source

    with patch.object(simulate, "RouteTracker", Observer), patch.object(simulate.Case, "graph", graph):
        metrics, records = simulate.run_case(name, seed)
    return metrics, records, np.asarray(states), np.asarray(covariances)


def correction_change(records):
    correction = np.array([[r["output_e"] - r["fallback_e"],
                            r["output_n"] - r["fallback_n"]] for r in records])
    return float(np.max(np.linalg.norm(np.diff(correction, axis=0), axis=1)))


def compare_pair(name, seed):
    baseline = observed_run(name, seed)
    merged = observed_run(name, seed, merged=True)
    np.testing.assert_array_equal(baseline[2], merged[2])
    np.testing.assert_array_equal(baseline[3], merged[3])
    for a, b in zip(baseline[1], merged[1]):
        assert (a["t"], a["true_e"], a["true_n"], a["raw_gnss_e"], a["raw_gnss_n"]
                ) == (b["t"], b["true_e"], b["true_n"], b["raw_gnss_e"], b["raw_gnss_n"])
    return dict(
        scenario=name, seed=seed,
        baseline_metrics=baseline[0], merged_metrics=merged[0],
        baseline_records=baseline[1], merged_records=merged[1],
        map_free_states_bit_identical=True, map_free_covariances_bit_identical=True,
        map_free_state_sha256=hashlib.sha256(baseline[2].tobytes()).hexdigest(),
        map_free_covariance_sha256=hashlib.sha256(baseline[3].tobytes()).hexdigest(),
        baseline_max_correction_change_m=correction_change(baseline[1]),
        merged_max_correction_change_m=correction_change(merged[1]))


def run(experiment, seeds=10):
    records, geometry, summary = {}, {}, {}
    for name in SCENARIOS:
        source = ORIGINAL_GRAPH(simulate.Case(name))
        merged = merge_straight_case(source)
        geometry[name] = dict(
            original_edges=len(source.edges), merged_edges=len(merged.edges),
            loaded_tiles=len(source.loaded), tile_road_groups_identical=True,
            physical_polyline_union_unchanged=True, width_layer_group_direction_unchanged=True,
            complete_static_map_only=True)
        group = []
        for seed in range(100, 100 + seeds):
            value = compare_pair(name, seed)
            records[f"{name}_seed{seed}"] = value
            group.append(value)
        summary[name] = dict(runs=seeds)
        for arm in ("baseline", "merged"):
            summary[name][arm] = dict(
                mean_per_run_rmse_m=float(np.mean([r[f"{arm}_metrics"]["output_rmse_m"] for r in group])),
                mean_latch_availability=float(np.mean([r[f"{arm}_metrics"]["latch_availability"] for r in group])),
                mean_false_latch_rate=float(np.mean([r[f"{arm}_metrics"]["false_latch_rate"] for r in group])),
                max_correction_change_m=max(r[f"{arm}_max_correction_change_m"] for r in group))
        print(name, json.dumps(summary[name]), flush=True)
    sources = [Path(__file__), ROOT / "routefusion_prototype/routefusion/simulate.py",
               ROOT / "routefusion_prototype/routefusion/tracker.py",
               ROOT / "routefusion_prototype/routefusion/filter.py",
               ROOT / "routefusion_prototype/routefusion/tiles.py"]
    result = dict(
        description="Fresh paired execution of the unchanged planar tracker on physically equivalent road partitions",
        scope="Only complete static parallel_bias and map_offset synthetic maps; no native or production fix",
        limits="Combines finite-edge factors, node heading suppression, cell ownership and branch expansion/pruning; not a pure beam-cap ablation. Dynamic partial tile coverage is not supported by this transformation.",
        source_sha256={str(p.relative_to(ROOT)): hashlib.sha256(p.read_bytes()).hexdigest() for p in sources},
        seeds=list(range(100, 100 + seeds)), geometry=geometry, summary=summary, records=records)
    experiment.mkdir(parents=True, exist_ok=True)
    (experiment / "segmentation_probe.json").write_text(json.dumps(result, separators=(",", ":"), allow_nan=False) + "\n")
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--experiment", type=Path, required=True)
    parser.add_argument("--seeds", type=int, default=10)
    args = parser.parse_args()
    if args.seeds < 1:
        parser.error("--seeds must be positive")
    run(args.experiment, args.seeds)
