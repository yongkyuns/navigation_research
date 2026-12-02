"""Paired planar replay and exact invariance under harmless straight-road splits.

The preserved simulator supplies all inputs. Observers compare the complete
map-free state and covariance after every prediction and map epoch; map-aided
outputs remain separate. Evaluation truth is used only after a replay finishes.
"""
from __future__ import annotations

import argparse
from contextlib import nullcontext
import gzip
import hashlib
import json
from pathlib import Path
import subprocess
import sys
from unittest.mock import patch

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT), str(ROOT / 'routefusion_prototype')]
from routefusion import simulate
from routefusion.tiles import Edge, TileStore
from routefusion.tracker import RouteTracker
from experiments.planar_paths.adapter import PlanarPathTracker

ORIGINAL_GRAPH = simulate.Case.graph
BASE_COMMIT = '17d7eded1f13cd0a943a009f6cc164321a3afaf7'
SPLITS = [28, 255, 256, 257, 511, 512, 513, 900]


def encode(value):
    return json.dumps(value, sort_keys=True, separators=(',', ':'), allow_nan=False).encode()


def digest(value):
    return hashlib.sha256(encode(value)).hexdigest()


def file_hash(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def state_bytes(nav):
    return nav.x.tobytes(order='C') + nav.P.tobytes(order='C')


def coverage(store):
    return [[list(key), sorted({store.edges[e].group for e in store.tile_edges.get(key, ())})]
            for key in sorted(store.loaded)]


def representation(case, splits, label):
    """Independently replace only the simulator's two named straight chains.

    All curved and fork-connected main-road edges in turn_outage are copied.
    This fixture construction does not call the adapter's canonicalizer.
    """
    original = ORIGINAL_GRAPH(case)
    pairs = [('parallel_0', 'parallel_1')]
    if case.name != 'turn_outage':
        pairs.insert(0, ('main_0', 'main_1'))
    replacements, aliases, removed = [], {}, set()
    for first_id, second_id in pairs:
        first, second = original.edges[first_id], original.edges[second_id]
        assert first.successors == (second_id,)
        assert [e.id for e in original.edges.values() if second_id in e.successors] == [first_id]
        assert len(first.points) == len(second.points) == 2
        assert np.array_equal(first.points[-1], second.points[0])
        assert first.half_width == second.half_width and first.layer == second.layer and first.group == second.group
        assert np.all(first.points[:, 1] == second.points[0, 1]) and np.all(second.points[:, 1] == first.points[0, 1])
        lo, hi = float(first.points[0, 0]), float(second.points[-1, 0])
        cuts = [lo] + [float(x) for x in splits if lo < x < hi] + [hi]
        ids = [f'{label}_{first.group}_{i}' for i in range(len(cuts)-1)]
        aliases[first_id] = ids[0]
        removed.update((first_id, second_id))
        for i, (a, b) in enumerate(zip(cuts, cuts[1:])):
            successors = (ids[i+1],) if i+1 < len(ids) else second.successors
            replacements.append(Edge(ids[i], [[a, first.points[0, 1]], [b, first.points[0, 1]]],
                                     successors, first.half_width, first.layer, first.group))
    result = TileStore(original.tile_size, original.version, original.origin_wgs84)
    copied = [e for e in original.edges.values() if e.id not in removed]
    for edge in copied + replacements:
        result.add(Edge(edge.id, edge.points.copy(), tuple(aliases.get(s, s) for s in edge.successors),
                        edge.half_width, edge.layer, edge.group))
    result.loaded = original.loaded.copy()
    assert result.loaded == original.loaded and coverage(result) == coverage(original)
    assert len(result.loaded) == 56
    for edge in copied:
        assert result.edges[edge.id].to_dict() == edge.to_dict()
    return result


def epoch_record(tracker, out):
    array = lambda x: None if x is None else x.tolist()
    return dict(t=out.t, status=out.status, position=array(out.position), covariance=array(out.covariance),
        route_group=out.route_group, route_edge=out.route_edge,
        top_weight=out.top_weight, second_weight=out.second_weight,
        route_weights=out.conditional_route_weights,
        fallback_position=array(out.fallback_position), fallback_covariance=array(out.fallback_covariance),
        mixture_position=array(out.mixture_position), mixture_covariance=array(out.mixture_covariance),
        pruned_mass=out.pruned_mass, branch_count=out.branch_count,
        branches=[dict(path=b.edge_id, log_weight=b.log_weight, used_cells=b.used_cells, history=b.history,
                       navigation_sha256=hashlib.sha256(state_bytes(b.nav)).hexdigest()) for b in tracker.branches])


def replay(name, seed, tracker_class, expected=None, graph=None):
    owners = []

    class Observer(tracker_class):
        def __init__(self, nav, source, *args, **kwargs):
            self.observed_source = source
            self.initial_raw = state_bytes(nav)
            if expected is not None:
                assert self.initial_raw == expected.initial_raw, (name, seed, 'initial raw state')
            super().__init__(nav, source, *args, **kwargs)
            self.inputs_hash = hashlib.sha256(self.initial_raw)
            self.raw_states, self.raw_hashes, self.epochs = [], [], []
            self.predict_count = self.epoch_count = 0
            self.graph = dict(source_edges=[source.edges[k].to_dict() for k in sorted(source.edges)],
                loaded=sorted(source.loaded), coverage_sha256=digest(coverage(source)),
                tracking_edges=[self.tiles.edges[k].to_dict() for k in sorted(self.tiles.edges)],
                source_mapping=getattr(self.tiles, 'source_edges', {}))
            owners.append(self)

        def check_raw(self, event):
            index = len(self.raw_states)
            data = state_bytes(self.base)
            if expected is not None:
                assert data == expected.raw_states[index], (name, seed, event, index, 'raw x/P changed')
            self.raw_states.append(data)
            self.raw_hashes.append(hashlib.sha256(data).hexdigest())

        def predict(self, accel_body, gyro_z, dt):
            event = dict(kind='predict', accel=accel_body.tolist(), gyro=gyro_z, dt=dt)
            before = encode(event)
            self.inputs_hash.update(before)
            super().predict(accel_body, gyro_z, dt)
            assert encode(dict(kind='predict', accel=accel_body.tolist(), gyro=gyro_z, dt=dt)) == before
            self.predict_count += 1
            self.check_raw('predict')

        def step(self, t, pvt=None):
            def observation():
                return dict(kind='epoch', t=t, loaded=sorted(self.observed_source.loaded),
                    pvt=None if pvt is None else dict(epoch=pvt.epoch, t=pvt.t,
                        position=pvt.position.tolist(), velocity=pvt.velocity.tolist(), covariance=pvt.covariance.tolist()))
            before = encode(observation())
            self.inputs_hash.update(before)
            out = super().step(t, pvt)
            assert encode(observation()) == before, 'Sensor arrays or source coverage mutated'
            self.epoch_count += 1
            self.check_raw('step')
            self.epochs.append(epoch_record(self, out))
            return out

    with patch.object(simulate, 'RouteTracker', Observer), (patch.object(simulate.Case, 'graph', graph) if graph else nullcontext()):
        metrics, rows = simulate.run_case(name, seed)
    assert len(owners) == 1
    owner = owners[0]
    assert owner.predict_count == 600 and owner.epoch_count == len(rows) == 120
    metrics.pop('runtime_s')
    truth = [{k:r[k] for k in ('t', 'true_e', 'true_n', 'true_group', 'map_available', 'gnss_available')} for r in rows]
    inputs_hash = owner.inputs_hash.hexdigest()
    if expected is not None:
        assert len(owner.raw_states) == len(expected.raw_states)
        assert inputs_hash == expected.result['input_sha256'], (name, seed, 'input stream changed')
        assert digest(truth) == expected.result['truth_sha256'], (name, seed, 'truth/time changed')
    correction = np.array([[r['output_e']-r['fallback_e'], r['output_n']-r['fallback_n']] for r in rows])
    metrics.update(false_latch_count=sum(r['status']=='LATCHED' and r['true_group'] is not None and r['map_available']
                                         and r['route_group'] != r['true_group'] for r in rows),
        offmap_latch_count=sum(r['status']=='LATCHED' and r['true_group'] is None for r in rows),
        max_correction_change_m=float(np.max(np.linalg.norm(np.diff(correction, axis=0), axis=1))))
    owner.result = dict(metrics=metrics, input_sha256=inputs_hash, truth_sha256=digest(truth),
        initial_raw_sha256=hashlib.sha256(owner.initial_raw).hexdigest(),
        raw_event_sha256=owner.raw_hashes, raw_trace_sha256=digest(owner.raw_hashes),
        predictions=owner.predict_count, map_epochs=owner.epoch_count, raw_bit_checks=len(owner.raw_states) if expected else 0,
        outputs_sha256=digest(owner.epochs), canonical_graph_sha256=digest(owner.graph['tracking_edges']),
        graph=owner.graph, truth=truth, epochs=owner.epochs)
    return owner


def save_gzip(path, value):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(gzip.compress(encode(value), mtime=0))


def run(output, seeds, start_seed):
    if output.exists():
        raise FileExistsError('Choose a new output directory; prior evidence is retained')
    output.mkdir(parents=True)
    source_paths = [ROOT/'routefusion_prototype/routefusion'/f'{n}.py' for n in ('simulate', 'tracker', 'tiles', 'filter')]
    for path in source_paths:
        original = subprocess.check_output(['git', 'show', f'{BASE_COMMIT}:{path.relative_to(ROOT)}'], cwd=ROOT)
        assert path.read_bytes() == original, f'Preserved reference changed: {path}'
    source_paths += [Path(__file__), Path(__file__).with_name('adapter.py')]
    hashes = {str(p.relative_to(ROOT)):file_hash(p) for p in source_paths}
    pairs, invariance, regressions = [], [], []
    expected_by_scenario, adapted_by_scenario = {}, {}
    for name in simulate.SCENARIOS:
        for seed in range(start_seed, start_seed+seeds):
            baseline = replay(name, seed, RouteTracker)
            adapted = replay(name, seed, PlanarPathTracker, baseline)
            bm, am = baseline.result['metrics'], adapted.result['metrics']
            case_id = f'{name}_seed{seed}'
            checks = {key:am[key] <= bm[key] for key in ('false_latch_count', 'offmap_latch_count')}
            if not all(checks.values()):
                regressions.append(dict(case_id=case_id, checks=checks))
            pairs.append(dict(case_id=case_id, baseline=bm, adapted=am, checks=checks,
                              input_sha256=adapted.result['input_sha256'], raw_bit_checks=adapted.result['raw_bit_checks']))
            save_gzip(output/'cases'/f'{case_id}.json.gz', dict(baseline=baseline.result, adapted=adapted.result))
            if seed == start_seed:
                expected_by_scenario[name], adapted_by_scenario[name] = baseline, adapted
        print(f'{name}: {seeds} paired replays', flush=True)
    for name in simulate.SCENARIOS:
        baseline = expected_by_scenario[name]
        unsplit = replay(name, start_seed, PlanarPathTracker, baseline,
                         lambda case: representation(case, [], 'unsplit'))
        original = adapted_by_scenario[name]
        original_equal = (unsplit.result['outputs_sha256'] == original.result['outputs_sha256']
                          and unsplit.result['canonical_graph_sha256'] == original.result['canonical_graph_sha256'])
        if not original_equal:
            regressions.append(dict(case_id=name, check='original representation differs from unsplit'))
        representations = {'unsplit':unsplit.result}
        for label, cuts in [(f'split_{x}', [x]) for x in SPLITS] + [('multiple_splits', SPLITS)]:
            alternative = replay(name, start_seed, PlanarPathTracker, baseline,
                                 lambda case, cuts=cuts, label=label: representation(case, cuts, label))
            equal = alternative.result['outputs_sha256'] == unsplit.result['outputs_sha256']
            same_graph = alternative.result['canonical_graph_sha256'] == unsplit.result['canonical_graph_sha256']
            check = dict(scenario=name, seed=start_seed, representation=label, splits=cuts,
                exact_output_covariance_branch_cells=equal, exact_canonical_graph=same_graph,
                original_equals_unsplit=original_equal, raw_bit_checks=alternative.result['raw_bit_checks'])
            invariance.append(check)
            if not (equal and same_graph):
                regressions.append(check)
            representations[label] = alternative.result
        save_gzip(output/'invariance'/f'{name}_seed{start_seed}.json.gz', representations)
        print(f'{name}: 9 equivalent split representations checked', flush=True)
    assert hashes == {str(p.relative_to(ROOT)):file_hash(p) for p in source_paths}, 'Sources changed during evaluation'
    aggregates = {}
    for name in simulate.SCENARIOS:
        group = [p for p in pairs if p['baseline']['scenario'] == name]
        aggregates[name] = {arm:{key:float(np.mean([p[arm][key] for p in group]))
            for key in ('output_rmse_m', 'fallback_rmse_m', 'latch_availability', 'false_latch_count',
                        'offmap_latch_count', 'max_correction_change_m')} for arm in ('baseline', 'adapted')}
    summary = dict(baseline_commit=BASE_COMMIT, source_sha256=hashes, seeds=list(range(start_seed, start_seed+seeds)),
        paired_cases=len(pairs), paired_raw_bit_checks=sum(p['raw_bit_checks'] for p in pairs),
        invariance_comparisons=len(invariance), invariance_passes=sum(c['exact_output_covariance_branch_cells'] and c['exact_canonical_graph'] for c in invariance),
        invariance_raw_bit_checks=sum(c['raw_bit_checks'] for c in invariance)+6*720,
        failures=regressions, passed=not regressions, aggregates=aggregates,
        scope='Synthetic planar research; not native INS/GNSS, surveyed maps, or hardware qualification',
        checks='Full raw x/P byte equality after every IMU prediction and map step; same input/truth/time hashes; no increased false/offmap latch counts per case; exact canonical graph and output/covariance/branch-cell hashes across resegmentation.')
    (output/'summary.json').write_bytes(encode(summary)+b'\n')
    (output/'per-case-metrics.json').write_bytes(encode(pairs)+b'\n')
    (output/'invariance-checks.json').write_bytes(encode(invariance)+b'\n')
    manifest = {str(p.relative_to(output)):file_hash(p) for p in sorted(output.rglob('*')) if p.is_file()}
    (output/'SHA256SUMS.json').write_bytes(encode(manifest)+b'\n')
    print(json.dumps({k:summary[k] for k in ('paired_cases', 'paired_raw_bit_checks', 'invariance_comparisons', 'invariance_passes', 'passed')}), flush=True)
    if regressions:
        raise SystemExit('Evaluation found regressions; inspect summary.json')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, default=Path('runs/planar-path-invariance'))
    parser.add_argument('--seeds', type=int, default=10)
    parser.add_argument('--start-seed', type=int, default=100)
    args = parser.parse_args()
    if args.seeds < 1:
        parser.error('--seeds must be positive')
    run(args.output, args.seeds, args.start_seed)
