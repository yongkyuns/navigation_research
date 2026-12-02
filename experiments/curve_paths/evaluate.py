"""Three-arm replay of exact degree-2 curve continuation, with PR17 controls.

The original simulator and tracker remain untouched. A separate fixture changes
only the curve endpoint's floating-point roundoff, then opt-in path compilation
joins that curve to its sole northbound continuation. Truth is used only to score
completed replays. This is a planar synthetic experiment, not a timing benchmark.
"""
from __future__ import annotations

import argparse
import gzip
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import tarfile

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT), str(ROOT / 'routefusion_prototype')]
from experiments.planar_paths.evaluate import (
    ORIGINAL_GRAPH, coverage, digest, encode, file_hash, replay, save_gzip,
)
from experiments.planar_paths.adapter import PlanarPathTracker
from routefusion import simulate
from routefusion.tiles import Edge, TileStore

CORE_COMMIT = '17d7eded1f13cd0a943a009f6cc164321a3afaf7'
PR17_COMMIT = '6147774e43c8fd799b07b94454e1434e4e726d21'
REFERENCE = ROOT / 'experiments/planar_paths/evidence/executed-data.tar.gz'
ARMS = ('original', 'normalized', 'joined')
CURVE_VERTICES = (1, 5, 10, 15, 20)
NORTH_CUTS = (60, 256, 512)


class JoinedTracker(PlanarPathTracker):
    def __init__(self, nav, source, *args, **kwargs):
        super().__init__(nav, source, *args, join_curves=True, **kwargs)


def rebuild(original, edges):
    result = TileStore(original.tile_size, original.version, original.origin_wgs84)
    for edge in edges:
        result.add(edge)
    result.loaded = original.loaded.copy()
    assert len(result.loaded) == 56 and result.loaded == original.loaded
    assert coverage(result) == coverage(original), 'Source tile/group support changed'
    return result


def normalized_graph(case):
    original = ORIGINAL_GRAPH(case)
    edges = []
    for edge in original.edges.values():
        points = edge.points.copy()
        if case.name == 'turn_outage' and edge.id == 'main_curve':
            endpoint = original.edges['main_north'].points[0]
            assert points[-1, 0] == endpoint[0]
            assert abs(points[-1, 1] - endpoint[1]) <= 1e-10
            points[-1, 1] = endpoint[1]
        edges.append(Edge(edge.id, points, edge.successors, edge.half_width, edge.layer, edge.group))
    return rebuild(original, edges)


def representation(case, vertices=(), north=(), label='unsplit'):
    """Partition an exact copied vertex sequence; never resample the curve."""
    assert case.name == 'turn_outage'
    original = normalized_graph(case)
    curve, tail = (original.edges[k] for k in ('main_curve', 'main_north'))
    assert curve.successors == (tail.id,) and not tail.successors
    assert np.array_equal(curve.points[-1], tail.points[0])
    assert (curve.group, curve.half_width, curve.layer) == (tail.group, tail.half_width, tail.layer)
    assert [e.id for e in original.edges.values() if tail.id in e.successors] == [curve.id]
    extra = np.array([[330.0, float(y)] for y in sorted(north)]).reshape(-1, 2)
    points = np.vstack((curve.points, extra, tail.points[-1:]))
    cuts = [0] + sorted(set(vertices) | set(range(len(curve.points), len(points)-1))) + [len(points)-1]
    ids = [f'{label}_piece_{i}' for i in range(len(cuts)-1)]
    edges = []
    for edge in original.edges.values():
        if edge.id in (curve.id, tail.id):
            continue
        successors = tuple(ids[0] if s == curve.id else s for s in edge.successors)
        assert tail.id not in successors
        edges.append(Edge(edge.id, edge.points.copy(), successors, edge.half_width, edge.layer, edge.group))
    for i, (a, b) in enumerate(zip(cuts, cuts[1:])):
        edges.append(Edge(ids[i], points[a:b+1].copy(), (ids[i+1],) if i+1 < len(ids) else (),
                          curve.half_width, curve.layer, curve.group))
    return rebuild(original, edges)


def source_graph_hash(result):
    graph = result['graph']
    return digest({key:graph[key] for key in ('source_edges', 'loaded', 'coverage_sha256')})


def semantic_epochs(result):
    """Remove geometry-digest IDs while retaining source paths and cell indexes."""
    mapping = result['graph']['source_mapping']
    epochs = json.loads(encode(result['epochs']))
    for epoch in epochs:
        if epoch['route_edge'] is not None:
            epoch['route_edge'] = mapping[epoch['route_edge']]
        for branch in epoch['branches']:
            branch['path'] = mapping[branch['path']]
            branch['history'] = [mapping[p] for p in branch['history']]
            branch['used_cells'] = [[version, mapping[owner], index]
                                    for version, owner, index in branch['used_cells']]
    return epochs


def normalization_comparison(original, normalized):
    a, b = original['epochs'], normalized['epochs']
    keys = ('t', 'status', 'position', 'covariance', 'route_group', 'top_weight', 'second_weight',
            'route_weights', 'fallback_position', 'fallback_covariance', 'mixture_position',
            'mixture_covariance', 'pruned_mass', 'branch_count')
    moments = lambda rows: [{k:e[k] for k in keys} for e in rows]
    published = lambda rows: [{k:e[k] for k in ('t', 'status', 'position', 'covariance', 'route_group')} for e in rows]
    return dict(exact_published_moments_and_status=digest(published(a)) == digest(published(b)),
        exact_numeric_moments_and_status=digest(moments(a)) == digest(moments(b)),
        exact_semantic_outputs_branches_cells=digest(semantic_epochs(original)) == digest(semantic_epochs(normalized)),
        max_output_position_change_m=max(float(np.linalg.norm(np.array(x['position'])-y['position'])) for x, y in zip(a, b)),
        max_output_covariance_element_change=max(float(np.max(np.abs(np.array(x['covariance'])-y['covariance']))) for x, y in zip(a, b)),
        max_mixture_position_change_m=max((float(np.linalg.norm(np.array(x['mixture_position'])-y['mixture_position']))
            for x, y in zip(a, b) if x['mixture_position'] is not None and y['mixture_position'] is not None), default=0.0),
        max_pruned_mass_change=max(abs(x['pruned_mass']-y['pruned_mass']) for x, y in zip(a, b)))


def diagnostics(result):
    counts = dict(correct_latch=0, wrong_latch=0, offroad_latch=0,
                  weight_ambiguity=0, pure_pruning=0, eligible_dwell=0, unavailable=0)
    focused = []
    mapping = result['graph']['source_mapping']
    for epoch, truth in zip(result['epochs'], result['truth']):
        weight_ok = epoch['top_weight'] >= .97 and epoch['top_weight']/max(epoch['second_weight'], 1e-12) >= 30
        if epoch['status'] == 'LATCHED':
            key = 'offroad_latch' if truth['true_group'] is None else (
                'correct_latch' if epoch['route_group'] == truth['true_group'] else 'wrong_latch')
        elif epoch['status'] != 'AMBIGUOUS':
            key = 'unavailable'
        else:
            key = 'weight_ambiguity' if not weight_ok else 'pure_pruning' if epoch['pruned_mass'] >= .05 else 'eligible_dwell'
        counts[key] += 1
        if 30 <= epoch['t'] <= 52:
            focused.append(dict(t=epoch['t'], status=epoch['status'], reason=key, top_weight=epoch['top_weight'],
                second_weight=epoch['second_weight'], pruned_mass=epoch['pruned_mass'],
                route_weights=epoch['route_weights'], branch_count=epoch['branch_count'],
                branch_sources=[mapping[b['path']] for b in epoch['branches']],
                error_m=float(np.linalg.norm(np.array(epoch['position'])-[truth['true_e'], truth['true_n']]))))
    windows = {}
    for label, lo, hi in (('fork', 36, 42), ('late_handoff', 44, 47)):
        selected = [e for e in focused if lo <= e['t'] <= hi]
        windows[label] = dict(start=lo, end=hi, latched=sum(e['status']=='LATCHED' for e in selected),
            pure_pruning=sum(e['reason']=='pure_pruning' for e in selected),
            eligible_dwell=sum(e['reason']=='eligible_dwell' for e in selected),
            rmse_m=float(np.sqrt(np.mean([e['error_m']**2 for e in selected]))))
    return dict(counts=counts, windows=windows, epochs_30_to_52=focused)


def check_owner(owner, baseline):
    result, expected = owner.result, baseline.result
    assert result['graph']['coverage_sha256'] == expected['graph']['coverage_sha256']
    assert result['graph']['loaded'] == expected['graph']['loaded'] and len(result['graph']['loaded']) == 56
    source_ids = {edge['id'] for edge in result['graph']['source_edges']}
    members = [source for sources in result['graph']['source_mapping'].values() for source in sources]
    assert len(members) == len(source_ids) and set(members) == source_ids
    for path in owner.tiles.edges:
        owner.tiles.require_path(path)


def provenance():
    core = [ROOT/'routefusion_prototype/routefusion'/f'{name}.py' for name in ('simulate', 'tracker', 'tiles', 'filter')]
    helper = ROOT/'experiments/planar_paths/evaluate.py'
    for path, commit in [(p, CORE_COMMIT) for p in core] + [(helper, PR17_COMMIT), (REFERENCE, PR17_COMMIT)]:
        original = subprocess.check_output(['git', 'show', f'{commit}:{path.relative_to(ROOT)}'], cwd=ROOT)
        assert path.read_bytes() == original, f'Preserved reference changed: {path}'
    paths = core + [helper, ROOT/'experiments/planar_paths/adapter.py', Path(__file__)]
    hashes = {str(p.relative_to(ROOT)):file_hash(p) for p in paths}
    old_adapter = subprocess.check_output(['git', 'show', f'{PR17_COMMIT}:experiments/planar_paths/adapter.py'], cwd=ROOT)
    return paths, hashes, dict(core_commit=CORE_COMMIT, pr17_commit=PR17_COMMIT,
        pr17_adapter_sha256=hashlib.sha256(old_adapter).hexdigest(),
        retained_evidence=str(REFERENCE.relative_to(ROOT)), retained_evidence_sha256=file_hash(REFERENCE),
        python=sys.version, numpy=np.__version__)


def run(output, seeds, start_seed):
    if output.exists():
        raise FileExistsError('Choose a new output directory; prior evidence is retained')
    paths, hashes, reference = provenance()
    output.mkdir(parents=True)
    cases, invariance, failures = [], [], []
    held_original = held_joined = None
    with tarfile.open(REFERENCE, 'r:gz') as archive:
        for name in simulate.SCENARIOS:
            for seed in range(start_seed, start_seed+seeds):
                case_id = f'{name}_seed{seed}'
                original = replay(name, seed, PlanarPathTracker)
                previous = json.loads(gzip.decompress(archive.extractfile(f'cases/{case_id}.json.gz').read()))['adapted']
                retained = {key:original.result[key] == previous[key] for key in (
                    'outputs_sha256', 'canonical_graph_sha256', 'input_sha256', 'truth_sha256',
                    'initial_raw_sha256', 'raw_event_sha256', 'raw_trace_sha256')}
                normalized = replay(name, seed, PlanarPathTracker, original, normalized_graph)
                joined = replay(name, seed, JoinedTracker, original, normalized_graph)
                owners = dict(original=original, normalized=normalized, joined=joined)
                results = {arm:owner.result for arm, owner in owners.items()}
                for owner in owners.values():
                    check_owner(owner, original)
                checks = dict(default_matches_retained_pr17=all(retained.values()),
                    transformed_source_geometry_identical=source_graph_hash(normalized.result) == source_graph_hash(joined.result),
                    no_false_or_offroad_latch_increase=all(results[arm]['metrics'][key] <= original.result['metrics'][key]
                        for arm in ('normalized', 'joined') for key in ('false_latch_count', 'offmap_latch_count')))
                if name != 'turn_outage':
                    checks['other_scenario_full_output_unchanged'] = all(
                        results[arm]['outputs_sha256'] == original.result['outputs_sha256'] for arm in ('normalized', 'joined'))
                else:
                    checks['fork_abstentions_preserved'] = all(b['status'] != 'LATCHED'
                        for a, b in zip(original.result['epochs'], joined.result['epochs'])
                        if 36 <= a['t'] <= 42 and a['status'] != 'LATCHED')
                diagnostics_by_arm = {arm:diagnostics(results[arm]) for arm in ARMS} if name == 'turn_outage' else None
                comparison = normalization_comparison(original.result, normalized.result)
                row = dict(case_id=case_id, metrics={arm:results[arm]['metrics'] for arm in ARMS}, checks=checks,
                    retained_pr17_checks=retained, normalization=comparison, diagnostics=diagnostics_by_arm,
                    input_sha256=original.result['input_sha256'], truth_sha256=original.result['truth_sha256'],
                    raw_bit_checks=normalized.result['raw_bit_checks']+joined.result['raw_bit_checks'])
                cases.append(row)
                if not all(checks.values()):
                    failures.append(dict(case_id=case_id, checks=checks))
                save_gzip(output/'cases'/f'{case_id}.json.gz', dict(arms=results, comparison=row))
                if name == 'turn_outage' and seed == start_seed:
                    held_original, held_joined = original, joined
            print(f'{name}: {seeds} three-arm replays', flush=True)
    variants = [('unsplit', (), ())] + [(f'curve_vertex_{i}', (i,), ()) for i in CURVE_VERTICES]
    variants += [(f'north_{y}', (), (y,)) for y in NORTH_CUTS] + [('all_splits', CURVE_VERTICES, NORTH_CUTS)]
    representations = dict(normalized_joined=held_joined.result)
    for label, vertices, north in variants:
        alternative = replay('turn_outage', start_seed, JoinedTracker, held_original,
            lambda case, vertices=vertices, north=north, label=label: representation(case, vertices, north, label))
        check_owner(alternative, held_original)
        a, b = alternative.result, held_joined.result
        checks = dict(exact_compiled_geometry_ids=a['canonical_graph_sha256'] == b['canonical_graph_sha256'],
            exact_outputs_covariance_branch_hashes_cells=a['outputs_sha256'] == b['outputs_sha256'])
        row = dict(representation=label, curve_vertices=vertices, north_coordinates=north,
                   checks=checks, raw_bit_checks=a['raw_bit_checks'])
        invariance.append(row)
        if not all(checks.values()):
            failures.append(row)
        representations[label] = a
    save_gzip(output/'invariance'/f'turn_outage_seed{start_seed}.json.gz', representations)
    print('turn_outage: 10 equivalent curve representations checked', flush=True)
    assert hashes == {str(p.relative_to(ROOT)):file_hash(p) for p in paths}, 'Sources changed during evaluation'
    aggregates = {}
    keys = ('output_rmse_m', 'fallback_rmse_m', 'latch_availability', 'false_latch_count',
            'offmap_latch_count', 'max_correction_change_m')
    for name in simulate.SCENARIOS:
        group = [case for case in cases if case['metrics']['original']['scenario'] == name]
        aggregates[name] = {arm:{key:float(np.mean([case['metrics'][arm][key] for case in group]))
            for key in keys} for arm in ARMS}
    turn = [case for case in cases if case['diagnostics'] is not None]
    turn_counts = {arm:{key:sum(case['diagnostics'][arm]['counts'][key] for case in turn)
        for key in turn[0]['diagnostics'][arm]['counts']} for arm in ARMS}
    turn_windows = {arm:{window:{key:sum(case['diagnostics'][arm]['windows'][window][key] for case in turn)
        for key in ('latched', 'pure_pruning', 'eligible_dwell')} for window in ('fork', 'late_handoff')} for arm in ARMS}
    summary = dict(reference=reference, source_sha256=hashes, seeds=list(range(start_seed, start_seed+seeds)),
        paired_cases=len(cases), paired_replays=3*len(cases), paired_raw_bit_checks=sum(c['raw_bit_checks'] for c in cases),
        retained_pr17_passes=sum(c['checks']['default_matches_retained_pr17'] for c in cases),
        normalization_exact_published_cases=sum(c['normalization']['exact_published_moments_and_status'] for c in cases),
        normalization_exact_moment_cases=sum(c['normalization']['exact_numeric_moments_and_status'] for c in cases),
        normalization_exact_semantic_cases=sum(c['normalization']['exact_semantic_outputs_branches_cells'] for c in cases),
        invariance_comparisons=len(invariance), invariance_passes=sum(all(c['checks'].values()) for c in invariance),
        invariance_raw_bit_checks=sum(c['raw_bit_checks'] for c in invariance), aggregates=aggregates,
        turn_counts=turn_counts, turn_windows=turn_windows, failures=failures, passed=not failures,
        fixture=dict(normalization='Only turn_outage main_curve final north coordinate to main_north start; change <=1e-10 m',
            original_endpoint=ORIGINAL_GRAPH(simulate.Case('turn_outage')).edges['main_curve'].points[-1].tolist(),
            normalized_endpoint=normalized_graph(simulate.Case('turn_outage')).edges['main_curve'].points[-1].tolist(),
            loaded_tiles=56, equal_source_tile_group_coverage=True),
        scope='Synthetic planar replay; no native INS/GNSS or external-engine reruns; no timing qualification',
        checks='Full raw x/P bytes after every prediction and map step; identical input/truth/time hashes; retained PR17 full outputs; controlled normalization; no extra false/offroad latches; exact canonical geometry and all output/covariance/branch/cell hashes across resegmentation.')
    for filename, value in (('summary.json', summary), ('per-case-metrics.json', cases), ('invariance-checks.json', invariance)):
        (output/filename).write_bytes(encode(value)+b'\n')
    manifest = {str(p.relative_to(output)):file_hash(p) for p in sorted(output.rglob('*')) if p.is_file()}
    (output/'SHA256SUMS.json').write_bytes(encode(manifest)+b'\n')
    print(json.dumps({key:summary[key] for key in ('paired_cases', 'paired_raw_bit_checks', 'retained_pr17_passes',
        'invariance_comparisons', 'invariance_passes', 'passed')}), flush=True)
    if failures:
        raise SystemExit('Evaluation found regressions; inspect summary.json')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, default=Path('runs/curve-path-invariance'))
    parser.add_argument('--seeds', type=int, default=10)
    parser.add_argument('--start-seed', type=int, default=100)
    args = parser.parse_args()
    if args.seeds < 1 or args.start_seed < 100 or args.start_seed+args.seeds > 110:
        parser.error('Retained PR17 comparisons require a nonempty subset of seeds 100..109')
    run(args.output, args.seeds, args.start_seed)
