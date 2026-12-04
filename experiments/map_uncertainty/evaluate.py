"""Execute the fixed map-prior sensitivity plan into a new evidence directory."""
from __future__ import annotations

import argparse
import gzip
import json
from pathlib import Path
import platform
import subprocess
import sys
import tarfile

import numpy as np
import scipy

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT), str(ROOT / 'routefusion_prototype')]
from experiments.map_uncertainty.observability import proof_summary
from experiments.map_uncertainty.study import MAP_SIGMAS, OFFSETS, run_replay, score
from experiments.planar_paths.evaluate import digest, encode, file_hash, save_gzip
from routefusion import simulate

BASE = 'c12edd7b46d938b89641eb7a3ae676829d2a88f9'
REFERENCE = ROOT / 'experiments/curve_paths/evidence/executed-data.tar.gz'
FRESH_SEEDS = tuple(range(300, 310))
REGRESSION_SEEDS = tuple(range(100, 110))
RETAINED_KEYS = ('outputs_sha256', 'canonical_graph_sha256', 'input_sha256',
                 'truth_sha256', 'initial_raw_sha256', 'raw_trace_sha256')


def source_provenance():
    preserved = [ROOT / 'routefusion_prototype/routefusion' / f'{n}.py'
                 for n in ('filter', 'tracker', 'simulate', 'tiles')]
    preserved += [ROOT / f'experiments/{folder}/{name}.py' for folder, name in
                  (('planar_paths', 'adapter'), ('planar_paths', 'evaluate'), ('curve_paths', 'evaluate'))]
    for path in preserved + [REFERENCE]:
        original = subprocess.check_output(['git', 'show', f'{BASE}:{path.relative_to(ROOT)}'], cwd=ROOT)
        if path.read_bytes() != original:
            raise AssertionError(f'Preserved source/evidence changed: {path}')
    sources = preserved + sorted(Path(__file__).parent.glob('*.py')) + [Path(__file__).with_name('PLAN.md')]
    return {str(p.relative_to(ROOT)): file_hash(p) for p in sources}


def validate_result(result):
    for epoch, allocation in zip(result['epochs'], result['allocation']):
        covariance = np.array(epoch['covariance'])
        if not np.isfinite(covariance).all() or np.linalg.eigvalsh(covariance)[0] <= 0:
            raise AssertionError('Invalid published position covariance')
        if allocation is not None:
            block = np.array(allocation['covariance'])
            if not np.isfinite(block).all() or np.any(np.diag(block) <= 0):
                raise AssertionError('Invalid conditional allocation covariance')
            scale = np.sqrt(np.diag(block))
            if np.linalg.eigvalsh(block / np.outer(scale, scale))[0] < -1e-10:
                raise AssertionError('Non-PSD conditional allocation covariance')


def row_for(owner, family, case_id, seed, sigma, **extra):
    result = owner.result
    validate_result(result)
    return dict(family=family, case_id=case_id, seed=seed, map_sigma_m=sigma,
        scores=score(result), raw_bit_checks=result['raw_bit_checks'],
        **{key: result[key] for key in RETAINED_KEYS},
        motion_sha256=result['motion_sha256'], **extra)


def aggregate(rows):
    groups = {}
    for row in rows:
        key = (row['family'], row['case_id'], row['map_sigma_m'])
        groups.setdefault(key, []).append(row)
    output = []
    for (family, case_id, sigma), group in sorted(groups.items()):
        scores = {}
        for window in ('all', 'before_45s', '45_to_75s', 'after_75s'):
            scores[window] = {key: float(np.mean([r['scores'][window][key] for r in group]))
                             for key in group[0]['scores'][window]}
        final = [r['scores']['final_conditional_allocation'] for r in group
                 if r['scores']['final_conditional_allocation'] is not None]
        output.append(dict(family=family, case_id=case_id, map_sigma_m=sigma,
            runs=len(group), mean_per_run=scores,
            total_latched=sum(r['scores']['all']['latched'] for r in group),
            total_wrong_latched=sum(r['scores']['all']['false_latch_count'] for r in group),
            total_offroad_latched=sum(r['scores']['all']['offmap_latch_count'] for r in group),
            runs_worse_than_raw=sum(r['scores']['all']['rmse_m'] > r['scores']['all']['raw_rmse_m'] for r in group),
            max_per_run_rmse_increase_over_raw_m=max(r['scores']['all']['rmse_m']-r['scores']['all']['raw_rmse_m'] for r in group),
            final_allocation=None if not final else dict(
                available_runs=len(final), published_runs=sum(x['published'] for x in final),
                **{key: np.mean([x[key] for x in final], axis=0).tolist()
                   for key in ('position', 'gnss_bias', 'map_error', 'covariance')})))
    return output


def run(output, quick=False):
    if output.exists():
        raise FileExistsError('Choose a new output directory; retained evidence is never overwritten')
    hashes = source_provenance()
    output.mkdir(parents=True)
    fresh = FRESH_SEEDS[:1] if quick else FRESH_SEEDS
    regression = REGRESSION_SEEDS[:1] if quick else REGRESSION_SEEDS
    rows, twins, retained = [], [], []

    with tarfile.open(REFERENCE, 'r:gz') as archive:
        for name in simulate.SCENARIOS:
            for seed in regression:
                reference = json.loads(gzip.decompress(archive.extractfile(f'cases/{name}_seed{seed}.json.gz').read()))['arms']['joined']
                original, arms = None, {}
                for sigma in MAP_SIGMAS:
                    owner = run_replay(name, seed, sigma, original)
                    if original is None:
                        original = owner
                        checks = {key: owner.result[key] == reference[key] for key in RETAINED_KEYS}
                        retained.append(dict(case_id=name, seed=seed, checks=checks))
                        if not all(checks.values()):
                            raise AssertionError(f'3 m arm differs from PR18: {name}, {seed}, {checks}')
                    rows.append(row_for(owner, 'regression', name, seed, sigma))
                    arms[str(sigma)] = owner.result
                save_gzip(output / 'regression' / f'{name}_seed{seed}.json.gz', arms)
            print(f'regression {name}: {len(regression)} seeds x 3 priors; PR18 hashes match', flush=True)

    for outage in (False, True):
        schedule = 'outage' if outage else 'continuous'
        for seed in fresh:
            raw_references, motion_reference = {}, None
            for map_n, gnss_n in OFFSETS:
                case_id = f'{schedule}_map{map_n:+g}_gnss{gnss_n:+g}'
                arms = {}
                for sigma in MAP_SIGMAS:
                    owner = run_replay('map_offset', seed, sigma, raw_references.get(gnss_n),
                                       offsets=(map_n, gnss_n), outage=outage)
                    raw_references.setdefault(gnss_n, owner)
                    if motion_reference is None:
                        motion_reference = owner
                    if owner.result['motion_sha256'] != motion_reference.result['motion_sha256']:
                        raise AssertionError('Matched initial/IMU/velocity/covariance/time stream changed')
                    delta = np.array(owner.pvt_positions) - np.array(motion_reference.pvt_positions)
                    residual = delta - np.array([0.0, gnss_n])
                    max_residual = float(np.max(np.abs(residual)))
                    if max_residual > 2e-14:
                        raise AssertionError('GNSS position change differs from declared offset')
                    row = row_for(owner, 'matched', case_id, seed, sigma, outage=outage,
                                  map_north_m=map_n, gnss_north_m=gnss_n,
                                  max_gnss_translation_roundoff_m=max_residual)
                    rows.append(row)
                    arms[str(sigma)] = owner.result
                    if map_n == 6 and gnss_n == 0:
                        # One observable stream, two possible physical worlds.
                        # This changes evaluation truth only; neither world label
                        # is an estimator input or an automatic fault classifier.
                        twin_scores = score(owner.result, north_truth_shift=6.0)
                        twins.append(dict(case_id=case_id, seed=seed, map_sigma_m=sigma,
                            input_sha256=owner.result['input_sha256'], outputs_sha256=owner.result['outputs_sha256'],
                            world_a=dict(true_north_offset_m=0.0, map_error_north_m=-6.0,
                                         gnss_bias_north_m=0.0, scores=row['scores']),
                            world_b=dict(true_north_offset_m=6.0, map_error_north_m=0.0,
                                         gnss_bias_north_m=-6.0, scores=twin_scores)))
                save_gzip(output / 'matched' / f'{case_id}_seed{seed}.json.gz', arms)
            print(f'matched {schedule} seed {seed}: 7 signed cases x 3 priors; controlled inputs verified', flush=True)

    if hashes != source_provenance():
        raise AssertionError('Sources changed during execution')
    summary = dict(base_commit=BASE, plan_sha256=hashes['experiments/map_uncertainty/PLAN.md'],
        source_sha256=hashes, map_sigma_m=MAP_SIGMAS, regression_seeds=regression, fresh_seeds=fresh,
        replays=len(rows), retained_pr18_cases=len(retained), retained_pr18_passes=len(retained),
        raw_bit_checks=sum(r['raw_bit_checks'] for r in rows),
        matched_motion_stream_checks=sum(r['family'] == 'matched' for r in rows),
        max_gnss_translation_roundoff_m=max(r.get('max_gnss_translation_roundoff_m', 0) for r in rows),
        observation_equivalent_world_pairs=len(twins), aggregates=aggregate(rows),
        numerical_and_preservation_checks_passed=True, quick=quick,
        environment=dict(python=sys.version, numpy=np.__version__, scipy=scipy.__version__, platform=platform.platform()),
        scope='Synthetic planar sensitivity study. Improvements and regressions are measured; passing checks do not mean an accuracy or integrity qualification.')
    for filename, value in (('summary.json', summary), ('per-case-metrics.json', rows),
                            ('retained-pr18-checks.json', retained), ('equivalent-worlds.json', twins),
                            ('observability.json', proof_summary())):
        (output / filename).write_bytes(encode(value) + b'\n')
    manifest = {str(p.relative_to(output)): file_hash(p) for p in sorted(output.rglob('*')) if p.is_file()}
    (output / 'SHA256SUMS.json').write_bytes(encode(manifest) + b'\n')
    print(json.dumps({key: summary[key] for key in ('replays', 'retained_pr18_passes', 'raw_bit_checks',
                                                 'matched_motion_stream_checks', 'numerical_and_preservation_checks_passed')}), flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--quick', action='store_true', help='One seed per suite; labels output as a partial run')
    args = parser.parse_args()
    run(args.output, args.quick)
