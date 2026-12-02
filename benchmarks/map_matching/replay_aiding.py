"""Compare causal road seeds through the unchanged persistent native corridor.

Every arm consumes every original sensor event. Association uses independent raw
state; reference positions are read only after navigation has finished.
"""
import argparse
from collections import Counter
from dataclasses import asdict
import hashlib
import json
from pathlib import Path
import csv
import time

import numpy as np
from prepare import ROOT, Library, compile_osm, digest, write_json
from datasets import load_inputs, events
from evaluate_map import stress_gnss
from path_support import PathIndex, CausalSupport
from supported_map import SupportedMapEKF, MeasurementConfig


def stats(values):
    a = np.asarray(values, dtype=float)
    return None if not len(a) else dict(n=len(a), rmse_m=float(np.sqrt(np.mean(a*a))),
                                      p95_m=float(np.percentile(a,95)), max_m=float(a.max()))


def external_seed(point, snapshot, roads):
    if not point['matched']:
        return None, 'NATIVE_UNMATCHED', 'NATIVE_UNMATCHED'
    xy = roads.frame.project([point['lat'], point['lon'], 0])[:2]
    _, _, velocity = snapshot.pose(roads.frame)
    speed = float(np.linalg.norm(velocity))
    way = point.get('osm_way_id')
    candidates = []
    for edge in roads.store.candidates(xy, .5):
        if way is not None and edge.group != str(way):
            continue
        q = edge.project(xy)
        if q.distance <= .5 and (speed <= 2 or q.tangent@velocity >= .5*speed):
            candidates.append(edge.id)
    if len(candidates) == 1:
        return candidates[0], 'EXPERIMENTAL_EXTERNAL_SEED', 'LATCHED'
    if candidates:
        return None, 'AMBIGUOUS_DIRECTED_EDGE', 'AMBIGUOUS'
    return None, 'NO_GEOMETRY_COMPATIBLE_EDGE', 'NO_GEOMETRY_COMPATIBLE_EDGE'


def load_engines(paths, manifest):
    expected = {c['case_id']:[p['id'] for p in c['samples']]
                for c in manifest['cases'] if c['kind']=='recorded'}
    engines, provenance = {}, {}
    for spec in paths:
        name, path = spec.split('=', 1)
        if name in engines or name in {'disabled','roadbank'}:
            raise ValueError('Duplicate or reserved engine name')
        doc = json.loads(Path(path).read_text())
        chosen = [c for c in doc['cases'] if c['regime'].startswith('causal_')
                  and c['case_id'] in expected]
        if len(chosen)!=len(expected) or len({c['regime'] for c in chosen})!=1:
            raise ValueError('Each engine input must contain exactly one causal regime per recording')
        engines[name] = {}
        for case in chosen:
            if case['case_id'] in engines[name]: raise ValueError('Duplicate case')
            if [p['id'] for p in case['points']] != expected[case['case_id']]:
                raise AssertionError('Engine sample IDs changed')
            engines[name][case['case_id']] = {p['id']:p for p in case['points']}
        provenance[name] = dict(path=path, sha256=digest(path), engine=doc['engine'],
                               version=doc['version'], regime=chosen[0]['regime'],
                               input_sha256=doc['config']['inputs_sha256'])
    return engines, provenance


def run(experiment, upstream, library, engine_paths, output):
    output.mkdir(parents=True, exist_ok=False)
    manifest = json.loads((experiment/'inputs/inputs.json').read_text())
    engines, provenance = load_engines(engine_paths, manifest)
    for v in provenance.values():
        assert v['input_sha256']==digest(experiment/'inputs/inputs.json')
    cache = ROOT/'integration/imu_gnss/map_cache'
    roads = compile_osm(cache/'osm-roads.json.gz', cache/'provenance.json')
    index, lib, config = PathIndex(roads), Library(library), MeasurementConfig()
    source = json.loads((ROOT/'integration/imu_gnss/upstream-source-sha256.json').read_text())
    for path, expected in source.items():
        assert digest(upstream/path)==expected, path
    proof = dict(schema_version=1, model='unchanged SupportedMapEKF independent-noise soft corridor',
        measurement_config=asdict(config), engine_inputs=provenance, library_sha256=digest(library),
        native_source_hashes_verified=len(source), adapter_sha256=digest(__file__),
        source_hashes={f:digest(ROOT/'integration/imu_gnss'/f) for f in
                      ['supported_map.py','path_support.py','native.py']}, cases=[],
        limits=['References have unverified independence; iOS has no reference.',
                'External acceptance differs from original RoadBank latch policy.',
                'Ambiguous directed-edge bridges abstain; full external path history is not retained.',
                'One-use cells are a correlation heuristic, not a correlated-map state model.'])
    for case in manifest['cases']:
        if case['kind']!='recorded': continue
        started = time.perf_counter()
        case_id = case['case_id']
        dataset_id, _, suffix = case_id.partition('--')
        stress = suffix or 'none'
        imu, original_gnss, input_provenance = load_inputs(upstream/'web/datasets'/dataset_id)
        gnss = stress_gnss(original_gnss, stress)
        arrays = [hashlib.sha256(x.tobytes()).hexdigest() for x in (imu, original_gnss, gnss)]
        # Read only causal association/baseline columns; never CSV reference columns.
        with (experiment/'research/native'/case_id/(dataset_id+'.csv')).open() as f:
            seeds = [{k:r[k] for k in ('t_s','ready','usable','latched','edge','status','base_e','base_n')}
                     for r in csv.DictReader(f)]
        initialized_ids = [i for i,r in enumerate(seeds) if r['ready']=='True']
        assert initialized_ids==[p['id'] for p in case['samples']]
        assert [float(seeds[p['id']]['t_s']) for p in case['samples']]==[p['t'] for p in case['samples']]
        raw = lib.create()
        arms = {name:SupportedMapEKF(lib.create(), roads, config, enabled=name!='disabled')
                for name in ['disabled','roadbank',*engines]}
        supports = {name:CausalSupport(index) for name in arms}
        handles = {name:arm.nav.handle for name,arm in arms.items()}
        records = {name:[] for name in arms}
        epoch_index, event_checks = 0, 0
        try:
            for kind, row in events(imu, gnss):
                getattr(raw,kind)(row)
                for arm in arms.values(): arm.feed(kind,row)
                b = raw.snapshot()
                assert np.array_equal(b.raw, arms['disabled'].nav.snapshot().raw)
                event_checks += 1
                if kind!='imu' or epoch_index>=len(seeds): continue
                seed = seeds[epoch_index]
                t = float(seed['t_s'])
                if row[0] < t-1e-9: continue
                assert abs(row[0]-t)<1e-8
                assert b.ready == (seed['ready']=='True') and b.usable == (seed['usable']=='True')
                if b.ready:
                    bp = b.pose(roads.frame)[0]
                    assert np.array_equal(bp, [float(seed['base_e']),float(seed['base_n'])])
                    for name, arm in arms.items():
                        if name=='disabled':
                            edge, reason, status = None, 'MAP_DISABLED', 'MAP_DISABLED'
                        elif name=='roadbank':
                            edge = seed['edge'] if seed['latched']=='True' else None
                            reason, status = ('ORIGINAL_ROADBANK_SEED' if edge else seed['status']), seed['status']
                        else:
                            edge, reason, status = external_seed(engines[name][case_id][epoch_index], b, roads)
                        path, note = supports[name].select(t,b,edge,status)
                        before = arm.nav.snapshot()
                        if arm.update_count==0: assert np.array_equal(before.raw,b.raw)
                        result, update = arm.step(t,path,note)
                        assert arm.nav.handle==handles[name]
                        if not update['updated']: assert np.array_equal(before.raw,result.raw)
                        assert result.ready and np.isfinite(result.raw).all()
                        Q = (result.P+result.P.T)/2
                        scale = np.sqrt(np.maximum(np.diag(Q),1e-20))
                        normalized_min = float(np.linalg.eigvalsh(Q/np.outer(scale,scale))[0])
                        assert normalized_min >= -1e-6
                        position, covariance, _ = result.pose(roads.frame)
                        records[name].append(dict(id=epoch_index,t=t,position=position.tolist(),
                            covariance=covariance.tolist(),usable=result.usable,
                            raw_position=bp.tolist(),displacement_from_raw_m=float(np.linalg.norm(position-bp)),
                            seed_edge=edge,seed_reason=reason,support=note,update=update,
                            minimum_normalized_covariance_eigenvalue=normalized_min))
                    assert np.array_equal(raw.snapshot().raw,b.raw)
                epoch_index += 1
            assert epoch_index==len(seeds)
            for arm in arms.values():
                assert arm.sensor_counts=={'imu':len(imu),'gnss':len(gnss)}
                assert len(arm.cells)==arm.update_count
            assert np.array_equal(raw.snapshot().raw,arms['disabled'].nav.snapshot().raw)
        finally:
            raw.close()
            for arm in arms.values(): arm.close()
        assert arrays==[hashlib.sha256(x.tobytes()).hexdigest() for x in (imu,original_gnss,gnss)]
        # No reference trajectory has been loaded during any navigation arm.
        truth = json.loads((experiment/'truth'/(case_id+'.json')).read_text())['records']
        variants = {}
        for name, rows in records.items():
            assert [r['id'] for r in rows]==[r['id'] for r in truth]
            errors, window = [], []
            for r, target in zip(rows,truth):
                if target['reference_position'] is None: continue
                error = float(np.linalg.norm(np.array(r['position'])-target['reference_position']))
                r['reference_discrepancy_m'] = error
                errors.append(error)
                if 90<=r['t']<=120: window.append(error)
            steps = [r['update']['native_position_step_m'] for r in rows if r['update']['updated']]
            variants[name] = dict(initialized_epochs=len(rows),usable_epochs=sum(r['usable'] for r in rows),
                accepted_seed_epochs=sum(r['seed_edge'] is not None for r in rows),
                supported_epochs=sum(r['support']['supported'] for r in rows),map_updates=len(steps),
                max_map_step_m=max(steps,default=0.),median_map_step_m=float(np.median(steps)) if steps else 0.,
                max_displacement_from_raw_m=max(r['displacement_from_raw_m'] for r in rows),
                reference_discrepancy=stats(errors),stress_window_reference_discrepancy=stats(window) if stress!='none' else None,
                seed_reasons=dict(Counter(r['seed_reason'] for r in rows)),
                support_reasons=dict(Counter(r['support']['reason'] for r in rows)),
                update_reasons=dict(Counter(r['update']['reason'] for r in rows)))
        summary = dict(case_id=case_id,dataset_id=dataset_id,stress=stress,input_provenance=input_provenance,
            sensor_events={'imu':len(imu),'gnss':len(gnss)},epoch_count=len(truth),
            baseline_bit_identity_sensor_checks=event_checks,baseline_bit_identical=True,
            original_baseline_identical=True,skipped_factors_bit_identical=True,
            persistent_instances_preserved=True,arrays_unmodified=True,variants=variants,
            wall_seconds=time.perf_counter()-started)
        write_json(output/(case_id+'.json'),dict(summary=summary,records=records))
        proof['cases'].append(summary)
        write_json(output/'verification.json',proof)
        print(case_id,json.dumps({k:v['map_updates'] for k,v in variants.items()}),flush=True)
    return proof


if __name__=='__main__':
    p = argparse.ArgumentParser(description=__doc__)
    for name in ('experiment','upstream','library','output'): p.add_argument('--'+name,type=Path,required=True)
    p.add_argument('--engine',action='append',default=[])
    a = p.parse_args()
    run(a.experiment,a.upstream,a.library,a.engine,a.output)
