"""Score held-out references after matching; unmatched samples retain raw positions."""
import argparse
import csv
import gzip
import json
from collections import defaultdict
from pathlib import Path

import numpy as np
from prepare import Frame, digest, write_json
from routefusion.tiles import Edge

ENGINES = ('meili','osrm','osrm_floor5','ferrostar','meili_prefix','osrm_floor5_prefix')
MAIN = ('map_free','research','meili_prefix:causal_prefix','osrm_floor5_prefix:causal_prefix',
        'ferrostar:supplied_planned_route')
LABELS = ('Map-free','Prototype','Meili','OSRM','Ferrostar')
COLORS = ('#64748b','#2563eb','#059669','#d97706','#9333ea')


def stats(values):
    x = np.asarray(values, dtype=float)
    return None if not len(x) else dict(n=len(x),rmse_m=float(np.sqrt(np.mean(x*x))),
                                      p95_m=float(np.percentile(x,95)),max_m=float(x.max()))


def matched_groups(point, xy, edges):
    if point.get('osm_way_id') is not None:
        way = str(point['osm_way_id'])
        groups = {e.group for key,e in edges.items() if key==way or e.group==way}
        if groups: return groups
    by_group = {}
    for edge in edges.values():
        by_group[edge.group] = min(by_group.get(edge.group,float('inf')),edge.project(xy).distance)
    best = min(by_group.values(),default=float('inf'))
    return {g for g,d in by_group.items() if d<=best+.25} if best<=.5 else set()


def evaluate(case, truth, method, positions, matched, groups):
    records = truth['records']
    synthetic = truth['kind']=='synthetic'
    base = np.array([[r['fallback_e'],r['fallback_n']] if synthetic else r['fallback_position'] for r in records])
    target = [[r['true_e'],r['true_n']] if synthetic else r['reference_position'] for r in records]
    valid = np.array([p is not None for p in target])
    available = np.array([p['map_available'] for p in case['samples']])
    errors = np.linalg.norm(positions[valid]-np.array([p for p in target if p is not None]),axis=1) if valid.any() else np.array([])
    raw_errors = np.linalg.norm(base[valid]-np.array([p for p in target if p is not None]),axis=1) if valid.any() else np.array([])
    times = np.array([p['t'] for p in case['samples']])[valid]
    result = dict(case_id=case['case_id'],kind=case['kind'],method=method,epochs=len(records),
        reference_kind='synthetic truth' if synthetic else 'unverified reference agreement',
        error=stats(errors),displacement_from_raw=stats(np.linalg.norm(positions-base,axis=1)),
        matched_epochs=int(sum(matched)),map_available_epochs=int(sum(available)),
        match_fraction_available=float(sum(matched & available)/max(1,sum(available))),
        max_correction_change_m=float(np.max(np.linalg.norm(np.diff(positions-base,axis=0),axis=1))),
        worse_than_raw_by_1m_fraction=float(np.mean(errors>raw_errors+1)) if len(errors) else None,
        stress_window_error=stats(errors[(times>=90)&(times<=120)]) if truth.get('stress','none')!='none' else None)
    if synthetic:
        onroad = np.array([r['true_group'] is not None for r in records]) & available
        offroad = np.array([r['true_group'] is None for r in records]) & available
        correct = wrong = unresolved = 0
        for i,r in enumerate(records):
            if not onroad[i] or not matched[i]: continue
            if groups[i]=={r['true_group']}: correct += 1
            elif groups[i] and r['true_group'] not in groups[i]: wrong += 1
            else: unresolved += 1
        result.update(scenario=truth['scenario'],seed=truth['seed'],onroad_epochs=int(sum(onroad)),
            correct_road_matches=correct,wrong_road_matches=wrong,unresolved_road_matches=unresolved,
            offroad_epochs=int(sum(offroad)),offroad_matches=int(sum(offroad & matched)))
        if method=='research':
            assert abs(result['error']['rmse_m']-truth['metrics']['output_rmse_m'])<1e-10
    return result


def accuracy_sensitivity(output, manifest):
    result = {}
    synthetic_ids = {c['case_id'] for c in manifest['cases'] if c['kind']=='synthetic'}
    sigmas = [p['horizontal_accuracy_m'] for c in manifest['cases'] for p in c['samples']]
    synthetic_sigmas = [p['horizontal_accuracy_m'] for c in manifest['cases'] if c['kind']=='synthetic' for p in c['samples']]
    result['input_sigma'] = dict(min_m=min(sigmas),max_m=max(sigmas),
        synthetic_min_m=min(synthetic_sigmas),synthetic_below5_count=sum(s<5 for s in synthetic_sigmas))
    for engine in ('meili','osrm'):
        original = json.loads((output/'results'/f'{engine}.json').read_text())
        floor = json.loads((output/'results'/f'{engine}_floor5.json').read_text())
        assert [(c['case_id'],c['regime']) for c in original['cases']]==[(c['case_id'],c['regime']) for c in floor['cases']]
        compared = []
        coverage = defaultdict(lambda:dict(original_matched=0,floor5_matched=0,total=0,original_errors=0,floor5_errors=0))
        for a,b in zip(original['cases'],floor['cases']):
            assert [p['id'] for p in a['points']]==[p['id'] for p in b['points']]
            compared.append(dict(case_id=a['case_id'],regime=a['regime'],
                point_outputs_identical=a['points']==b['points'],error_records_identical=a['errors']==b['errors']))
            if a['case_id'] not in synthetic_ids:
                row=coverage[a['regime']]
                row['original_matched']+=sum(p['matched'] for p in a['points'])
                row['floor5_matched']+=sum(p['matched'] for p in b['points'])
                row['total']+=len(a['points'])
                row['original_errors']+=len(a['errors']);row['floor5_errors']+=len(b['errors'])
        result[engine] = dict(records=compared,recorded_coverage=dict(coverage),
            all_points_identical=all(c['point_outputs_identical'] for c in compared),
            synthetic_points_identical=all(c['point_outputs_identical'] for c in compared if c['case_id'] in synthetic_ids))
    return result


def run(output):
    manifest_path = output/'inputs/inputs.json'
    manifest = json.loads(manifest_path.read_text())
    metadata = json.loads((output/'map-metadata.json').read_text())
    engine_results, provenance = {}, {}
    for name in ENGINES:
        path = output/'results'/(name+'.json')
        doc = json.loads(path.read_text())
        assert doc['config']['inputs_sha256']==digest(manifest_path)
        regimes = ('supplied_planned_route',) if name=='ferrostar' else (
            ('causal_prefix',) if name.endswith('_prefix') else ('batch','causal_20s'))
        expected = {(c['case_id'],regime) for c in manifest['cases'] for regime in regimes}
        assert {(c['case_id'],c['regime']) for c in doc['cases']} == expected
        provenance[name] = dict(version=doc['version'],file_sha256=digest(path),config=doc['config'])
        for c in doc['cases']:
            key=(name,c['case_id'],c['regime'])
            assert key not in engine_results
            engine_results[key]=c
    metrics, trajectories = [], {}
    latencies = defaultdict(list)
    for case in manifest['cases']:
        truth = json.loads((output/'truth'/(case['case_id']+'.json')).read_text())
        records,samples = truth['records'],case['samples']
        ids=[r['id'] for r in records]
        assert ids==[p['id'] for p in samples]
        synthetic=truth['kind']=='synthetic'
        frame=Frame(truth['origin'])
        edges={key:Edge(**value) for key,value in metadata[case['map_id']]['edges'].items()}
        raw=np.array([[r['fallback_e'],r['fallback_n']] if synthetic else r['fallback_position'] for r in records])
        research=np.array([[r['output_e'],r['output_n']] if synthetic else r['output_position'] for r in records])
        accepted=np.array([r['status']=='LATCHED' if synthetic else r['latched'] for r in records])
        methods={'map_free':(raw,np.zeros(len(raw),dtype=bool),[set() for _ in records]),
            'research':(research,accepted,[{r['route_group']} if r['route_group'] else set() for r in records])}
        if synthetic:
            oracle,selected,groups=raw.copy(),np.zeros(len(raw),dtype=bool),[set() for _ in records]
            for i,(r,sample) in enumerate(zip(records,samples)):
                possible=[e for e in edges.values() if e.group==r['true_group']]
                if sample['map_available'] and possible:
                    edge=min(possible,key=lambda e:e.project(raw[i]).distance)
                    oracle[i]=edge.project(raw[i]).point;selected[i]=True;groups[i]={r['true_group']}
            methods['oracle_projection']=(oracle,selected,groups)
        for (name,case_id,regime),result in engine_results.items():
            if case_id!=case['case_id'] or result.get('status')=='not_applicable':continue
            points=result['points'];assert ids==[p['id'] for p in points]
            positions,matched,groups=raw.copy(),np.zeros(len(raw),dtype=bool),[set() for _ in records]
            for i,point in enumerate(points):
                if not point['matched']:continue
                assert samples[i]['map_available']
                positions[i]=frame.project([point['lat'],point['lon'],0])[:2]
                assert np.isfinite(positions[i]).all()
                matched[i]=True
                if synthetic:groups[i]=matched_groups(point,positions[i],edges)
            key=name+':'+regime
            methods[key]=(positions,matched,groups)
            timing=result.get('request_ms',[])
            latencies[key].extend(timing if isinstance(timing,list) else [timing])
        trajectories[case['case_id']]=dict(kind=case['kind'],t=[p['t'] for p in samples],
            target=[[r['true_e'],r['true_n']] if synthetic else r['reference_position'] for r in records],
            positions={k:p.tolist() for k,(p,_,_) in methods.items()},
            matched={k:m.tolist() for k,(_,m,_) in methods.items()})
        for key,(positions,matched,groups) in methods.items():
            metrics.append(evaluate(case,truth,key,positions,matched,groups))
    synthetic_summary={}
    for scenario in sorted({m['scenario'] for m in metrics if m['kind']=='synthetic'}):
        group=[m for m in metrics if m.get('scenario')==scenario]
        synthetic_summary[scenario]={}
        for method in sorted({m['method'] for m in group}):
            runs=[m for m in group if m['method']==method]
            available=sum(m['onroad_epochs'] for m in runs)
            synthetic_summary[scenario][method]=dict(runs=len(runs),
                mean_per_run_rmse_m=float(np.mean([m['error']['rmse_m'] for m in runs])),
                mean_per_run_p95_m=float(np.mean([m['error']['p95_m'] for m in runs])),
                mean_match_fraction_available=float(np.mean([m['match_fraction_available'] for m in runs])),
                correct_road_fraction=sum(m['correct_road_matches'] for m in runs)/max(1,available),
                wrong_road_fraction=sum(m['wrong_road_matches'] for m in runs)/max(1,available))
    recorded={}
    for m in metrics:
        if m['kind']=='recorded':recorded.setdefault(m['case_id'],{})[m['method']]=m
    symmetry=defaultdict(list)
    for case_id,d in trajectories.items():
        if not case_id.startswith('ambiguous_parallel_'):continue
        original=np.array(d['target']);mirrored=original+[0.,26.]
        for key,positions in d['positions'].items():
            if key in ('oracle_projection','ferrostar:supplied_planned_route'):continue
            positions=np.array(positions)
            symmetry[key].append((stats(np.linalg.norm(positions-original,axis=1))['rmse_m'],
                                  stats(np.linalg.norm(positions-mirrored,axis=1))['rmse_m']))
    summary=dict(schema_version=1,input_sha256=digest(manifest_path),analyzer_sha256=digest(__file__),
        cases=len(manifest['cases']),points=sum(len(c['samples']) for c in manifest['cases']),
        engine_provenance=provenance,synthetic=synthetic_summary,recorded=recorded,
        methodology=dict(unmatched='retain raw position; no removal of difficult epochs',
            aggregation='mean per-run horizontal RMSE; synthetic seeds100..109',
            native_reference='unverified reference independence; iOS has none',
            road_labels='native way ID or evaluation geometry within0.5m with0.25m tie tolerance',
            oracle='post-scoring correct-road projection, never a filter input',
            ferrostar='supplied planned route; ungated snap component only',
            timing='host call scopes differ; no MCU timing qualification'),
        symmetry_counterfactual=dict(interpretation='same observations/outputs; mirrored truth at north26 instead of0; no engine rerun',
            methods={k:dict(original_rmse_m=float(np.mean(v,axis=0)[0]),mirrored_rmse_m=float(np.mean(v,axis=0)[1])) for k,v in symmetry.items()}),
        timing={k:dict(requests=len(v),p50_ms=float(np.percentile(v,50)),p95_ms=float(np.percentile(v,95))) for k,v in latencies.items() if v},
        accuracy_sensitivity=accuracy_sensitivity(output,manifest),native_aiding={})
    for regime,folder in [('causal_20s','aiding_current'),('causal_prefix','aiding_prefix')]:
        path=output/folder/'verification.json'
        if path.exists():summary['native_aiding'][regime]=json.loads(path.read_text())
    if (output/'segmentation_probe.json').exists():
        summary['segmentation_probe']=json.loads((output/'segmentation_probe.json').read_text())['summary']
    write_json(output/'summary.json',summary)
    write_json(output/'per-case-metrics.json',metrics)
    (output/'trajectories.json.gz').write_bytes(gzip.compress(json.dumps(trajectories,separators=(',',':'),allow_nan=False).encode(),mtime=0))
    fields=['case_id','kind','method','epochs','rmse_m','p95_m','match_fraction_available','worse_than_raw_by_1m_fraction']
    with (output/'per-case-metrics.csv').open('w',newline='') as f:
        writer=csv.DictWriter(f,fieldnames=fields,lineterminator='\n');writer.writeheader()
        for m in metrics:writer.writerow({**{k:m[k] for k in fields if k in m},
            'rmse_m':m['error']['rmse_m'] if m['error'] else None,'p95_m':m['error']['p95_m'] if m['error'] else None})
    return summary,trajectories


def plots(output, summary, trajectories):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    plt.rcParams.update({'font.size':11,'axes.spines.top':False,'axes.spines.right':False})
    fig,axes=plt.subplots(2,3,figsize=(15,8))
    for ax,(scenario,methods) in zip(axes.flat,summary['synthetic'].items()):
        values=[methods[m]['mean_per_run_rmse_m'] for m in MAIN]
        ax.bar(LABELS,values,color=COLORS)
        ax.set_title(scenario.replace('_',' ').capitalize(),loc='left',weight='bold')
        ax.set_ylim(0,max(values)*1.2);ax.tick_params(axis='x',rotation=15)
        ax.set_ylabel('Mean per-run RMSE (m)');ax.set_axisbelow(True);ax.grid(axis='y',alpha=.2)
        for i,v in enumerate(values):ax.text(i,v+max(values)*.025,f'{v:.2f}',ha='center')
    fig.suptitle('Synthetic filter outputs and map-matched coordinates',weight='bold',fontsize=17)
    fig.text(.5,.01,'Ten seeds • Meili/OSRM: all past observations, no future • Ferrostar: ungated snap with known plan\nUnmatched points retain raw positions; snapped coordinates are not filter updates',ha='center',fontsize=10)
    fig.tight_layout(rect=[0,.06,1,.95]);fig.savefig(output/'synthetic_rmse.png',dpi=150);plt.close(fig)
    probe_path=output/'segmentation_probe.json'
    if probe_path.exists():
        d=json.loads(probe_path.read_text())['records']['parallel_bias_seed100']
        baseline,merged=d['baseline_records'],d['merged_records']
        t=np.array([r['t'] for r in baseline]);select=(t>=52)&(t<=78)
        fig,axes=plt.subplots(2,1,figsize=(11,6.5),sharex=True)
        for rows,key,label,color in [(baseline,'fallback_n','Same map-free estimate',COLORS[0]),
            (baseline,'output_n','Original split road',COLORS[1]),(merged,'output_n','Equivalent merged road',COLORS[3])]:
            axes[0].plot(t[select],np.array([r[key] for r in rows])[select],label=label,color=color,lw=2)
        axes[0].axhline(0,color='black',lw=1,label='Synthetic truth');axes[0].set_ylabel('North position (m)')
        axes[0].legend(ncol=2,fontsize=9)
        for rows,color in [(baseline,COLORS[1]),(merged,COLORS[3])]:
            axes[1].plot(t[select],np.array([r['pruned_mass'] for r in rows])[select],color=color,lw=2)
        axes[1].axhline(.05,color='#dc2626',ls='--',label='Existing pruning gate');axes[1].legend()
        axes[1].set_ylabel('Pruned probability mass');axes[1].set_xlabel('Elapsed time (s)')
        for ax in axes:ax.grid(alpha=.2)
        fig.suptitle('A graph partition triggers temporary fallback in the planar prototype',weight='bold')
        fig.text(.5,.01,'Seed100; identical physical geometry, coverage and sensors. Diagnostic only, not a runtime canonicalizer.',ha='center',fontsize=9)
        fig.tight_layout(rect=[0,.04,1,.95]);fig.savefig(output/'segmentation_effect.png',dpi=150);plt.close(fig)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output',type=Path,required=True);p.add_argument('--plots',action='store_true')
    a=p.parse_args();summary,trajectories=run(a.output)
    if a.plots:plots(a.output,summary,trajectories)
    print(json.dumps({k:{m:round(v[m]['mean_per_run_rmse_m'],6) for m in MAIN} for k,v in summary['synthetic'].items()},indent=2))
