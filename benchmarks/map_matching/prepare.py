"""Export unchanged research replays; evaluation references stay out of engine inputs."""
from __future__ import annotations

import argparse
import csv
import gzip
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
from unittest.mock import patch
import xml.etree.ElementTree as ET

import numpy as np
import osmium
from pyproj import Transformer

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / 'routefusion_prototype'), str(ROOT / 'integration/imu_gnss')]
from routefusion import simulate
from routefusion.tracker import RouteTracker
from native import Frame, Library
from osm_graph import compile_osm
from datasets import load_reference
from evaluate_map import run as native_run
from road_bank import RoadBank
from run_evaluation import IDS

SYNTHETIC_ORIGIN = [43., -79., 0.]
ECEF_TO_LLA = Transformer.from_crs(4978, 4979, always_xy=True)


def write_json(path, value):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(path.suffix + f'.{os.getpid()}.tmp')
    tmp.write_text(json.dumps(value, separators=(',', ':'), allow_nan=False) + '\n')
    tmp.replace(path)


def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def lonlat(frame, points):
    points = np.atleast_2d(points)
    xyz = np.c_[points[:, :2], np.zeros(len(points))] @ frame.R + frame.ecef
    lon, lat, _ = ECEF_TO_LLA.transform(xyz[:, 0], xyz[:, 1], xyz[:, 2])
    result = np.c_[lon, lat]
    back = frame.project(np.c_[lat, lon, np.zeros(len(points))])[:, :2]
    if np.max(np.linalg.norm(back - points[:, :2], axis=1)) > .01:
        raise AssertionError('Coordinate round trip exceeds 1 cm')
    return result


def osm_files(path, elements):
    root = ET.Element('osm', version='0.6', generator='navigation_research benchmark')
    for kind in ('node', 'way', 'relation'):
        for item in sorted((x for x in elements if x['type'] == kind), key=lambda x: x['id']):
            attrs = dict(id=str(item['id']), version='1')
            if kind == 'node':
                attrs.update(lat=format(item['lat'], '.12f'), lon=format(item['lon'], '.12f'))
            e = ET.SubElement(root, kind, attrs)
            for node in item.get('nodes', []):
                ET.SubElement(e, 'nd', ref=str(node))
            for member in item.get('members', []):
                ET.SubElement(e, 'member', type=member['type'], ref=str(member['ref']), role=member.get('role', ''))
            for k, v in sorted(item.get('tags', {}).items()):
                ET.SubElement(e, 'tag', k=k, v=str(v))
    path.parent.mkdir(parents=True, exist_ok=True)
    ET.ElementTree(root).write(path, encoding='utf-8', xml_declaration=True)
    pbf = path.with_suffix('.osm.pbf')
    if pbf.exists():
        pbf.unlink()
    with osmium.SimpleWriter(str(pbf)) as writer:
        for obj in osmium.FileProcessor(str(path)):
            writer.add(obj)
    return dict(xml_sha256=digest(path), pbf_sha256=digest(pbf), elements=len(elements))


def synthetic_map(name):
    graph = simulate.Case(name).graph()
    frame = Frame(SYNTHETIC_ORIGIN)
    nodes, elements, edges = {}, [], {}
    for i, edge in enumerate(graph.edges.values(), 1001):
        ids = []
        for point, ll in zip(edge.points, lonlat(frame, edge.points)):
            key = tuple(np.round(point, 8))
            if key not in nodes:
                nid = len(nodes) + 1
                nodes[key] = nid
                elements.append(dict(type='node', id=nid, lon=float(ll[0]), lat=float(ll[1])))
            ids.append(nodes[key])
        elements.append(dict(type='way', id=i, nodes=ids,
                             tags=dict(highway='residential', oneway='yes', width=str(2 * edge.half_width),
                                       name=edge.group, maxspeed='50')))
        edges[str(i)] = edge.to_dict()
    edge = graph.edges['main_0']
    route = edge.points.copy()
    while True:
        following = [graph.edges[x] for x in edge.successors if graph.edges[x].group == 'main']
        if not following:
            break
        if len(following) != 1:
            raise AssertionError('Synthetic planned route is not unique')
        edge = following[0]
        route = np.vstack([route, edge.points[1:]])
    return elements, edges, lonlat(frame, route).tolist()


def prepare_maps(output):
    maps = output / 'inputs/maps'
    metadata = {}
    for name in simulate.SCENARIOS:
        elements, edges, route = synthetic_map(name)
        key = 'synthetic_' + name
        metadata[key] = dict(**osm_files(maps / (key + '.osm'), elements),
                             origin=SYNTHETIC_ORIGIN, edges=edges, planned_route=route,
                             source='unchanged simulate.Case.graph(); explicit shared endpoints; oneway=yes')
    cache = ROOT / 'integration/imu_gnss/map_cache'
    compressed = cache / 'osm-roads.json.gz'
    raw = gzip.decompress(compressed.read_bytes())
    provenance = json.loads((cache / 'provenance.json').read_text())
    if hashlib.sha256(raw).hexdigest() != provenance['response_sha256']:
        raise AssertionError('Cached OSM hash mismatch')
    roads = compile_osm(compressed, cache / 'provenance.json')
    metadata['recorded'] = dict(**osm_files(maps / 'recorded.osm', json.loads(raw)['elements']),
                                origin=roads.frame.origin.tolist(), provenance=provenance,
                                edges={e.id: e.to_dict() for e in roads.store.edges.values()},
                                source='unchanged cached OSM; no new download or inferred relations')
    write_json(output / 'map-metadata.json', metadata)
    print('Prepared seven shared OSM maps', flush=True)


def refresh_manifest(output):
    cases = [json.loads(p.read_text()) for p in sorted((output / 'inputs/cases').glob('*.json'))]
    write_json(output / 'inputs/inputs.json', dict(
        schema_version=1, input_source='unchanged map-free filter outputs',
        horizontal_accuracy='sqrt(largest eigenvalue of map-free horizontal covariance), metres; scalar approximation',
        regimes=dict(batch='entire trace; future observations allowed',
                     causal_20s='current point of timestamp window [t-20,t]; no future observations',
                     causal_prefix='current point of every observation through t; no future observations'),
        map_availability='current point masked when unavailable; prior sensor positions remain available', cases=cases))


def prepare_synthetic(output, seeds):
    metadata = json.loads((output / 'map-metadata.json').read_text())
    frame = Frame(SYNTHETIC_ORIGIN)
    for name in simulate.SCENARIOS:
        for seed in range(100, 100 + seeds):
            captured = []

            class Observer(RouteTracker):
                def step(self, *args, **kwargs):
                    out = super().step(*args, **kwargs)
                    captured.append((out.fallback_covariance.copy(), out.covariance.copy(), out.route_edge))
                    return out

            with patch.object(simulate, 'RouteTracker', Observer):
                metrics, rows = simulate.run_case(name, seed, output / 'research/synthetic')
            assert len(rows) == len(captured)
            case_id = f'{name}_seed{seed}'
            ll = lonlat(frame, [[r['fallback_e'], r['fallback_n']] for r in rows])
            samples, truth = [], []
            for i, (r, (P, Q, edge), location) in enumerate(zip(rows, captured, ll)):
                samples.append(dict(id=i, t=r['t'], lon=float(location[0]), lat=float(location[1]),
                                    horizontal_accuracy_m=float(np.sqrt(np.linalg.eigvalsh(P)[-1])),
                                    map_available=r['map_available']))
                truth.append(dict(**r, id=i, fallback_covariance=P.tolist(), output_covariance=Q.tolist(), route_edge=edge))
            write_json(output / 'inputs/cases' / (case_id + '.json'), dict(
                case_id=case_id, kind='synthetic', map_id='synthetic_' + name,
                route=metadata['synthetic_' + name]['planned_route'], samples=samples))
            write_json(output / 'truth' / (case_id + '.json'), dict(
                kind='synthetic', scenario=name, seed=seed, origin=SYNTHETIC_ORIGIN, metrics=metrics, records=truth))
        refresh_manifest(output)
        print(f'{name}: {seeds} unchanged prototype replays', flush=True)


def prepare_recorded(output, upstream, library):
    cache = ROOT / 'integration/imu_gnss/map_cache'
    roads = compile_osm(cache / 'osm-roads.json.gz', cache / 'provenance.json')
    lib = Library(library)
    specifications = [(name, 'none') for name in IDS] + [(IDS[1], s) for s in ('outage30', 'north_bias20')]
    for name, stress in specifications:
        case_id = name if stress == 'none' else name + '--' + stress
        captured = []

        class Observer(RoadBank):
            def step(self, t):
                result = super().step(t)
                s = result['base']
                captured.append(None if not s.ready else dict(
                    covariance=s.pose(roads.frame)[1].tolist(), velocity=s.pose(roads.frame)[2].tolist(),
                    map_available=bool(s.usable and roads.covers(s.lla))))
                return result

        dest = output / 'research/native' / case_id
        directory = upstream / 'web/datasets' / name
        metrics = native_run(lib, directory, roads, dest, stress=stress, bank_class=Observer)
        assert metrics['map_free_exactly_matches_independent_replay']
        rows = list(csv.DictReader((dest / (name + '.csv')).open()))
        assert len(rows) == len(captured)
        # Navigation is finished before evaluation-only reference loading.
        reference = load_reference(directory)
        ref_xy = None if reference is None else roads.frame.project(reference[:, 1:4])[:, :2]
        samples, truth = [], []
        for i, (r, capture) in enumerate(zip(rows, captured)):
            if capture is None:
                continue
            t = float(r['t_s'])
            p = [float(r['base_e']), float(r['base_n'])]
            location = lonlat(roads.frame, [p])[0]
            samples.append(dict(id=i, t=t, lon=float(location[0]), lat=float(location[1]),
                                horizontal_accuracy_m=float(np.sqrt(np.linalg.eigvalsh(capture['covariance'])[-1])),
                                map_available=capture['map_available']))
            target = None
            if reference is not None:
                j = np.searchsorted(reference[:, 0], t)
                if 0 < j < len(reference) and reference[j, 0] - reference[j-1, 0] <= .2:
                    f = (t - reference[j-1, 0]) / (reference[j, 0] - reference[j-1, 0])
                    target = ((1-f)*ref_xy[j-1] + f*ref_xy[j]).tolist()
            truth.append(dict(id=i, t=t, fallback_position=p,
                output_position=[float(r['candidate_e']), float(r['candidate_n'])],
                reference_position=target, latched=r['latched']=='True', route_group=r['road_group'] or None,
                route_edge=r['edge'] or None, status=r['status'], **capture))
        write_json(output / 'inputs/cases' / (case_id + '.json'), dict(
            case_id=case_id, kind='recorded', map_id='recorded', samples=samples))
        write_json(output / 'truth' / (case_id + '.json'), dict(
            kind='recorded', dataset_id=name, stress=stress, origin=roads.frame.origin.tolist(),
            reference_independence='unverified; iOS has no reference', metrics=metrics, records=truth))
        refresh_manifest(output)
        print(f'{case_id}: {len(samples)} initialized epochs; independent baseline identical', flush=True)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('stage', choices=['maps', 'synthetic', 'recorded'])
    p.add_argument('--output', type=Path, required=True)
    p.add_argument('--seeds', type=int, default=10)
    p.add_argument('--upstream', type=Path)
    p.add_argument('--library', type=Path)
    a = p.parse_args()
    if a.stage == 'maps': prepare_maps(a.output)
    elif a.stage == 'synthetic': prepare_synthetic(a.output, a.seeds)
    else:
        if a.upstream is None or a.library is None: p.error('recorded requires --upstream and --library')
        prepare_recorded(a.output, a.upstream, a.library)
    provenance = dict(research_commit=subprocess.check_output(['git','rev-parse','HEAD'],cwd=ROOT,text=True).strip(),
        python=sys.version, observer_sha256=digest(__file__), source_sha256={
            f:digest(ROOT/f) for f in ['routefusion_prototype/routefusion/simulate.py',
            'routefusion_prototype/routefusion/tracker.py','integration/imu_gnss/road_bank.py',
            'integration/imu_gnss/evaluate_map.py']})
    if a.library: provenance['native_library_sha256'] = digest(a.library)
    write_json(a.output/f'preparation-{a.stage}-provenance.json', provenance)


if __name__ == '__main__': main()
