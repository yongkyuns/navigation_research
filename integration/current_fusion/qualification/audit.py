"""Qualify recorded source details and retain unresolved physical evidence."""
from __future__ import annotations

import argparse
import gzip
import hashlib
import io
import json
from pathlib import Path
import platform
import sys
import tarfile

HERE = Path(__file__).resolve().parent
PARENT = HERE.parent
sys.path.insert(0, str(HERE))
from membership import membership_diagnostics, map_source_support
from ubx_lineage import audit_source, csv_rows, POSITION_FIELDS, GNSS_FIELDS


def digest(data):
    return hashlib.sha256(data).hexdigest()


def checked_bytes(path, expected, consumed):
    data = Path(path).read_bytes()
    record = {'sha256': expected} if isinstance(expected, str) else expected
    if digest(data) != record['sha256'] or ('bytes' in record and len(data) != record['bytes']):
        raise ValueError(f'Changed pinned input: {path}')
    consumed[Path(path)] = digest(data)
    return data


def extract_sources(archive, records, expected_members):
    """Read verified archive buffers without extracting paths to the filesystem."""
    wanted = {r['member']: r for r in records if r['member'] is not None}
    if len(wanted) != sum(r['member'] is not None for r in records):
        raise ValueError('Duplicate raw source mapping')
    found, inventory = {}, []
    with tarfile.open(fileobj=io.BytesIO(archive), mode='r|gz') as bundle:
        for member in bundle:
            if member.isfile() and member.name.startswith('data/ubx_raw_') and member.name.endswith('.bin'):
                inventory.append({'member': member.name, 'bytes': member.size})
            if member.name not in wanted:
                continue
            if member.name in found or not member.isfile():
                raise ValueError('Duplicate or non-file raw archive member')
            data = bundle.extractfile(member).read()
            record = wanted[member.name]
            if len(data) != record['bytes'] or digest(data) != record['sha256']:
                raise ValueError(f'Raw archive member differs: {member.name}')
            found[member.name] = data
    if set(found) != set(wanted) or len(inventory) != expected_members:
        raise ValueError('Raw archive membership differs from the examined release')
    return found, inventory


def retained_rows(archive, reference):
    lines = gzip.decompress(archive).splitlines()
    if len(lines) != len(reference):
        raise ValueError('Retained audit lost or added reference rows')
    for line, source in zip(lines, reference):
        row = json.loads(line)
        if row['t_s'] != source['t_s']:
            raise ValueError('Retained audit changed reference epoch order')
        yield row


def write_json(path, value):
    path.write_text(json.dumps(value, indent=2, allow_nan=False) + '\n')


def write_rows(path, rows):
    data = ''.join(json.dumps(r, separators=(',', ':'), allow_nan=False)+'\n' for r in rows).encode()
    path.write_bytes(gzip.compress(data, mtime=0))


def source_hashes():
    return {str(p.relative_to(PARENT)): digest(p.read_bytes())
            for p in sorted([*HERE.glob('*.py'), *HERE.joinpath('tests').glob('*.py'),
                             HERE/'source_details.json'])}


def execute(datasets, raw_archive, output):
    output = Path(output)
    output.mkdir(parents=True, exist_ok=False)
    consumed = {}
    try:
        initial_sources = source_hashes()
        details = json.loads((HERE/'source_details.json').read_bytes())
        if details['schema'] != 'reference-road-qualification-sources-v1':
            raise ValueError('Unsupported source-details schema')
        if details['independent_membership_evidence']:
            raise ValueError('No independent annotation importer; do not promote diagnostic labels')
        retained = {name: checked_bytes(PARENT/name, expected, consumed)
                    for name, expected in details['retained_files'].items()}
        inputs = json.loads(retained['residuals/inputs.json'])
        names = [c['dataset'] for c in inputs['datasets']]
        if len(names) != 4 or names != [c['dataset'] for c in details['datasets']] or len(set(names)) != 4:
            raise ValueError('Require the unchanged four-recording cohort in source order')
        if inputs['upstream_revision'] != details['upstream_revision']:
            raise ValueError('Different upstream input revisions')
        evidence = PARENT/'residuals/evidence'
        evidence_manifest = json.loads(retained['residuals/evidence/manifest.json'])
        evidence_bytes = {name: checked_bytes(evidence/name, record, consumed)
                          for name, record in evidence_manifest['files'].items()}
        old_summary = json.loads(gzip.decompress(evidence_bytes['summary.json.gz']))
        if not old_summary['complete'] or not old_summary['qualification_passed']:
            raise ValueError('Retained residual execution is incomplete')
        graph = json.loads(checked_bytes(PARENT/'maps/road-graph.json', inputs['graph_sha256'], consumed))
        map_bytes = gzip.decompress(retained['maps/osm-roads.json.gz'])
        if digest(map_bytes) != json.loads(retained['maps/provenance.json'])['response_sha256']:
            raise ValueError('OSM response differs from frozen source metadata')
        map_support = map_source_support(graph, json.loads(map_bytes))
        windows = {c['dataset']: c['reference_windows_s'] for c in json.loads(retained['cases.json'])['cases']}
        archive = checked_bytes(raw_archive, details['raw_archive'], consumed)
        raw, inventory = extract_sources(archive, details['datasets'], details['raw_archive']['examined_bin_members'])
        del archive
        cases, intervals = [], []
        for case, original in zip(inputs['datasets'], details['datasets']):
            name = case['dataset']
            root = Path(datasets)/name
            manifest = json.loads(checked_bytes(root/'manifest.json', case['manifest'], consumed))
            if manifest['dataset_id'] != name:
                raise ValueError('Dataset identity differs from the fixed cohort')
            ref_bytes = checked_bytes(root/'reference_position.csv.gz', case['reference'], consumed)
            gnss_bytes = checked_bytes(root/'gnss.csv.gz', manifest['files']['gnss'], consumed)
            reference = csv_rows(ref_bytes, POSITION_FIELDS)
            gnss = csv_rows(gnss_bytes, GNSS_FIELDS)
            for key, rows in (('reference_position', reference), ('gnss', gnss)):
                if len(rows) != manifest['files'][key]['rows']:
                    raise ValueError('Exported row count differs from manifest')
            membership = membership_diagnostics(name, retained_rows(evidence_bytes[name+'.jsonl.gz'], reference), graph, windows[name])
            intervals.extend(membership.pop('review_intervals'))
            lineage = {'status': 'unresolved', 'reason': original.get('source_status'),
                       'matched_reference_rows': 0, 'matched_gnss_rows': 0}
            if original['member'] is not None:
                source, quality = audit_source(raw[original['member']], reference, gnss)
                if not source['reference_comparison']['matches'] or not source['gnss_comparison']['matches']:
                    raise ValueError(f'Raw-to-export reconstruction failed: {name}')
                source.update(raw_member=original['member'], status='numerically_reconstructed',
                              matched_reference_rows=len(reference), matched_gnss_rows=len(gnss))
                lineage = source
                quality_rows = []
                for stream, exported in (('reference', reference), ('gnss', gnss)):
                    for index, row in enumerate(quality[stream]):
                        quality_rows.append({'stream': stream, 'export_row_index': index,
                                             'export_t_s': exported[index]['t_s'], **row})
                write_rows(output/(name+'-receiver-fields.jsonl.gz'), quality_rows)
            cases.append({'dataset': name, 'reference_rows': len(reference), 'gnss_rows': len(gnss),
                          'source_lineage': lineage, 'reference_accuracy': 'unqualified',
                          'sensor_independence': 'not_established', 'independent_membership_rows': 0,
                          'unknown_membership_rows': len(reference), 'membership_diagnostics': membership})
            print(f'{name}: {len(reference)} reference rows; source {lineage["status"]}', flush=True)
        write_rows(output/'review-intervals.jsonl.gz', intervals)
        if source_hashes() != initial_sources:
            raise ValueError('Audit source changed during execution')
        for path, expected in consumed.items():
            with path.open('rb') as stream:
                if hashlib.file_digest(stream, 'sha256').hexdigest() != expected:
                    raise ValueError(f'Input changed during execution: {path}')
        summary = {'schema': 'reference-road-qualification-v1', 'complete': True,
                   'execution_verified': True, 'research_date': '2026-12-15', 'timezone': 'America/Toronto',
                   'qualification_scope': 'Verified execution and numerical source reconstruction; physical accuracy, independence and road membership remain separate',
                   'python': platform.python_version(), 'source_sha256': initial_sources,
                   'source_details': details, 'raw_archive_inventory': inventory,
                   'consumed_input_sha256': {str(p): h for p, h in consumed.items()},
                   'map_source_support': map_support, 'cases': cases,
                   'totals': {'reference_rows': sum(c['reference_rows'] for c in cases),
                              'reconstructed_reference_rows': sum(c['source_lineage']['matched_reference_rows'] for c in cases),
                              'reconstructed_gnss_rows': sum(c['source_lineage']['matched_gnss_rows'] for c in cases),
                              'independent_membership_rows': 0, 'review_intervals': len(intervals)}}
        write_json(output/'summary.json', summary)
        write_json(output/'manifest.json', {'files': {p.name: {'bytes': p.stat().st_size, 'sha256': digest(p.read_bytes())}
                                                     for p in sorted(output.iterdir()) if p.is_file()}})
        return summary
    except Exception as error:
        (output/'summary.json').unlink(missing_ok=True)
        write_json(output/'failure.json', {'complete': False, 'execution_verified': False,
                                          'error_type': type(error).__name__, 'message': str(error)})
        raise


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--datasets', type=Path, required=True)
    parser.add_argument('--raw-archive', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    execute(args.datasets, args.raw_archive, args.output)
