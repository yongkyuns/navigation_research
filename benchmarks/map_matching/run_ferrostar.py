"""Execute the actual pinned Ferrostar snap component with a supplied route.

The route is an additional prior. This is ungated geometric snapping, not a
test of the SDK's route-deviation, step-advance or rerouting state machine.
"""
from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path
import subprocess

REVISION = '689d77d25b7266f007b367f25bc6fa1252b77ef0'


def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def run(manifest, binary, output):
    inputs = json.loads(manifest.read_text())
    # Deliberately restrict the native payload to observations and supplied plan.
    cases = [dict(case_id=c['case_id'], route=c.get('route'), samples=[
        {k:p[k] for k in ('id','t','lon','lat','horizontal_accuracy_m','map_available')}
        for p in c['samples']]) for c in inputs['cases']]
    process = subprocess.run([str(binary.resolve())],
        input=json.dumps(dict(cases=cases), allow_nan=False),
        text=True, capture_output=True, check=True)
    result = json.loads(process.stdout)
    if [c['case_id'] for c in result['cases']] != [c['case_id'] for c in cases]:
        raise AssertionError('Native case ordering changed')
    for source, returned in zip(cases, result['cases']):
        if [p['id'] for p in source['samples']] != [p['id'] for p in returned['points']]:
            raise AssertionError('Native point IDs/order changed')
        if source['route'] is None and returned.get('status') != 'not_applicable':
            raise AssertionError('Missing plan was silently invented')
        if any(p['matched'] and not s['map_available'] for s,p in zip(source['samples'], returned['points'])):
            raise AssertionError('Unavailable map produced a published snap')
    result.update(schema_version=1, engine='Ferrostar route snapping component', version='0.60.0',
        config=dict(upstream_revision=REVISION, inputs_sha256=digest(manifest),
            driver_binary_sha256=digest(binary), wrapper_source_sha256=digest(__file__),
            algorithm='ferrostar::algorithms::snap_user_location_to_line',
            information_regime='supplied planned route; additional prior',
            causal=True, planned_route_available_in_advance=True,
            lookahead_observations=False, snap_gating='none; component only',
            request_ms_scope='individual native function call; excludes JSON and process startup',
            uncertainty_output='none; matched is component invocation, not calibrated confidence',
            filter_feedback=False))
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(result, separators=(',', ':'), allow_nan=False)+'\n')
    print(f"Ferrostar: {len(cases)} cases, {sum(len(c['samples']) for c in cases)} positions")


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--manifest', type=Path, required=True)
    ap.add_argument('--binary', type=Path, required=True)
    ap.add_argument('--output', type=Path, required=True)
    args=ap.parse_args(); run(args.manifest,args.binary,args.output)
