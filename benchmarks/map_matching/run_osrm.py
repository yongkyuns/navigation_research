#!/usr/bin/env python3
"""Run the actual pinned OSRM Match engine on shared observation-only inputs.

The official wheel contains native graph builders and the stock car profile.
No matching algorithm is reimplemented and no traces are uploaded to a service.
"""
from __future__ import annotations

import argparse
import hashlib
import importlib.metadata
import json
import math
from pathlib import Path
import platform
import subprocess
import sys
import time

import osrm


def sha256(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def native_to_python(value):
    if isinstance(value, osrm.Object):
        return {key: native_to_python(value[key]) for key in value}
    if isinstance(value, osrm.Array):
        return [native_to_python(item) for item in value]
    return value


def prepare_map(map_path, cache_dir, threads, version):
    profile_dir = Path(osrm.__file__).resolve().parent / "share/profiles"
    profile = profile_dir / "car.lua"
    provenance = dict(input_path=str(map_path.resolve()), input_sha256=sha256(map_path),
        osrm_version=version, algorithm="MLD", profile="stock car.lua bundled with osrm-bindings",
        profile_sha256=sha256(profile), threads=threads,
        profile_files_sha256={str(p.relative_to(profile_dir)):sha256(p) for p in sorted(profile_dir.rglob("*.lua"))})
    key = hashlib.sha256(json.dumps(provenance, sort_keys=True).encode()).hexdigest()[:16]
    destination = cache_dir / f"{map_path.stem}-{key}"
    destination.mkdir(parents=True, exist_ok=True)
    base = destination / "graph.osrm"
    manifest = destination / "provenance.json"
    if manifest.exists():
        stored = json.loads(manifest.read_text())
        if all((destination / name).exists() for name in stored["generated_files"]):
            return base, stored
    commands = [
        [sys.executable,"-m","osrm","extract",str(map_path.resolve()),"-p",str(profile),"-o",str(base),"-t",str(threads)],
        [sys.executable,"-m","osrm","partition",str(base),"-t",str(threads)],
        [sys.executable,"-m","osrm","customize",str(base),"-t",str(threads)],
    ]
    started = time.perf_counter()
    for command in commands:
        log_path = destination / f"{command[3]}.log"
        with log_path.open("w") as log:
            result = subprocess.run(command, stdout=log, stderr=subprocess.STDOUT)
        if result.returncode:
            raise RuntimeError(f"OSRM graph build failed: {log_path}")
    provenance.update(commands=commands, preprocessing_seconds=time.perf_counter()-started,
                      generated_files=sorted(p.name for p in destination.glob("graph.osrm*")))
    manifest.write_text(json.dumps(provenance, indent=2)+"\n")
    return base, provenance


def query(engine, samples, origin_t, accuracy_floor_m):
    parameters = osrm.MatchParameters(
        coordinates=[(float(s["lon"]),float(s["lat"])) for s in samples],
        timestamps=[int(math.floor(float(s["t"])-origin_t+0.5)) for s in samples],
        radiuses=[max(float(s["horizontal_accuracy_m"]),accuracy_floor_m) for s in samples],
        gaps="split", tidy=False, steps=False, overview="false", generate_hints=False)
    started = time.perf_counter_ns()
    try:
        native_result = engine.Match(parameters)
    except RuntimeError as error:
        return None,(time.perf_counter_ns()-started)/1e6,str(error)
    elapsed = (time.perf_counter_ns()-started)/1e6
    result = native_to_python(native_result)
    if result.get("code") != "Ok":
        return None,elapsed,f"{result.get('code')}: {result.get('message','')}"
    if len(result.get("tracepoints",[])) != len(samples):
        raise AssertionError("OSRM point count differs from input")
    return result,elapsed,None


def point_from_result(sample, result, index):
    point = dict(id=sample["id"],matched=False)
    if not sample.get("map_available",True) or result is None:
        return point
    tracepoint = result["tracepoints"][index]
    if tracepoint is None:
        return point
    matching = result["matchings"][int(tracepoint["matchings_index"])]
    point.update(matched=True,lon=tracepoint["location"][0],lat=tracepoint["location"][1],
        confidence=matching["confidence"],distance_to_input_m=tracepoint["distance"],
        alternatives_count=tracepoint["alternatives_count"])
    return point


def run_case(engine, case, regime, accuracy_floor_m):
    samples = case["samples"]
    output = dict(case_id=case["case_id"],regime=regime,points=[],request_ms=[],errors=[])
    if not samples:
        return output
    origin_t = float(samples[0]["t"])
    if regime == "batch":
        result = None
        if len(samples) >= 2:
            result,elapsed,error = query(engine,samples,origin_t,accuracy_floor_m)
            output["request_ms"].append(elapsed)
            if error:
                output["errors"].append(dict(request="whole_trace",error=error))
        output["points"] = [point_from_result(s,result,i) for i,s in enumerate(samples)]
        return output
    left = 0
    for index,sample in enumerate(samples):
        if regime == "causal_20s":
            while samples[left]["t"] < sample["t"]-20.0:
                left += 1
        result = None
        if sample.get("map_available",True) and index > left:
            result,elapsed,error = query(engine,samples[left:index+1],origin_t,accuracy_floor_m)
            output["request_ms"].append(elapsed)
            if error:
                output["errors"].append(dict(id=sample["id"],error=error))
        output["points"].append(point_from_result(sample,result,index-left))
    return output


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--inputs",type=Path,required=True)
    parser.add_argument("--maps",type=Path,required=True)
    parser.add_argument("--output",type=Path,required=True)
    parser.add_argument("--cache-dir",type=Path)
    parser.add_argument("--threads",type=int,default=2)
    parser.add_argument("--regimes",nargs="+",choices=("batch","causal_20s","causal_prefix"),default=["batch","causal_20s"])
    parser.add_argument("--accuracy-floor-m",type=float,default=0.0)
    args = parser.parse_args()
    if args.output.exists():
        parser.error("Output exists; choose a new path to retain prior evidence")
    if not math.isfinite(args.accuracy_floor_m) or args.accuracy_floor_m < 0:
        parser.error("Accuracy floor must be finite and nonnegative")
    version = importlib.metadata.version("osrm-bindings")
    if version != "26.10.0":
        parser.error("This experiment pins osrm-bindings==26.10.0")
    manifest = json.loads(args.inputs.read_text())
    cache = (args.cache_dir or args.output.parent / "osrm-graphs").resolve()
    engines,maps = {},{}
    for map_id in sorted({case["map_id"] for case in manifest["cases"]}):
        if Path(map_id).name != map_id:
            raise ValueError("Map ID must be a filename stem")
        base,provenance = prepare_map(args.maps/f"{map_id}.osm",cache,args.threads,version)
        engines[map_id] = osrm.OSRM(storage_config=str(base),algorithm="MLD",
                                   use_shared_memory=False,max_locations_map_matching=10000)
        maps[map_id] = provenance
        print(f"Ready: {map_id}",flush=True)
    result = dict(schema_version=1,engine="OSRM Match",version=version,
        config=dict(inputs_sha256=sha256(args.inputs),adapter_sha256=sha256(__file__),
            upstream_commit="26a73bd16dd0fba18dc4adc92b5c022bcc40cabe",package="osrm-bindings",
            algorithm="MLD",profile="stock car.lua",gaps="split",tidy=False,
            max_locations_map_matching=10000,radiuses="map-free horizontal sigma with explicit optional minimum",
            accuracy_floor_m=args.accuracy_floor_m,timestamps="whole seconds rounded relative to case origin",
            regimes=args.regimes,causal_20s_window_seconds=20,
            causal_prefix_history="every observation through current index",future_observations_in_causal=False,
            map_unavailable_policy="current output masked; prior observations remain valid context",
            confidence_acceptance_threshold=None,confidence_semantics="native score, not covariance or integrity bound",
            request_ms_scope="native Match call; excludes parameter construction and output normalization",
            python=platform.python_version(),platform=platform.platform(),maps=maps),cases=[])
    for case in manifest["cases"]:
        samples = case["samples"]
        if samples:
            origin = samples[0]["t"]
            stamps = [int(math.floor(s["t"]-origin+0.5)) for s in samples]
            if any(b <= a for a,b in zip(stamps,stamps[1:])):
                raise ValueError(f"Rounded timestamps collide: {case['case_id']}")
        for regime in args.regimes:
            record = run_case(engines[case["map_id"]],case,regime,args.accuracy_floor_m)
            assert [p["id"] for p in record["points"]] == [s["id"] for s in samples]
            result["cases"].append(record)
            print(f"{case['case_id']} {regime}: {sum(p['matched'] for p in record['points'])}/{len(samples)}; errors={len(record['errors'])}",flush=True)
    args.output.parent.mkdir(parents=True,exist_ok=True)
    temporary = args.output.with_suffix(args.output.suffix+".tmp")
    temporary.write_text(json.dumps(result,separators=(",",":"),allow_nan=False)+"\n")
    temporary.replace(args.output)


if __name__ == "__main__":
    main()
