#!/usr/bin/env python3
"""Run the actual pinned Valhalla/Meili engine on observation-only inputs.

No trace is sent to a hosted matching service. Graph builds use the supplied
OSM PBF and upstream matcher defaults; evaluation truth is never loaded here.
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
import time

import valhalla


def sha256(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def local_graph(map_id, maps_dir, cache_dir):
    if Path(map_id).name != map_id:
        raise ValueError(f"Invalid map filename stem: {map_id!r}")
    source = (maps_dir / f"{map_id}.osm.pbf").resolve()
    source_hash = sha256(source)
    version = importlib.metadata.version("pyvalhalla")
    directory = cache_dir / f"{map_id}-{source_hash[:12]}-{version}"
    tiles = directory / "tiles"
    config_path = directory / "valhalla.json"
    provenance_path = directory / "provenance.json"
    if provenance_path.exists():
        provenance = json.loads(provenance_path.read_text())
        if provenance["returncode"] == 0 and provenance["input_pbf_sha256"] == source_hash:
            if provenance["config_sha256"] != sha256(config_path):
                raise RuntimeError("Cached Valhalla configuration changed")
            return config_path, provenance
        raise RuntimeError(f"Previous graph build failed: {directory / 'build.log'}")
    tiles.mkdir(parents=True, exist_ok=True)
    if any(tiles.iterdir()):
        raise RuntimeError(f"Incomplete graph cache: {directory}")
    config = valhalla.get_config(tile_extract="", tile_dir=tiles.resolve(), verbose=False)
    # These optional databases do not accompany the existing OSM snapshot.
    for key in ("admin", "timezone", "landmarks", "traffic_extract", "transit_dir", "transit_feeds_dir"):
        config["mjolnir"][key] = ""
    config["mjolnir"]["data_processing"]["use_admin_db"] = False
    config["mjolnir"]["keep_osm_node_ids"] = True
    config["mjolnir"]["keep_all_osm_node_ids"] = True
    config_path.write_text(json.dumps(config, indent=2) + "\n")
    executable = Path(valhalla.__file__).parent / "bin/valhalla_build_tiles"
    command = [str(executable), "--config", str(config_path.resolve()), "--concurrency", "2", str(source)]
    started = time.perf_counter()
    with (directory / "build.log").open("w") as log:
        result = subprocess.run(command, stdout=log, stderr=subprocess.STDOUT)
    provenance = dict(map_id=map_id, pyvalhalla_version=version,
        input_pbf=str(source), input_pbf_sha256=source_hash,
        config=str(config_path), config_sha256=sha256(config_path),
        builder_sha256=sha256(executable), command=command,
        returncode=result.returncode, build_elapsed_s=time.perf_counter()-started,
        optional_databases=dict(admin=False, timezone=False, elevation=False))
    provenance_path.write_text(json.dumps(provenance, indent=2) + "\n")
    if result.returncode:
        raise RuntimeError(f"Graph build failed: {directory / 'build.log'}")
    return config_path, provenance


def native_request(samples, accuracy_floor_m):
    return {"shape": [dict(lon=s["lon"], lat=s["lat"], time=s["t"],
                           accuracy=max(s["horizontal_accuracy_m"], accuracy_floor_m))
                      for s in samples], "costing": "auto", "shape_match": "map_snap"}


def unmatched(sample, reason):
    return dict(id=sample["id"], matched=False, reason=reason)


def normalize(sample, point, response):
    if not sample.get("map_available", True):
        return unmatched(sample, "map_unavailable")
    if point.get("type") not in ("matched", "interpolated"):
        return unmatched(sample, "native_unmatched")
    lon, lat = point.get("lon"), point.get("lat")
    if lon is None or lat is None or not (math.isfinite(lon) and math.isfinite(lat)):
        return unmatched(sample, "native_missing_coordinate")
    result = dict(id=sample["id"], matched=True, lon=lon, lat=lat, native_type=point["type"])
    index = point.get("edge_index")
    edges = response.get("edges", [])
    if isinstance(index, int) and 0 <= index < len(edges):
        edge = edges[index]
        if "id" in edge:
            result["edge_id"] = str(edge["id"])
        if "way_id" in edge:
            result["osm_way_id"] = edge["way_id"]
    for source, target in (("confidence_score", "confidence"),):
        if source in response:
            result[target] = response[source]
    if "distance_from_trace_point" in point:
        result["distance_to_input_m"] = point["distance_from_trace_point"]
    for flag in ("begin_route_discontinuity", "end_route_discontinuity"):
        if point.get(flag):
            result[flag] = True
    return result


def run_case(actor, case, regime, accuracy_floor_m):
    samples = case["samples"]
    output = dict(case_id=case["case_id"], regime=regime, points=[],
                  request_ms=[], request_ids=[], raw_scores=[], errors=[])

    def match(window, sample_id):
        request = native_request(window, accuracy_floor_m)
        started = time.perf_counter_ns()
        try:
            response = actor.trace_attributes(request)
        except Exception as error:
            output["request_ms"].append((time.perf_counter_ns()-started)/1e6)
            output["request_ids"].append(sample_id)
            output["raw_scores"].append(None)
            details = dict(id=sample_id, message=str(error), sample_count=len(window))
            for key in ("code", "http_code"):
                value = getattr(error, key, None)
                if value is not None:
                    details[key] = value
            output["errors"].append(details)
            return None
        output["request_ms"].append((time.perf_counter_ns()-started)/1e6)
        output["request_ids"].append(sample_id)
        output["raw_scores"].append(response.get("raw_score"))
        points = response.get("matched_points", [])
        if len(points) != len(window):
            output["errors"].append(dict(id=sample_id, message="Native point count differs from request",
                                         requested=len(window), returned=len(points)))
            return None
        return response

    if regime == "batch":
        response = match(samples, "whole_trace") if len(samples) >= 2 else None
        output["points"] = [normalize(s, response["matched_points"][i], response)
                            if response is not None else unmatched(s, "request_failed")
                            for i, s in enumerate(samples)]
        return output
    left = 0
    for index, sample in enumerate(samples):
        if regime == "causal_20s":
            while samples[left]["t"] < sample["t"]-20.0:
                left += 1
        if not sample.get("map_available", True):
            output["points"].append(unmatched(sample, "map_unavailable"))
            continue
        if index <= left:
            output["points"].append(unmatched(sample, "insufficient_points"))
            continue
        response = match(samples[left:index+1], sample["id"])
        output["points"].append(normalize(sample, response["matched_points"][-1], response)
                                if response is not None else unmatched(sample, "request_failed"))
    return output


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--inputs", type=Path, required=True)
    parser.add_argument("--maps", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--graph-cache", type=Path)
    parser.add_argument("--regimes", nargs="+", choices=("batch", "causal_20s", "causal_prefix"), default=["batch", "causal_20s"])
    parser.add_argument("--accuracy-floor-m", type=float, default=0.0)
    args = parser.parse_args()
    if args.output.exists():
        parser.error("Output exists; choose a new path to retain prior evidence")
    if not math.isfinite(args.accuracy_floor_m) or args.accuracy_floor_m < 0:
        parser.error("Accuracy floor must be finite and nonnegative")
    version = importlib.metadata.version("pyvalhalla")
    if version != "3.9.3":
        parser.error("This experiment pins pyvalhalla==3.9.3")
    manifest = json.loads(args.inputs.read_text())
    cache = (args.graph_cache or args.output.parent / "meili-graphs").resolve()
    actors, maps = {}, {}
    for map_id in sorted({case["map_id"] for case in manifest["cases"]}):
        config_path, provenance = local_graph(map_id, args.maps, cache)
        actors[map_id] = valhalla.Actor(str(config_path))
        maps[map_id] = dict(provenance=provenance, config=json.loads(config_path.read_text()))
        print(f"Ready: {map_id}", flush=True)
    result = dict(schema_version=1, engine="Valhalla/Meili", version=version,
        config=dict(inputs_sha256=sha256(args.inputs), adapter_sha256=sha256(__file__),
            upstream_commit="5c7f918e61306521d79cc4496d40c19c5305fa4b",
            costing="auto", shape_match="map_snap", regimes=args.regimes,
            accuracy_floor_m=args.accuracy_floor_m, causal_window_s=20,
            history_policy="causal_prefix uses every observation through current index; no future observations",
            horizontal_accuracy="same sqrt(max eigenvalue of map-free horizontal covariance), explicit optional floor",
            native_accuracy_semantics="uint32 metres; default 50 m candidate search dominates corpus; configured sigma_z=4.07 m",
            confidence_semantics="native path-relative score, not integrity probability; no confidence gate",
            map_availability="current unavailable points masked; prior observations retained",
            timing_scope="Actor call including Python JSON serialization/parsing; excludes graph/setup and normalization",
            python=platform.python_version(), platform=platform.platform(), maps=maps), cases=[])
    for case in manifest["cases"]:
        samples = case["samples"]
        if any(b["t"] <= a["t"] for a, b in zip(samples, samples[1:])):
            raise ValueError(f"Nonmonotonic input: {case['case_id']}")
        for regime in args.regimes:
            record = run_case(actors[case["map_id"]], case, regime, args.accuracy_floor_m)
            assert [p["id"] for p in record["points"]] == [s["id"] for s in samples]
            result["cases"].append(record)
            print(f"{case['case_id']} {regime}: {sum(p['matched'] for p in record['points'])}/{len(samples)}; errors={len(record['errors'])}", flush=True)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    temporary = args.output.with_suffix(args.output.suffix+".tmp")
    temporary.write_text(json.dumps(result, separators=(",", ":"), allow_nan=False)+"\n")
    temporary.replace(args.output)


if __name__ == "__main__":
    main()
