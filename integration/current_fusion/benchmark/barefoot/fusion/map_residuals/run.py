"""Export the full map-free navigation residual history with causal Barefoot picks."""
from __future__ import annotations

import argparse
from bisect import bisect_right
import csv
import gzip
import importlib.util
import hashlib
import json
import math
import os
from pathlib import Path
import re
import subprocess
import struct
import time
import sys

HERE = Path(__file__).resolve().parent
FUSION = HERE.parent
CURRENT = FUSION.parents[2]
BENCHMARK = CURRENT / "benchmark"
sys.path.insert(0, str(CURRENT))
import evaluate
from evaluate import sha256 as digest

spec = importlib.util.spec_from_file_location("nearest", FUSION / "nearest_road/evaluate.py")
nearest = importlib.util.module_from_spec(spec)
spec.loader.exec_module(nearest)

PHONE = "ios-mixed-road-drive-001"


def replay(binary, inputs, graph_path, config, prefix):
    sidecar = prefix.with_suffix(".benchmark.json")
    sidecar.write_text(json.dumps(config, indent=2)+"\n")
    command = [binary, "--generic-replay-dir", inputs, "--profile-only", "--export-run", prefix,
               "--road-benchmark", sidecar]
    if graph_path is not None:
        command += ["--road-map", graph_path, "--road-mode", "observe"]
    log_path = prefix.with_suffix(".log")
    started = time.perf_counter()
    command = list(map(str, command))
    with log_path.open("w") as log:
        process = subprocess.run(command, stdout=log, stderr=subprocess.STDOUT)
    execution = {"command": command, "returncode": process.returncode,
                 "wall_seconds": time.perf_counter() - started}
    if process.returncode:
        execution["failure"] = log_path.read_text(errors="replace")[-3000:]
    if execution["returncode"]:
        return None, execution
    result = json.loads(prefix.with_suffix(".json").read_text())
    if result["display_reduced"] or result.get("association_failure") or result.get("assisted_failure"):
        raise ValueError(f"Invalid full-resolution export: {prefix}")
    expected_mode = "none" if graph_path is None else "observe"
    if result["mode"] != expected_mode or any(r["assisted_state"] is not None for r in result["epochs"]):
        raise ValueError("Map feedback unexpectedly enabled")
    if any(r["update"] is not None or r.get("requested_at_s") is not None for r in result["associations"]):
        raise ValueError("Unexpected map factor in observe-only run")
    evaluate.validate_csv_export(prefix.with_suffix(".csv"), result)
    execution["full_json_sha256"] = digest(prefix.with_suffix(".json"))
    prefix.with_suffix(".json").unlink()
    prefix.with_suffix(".csv").unlink()
    return result, execution


def baseline_bits(result):
    hashed = hashlib.sha256()
    for row in result["epochs"]:
        values = [row["epoch_s"], row["published_at_s"], *row["baseline_state"]]
        hashed.update(struct.pack("<" + "d" * len(values), *values))
    return hashed.hexdigest()


def receiver_times(inputs):
    with (inputs / "gnss.csv").open() as stream:
        return [float(r["t_s"]) for r in csv.DictReader(stream)]


def compact_rows(result, edges, index, origin, receiver):
    states = {row["epoch_s"]: row for row in result["epochs"]}
    lat, lon = map(math.radians, origin[:2])
    basis = ((-math.sin(lon), math.cos(lon), 0.),
             (-math.sin(lat)*math.cos(lon), -math.sin(lat)*math.sin(lon), math.cos(lat)))
    for sample in result["associations"]:
        epoch = sample["epoch_s"]
        state = states[epoch]
        assert sample["published_at_s"] == state["published_at_s"]
        en = sample["baseline_position_enu_m"]
        velocity = [sum(state["baseline_state"][3+i]*a[i] for i in range(3)) for a in basis]
        speed = math.hypot(*velocity)
        raw = sample["barefoot"]
        raw_edge = raw["selected_edge_id"]
        admitted = sample["selected_edge_id"]
        if admitted is not None and admitted != raw_edge:
            raise ValueError("Admission altered Barefoot identity")
        i = bisect_right(receiver, epoch)
        row = {"epoch_s": epoch, "published_s": sample["published_at_s"], "position_en_m": en,
               "speed_mps": speed, "gnss_age_s": epoch - receiver[i-1] if i else None,
               "nearest_road_m": index.distance(*en), "raw_edge_id": raw_edge, "admitted": admitted is not None,
               "candidate_count": raw["candidate_count"], "reason": sample["reason"]}
        if raw_edge is not None:
            c = next(c for c in sample["candidates"] if c["edge_id"] == raw_edge)
            edge = edges[raw_edge]
            a, b = c["segment_enu_m"]
            t = c["tangent_enu"]
            n = [-t[1], t[0]]
            displacement = [en[j] - a[j] for j in range(2)]
            residual = sum(displacement[j]*n[j] for j in range(2))
            station = sum(displacement[j]*t[j] for j in range(2))
            finite = 0. <= station <= math.dist(a, b)
            covariance = sample["baseline_position_covariance_enu_m2"]
            sigma2 = sum(n[j]*covariance[j][k]*n[k] for j in range(2) for k in range(2))
            if not math.isclose(residual, c["cross_track_m"], abs_tol=1e-8) or sigma2 < 0.:
                raise ValueError("Invalid geometry or navigation covariance")
            distance = math.dist(c["point_enu_m"], en)
            if admitted and (not finite and min(abs(station), abs(station-math.dist(a,b))) > 1e-7):
                raise ValueError("Admitted projection lacks finite support")
            row.update(way_id=edge["source_way_id"], direction=edge["direction"], road_name=edge["tags"].get("name"),
                       segment_en_m=[a,b], tangent_en=t, projection_en_m=c["point_enu_m"],
                       residual_m=residual, selected_distance_m=distance, finite_support=finite,
                       heading_difference_rad=c["heading_difference_rad"], nav_lateral_sigma_m=math.sqrt(sigma2),
                       half_width_m=c["half_width_m"])
        yield row


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for arg in ("build", "binary", "jar", "output"):
        parser.add_argument("--" + arg, type=Path, required=True)
    args = parser.parse_args()
    checkout, binary, jar, output = (p.resolve() for p in (args.build, args.binary, args.jar, args.output))
    patch = FUSION / "road-barefoot.patch"
    if subprocess.check_output(["git", "diff"], cwd=checkout) != patch.read_bytes():
        raise ValueError("Barefoot observe-only evaluator patch differs")
    output.mkdir()
    classes = output / "classes"
    classes.mkdir()
    (classes / "barefoot-logback.xml").write_text('<configuration><root level="ERROR"/></configuration>')
    subprocess.run(["javac", "-cp", str(jar), "-d", str(classes), str(FUSION / "BarefootFusion.java")], check=True)
    graph_path = CURRENT / "maps/road-graph.json"
    original = json.loads((FUSION / "map_view/evidence/summary.json").read_text())["full_run"]
    if digest(graph_path) != original["graph_sha256"]:
        raise ValueError("Frozen road map changed")
    graph = json.loads(graph_path.read_text())
    edges = {e["id"]: e for e in graph["edges"]}
    index = nearest.SegmentIndex(graph["edges"])
    cases = [c for c in original["cases"] if c["variant"] == "full"]
    report = {"source": json.loads((checkout / "benchmark-build.json").read_text()),
              "evaluator_patch_sha256": digest(patch), "binary_sha256": digest(binary), "jar_sha256": digest(jar),
              "adapter_sha256": digest(FUSION / "BarefootFusion.java"), "graph_sha256": digest(graph_path),
              "runner_sha256": digest(Path(__file__)), "settings": {"mode": "observe", "sigma_m": 5., "radius_m": 40.},
              "cases": []}
    for case in cases:
        name = case["dataset"]
        print(name, flush=True)
        directory = output / name
        directory.mkdir()
        source = checkout / "web/datasets" / name
        inputs = directory / "inputs"
        pin = evaluate.materialize_dataset(source, inputs, source / "manifest.json")
        if pin != case["inputs"]:
            raise ValueError(f"Recording changed: {name}")
        receiver = receiver_times(inputs)
        config = {"schema": "road-benchmark-v1", "gnss_masks_s": [], "gnss_arrival_delay_s": 0.,
                  "barefoot_classpath": os.pathsep.join(map(str, (classes, jar)))}
        record = {"dataset": name, "inputs": pin, "input_end_s": json.loads((source/"manifest.json").read_text())["files"]["imu"]["last_t_s"],
                  "attempts": [], "excluded_late_gnss_s": []}
        report["cases"].append(record)
        result, attempt = replay(binary, inputs, graph_path, config, directory/"observe")
        record["attempts"].append(attempt)
        while result is None and name == PHONE:
            # Rejected GNSS packets leave the initialized navigation state untouched.
            # The batch replay aborts on a rejection, so exclude only individually
            # observed late packets and replay every other input from the beginning.
            match = re.search(r"navigation rejected GNSS fix at ([0-9.]+) s: ObservationTooLate", attempt["failure"])
            if match is None:
                raise ValueError(attempt["failure"])
            timestamp = float(match[1])
            hits = [t for t in receiver if abs(t - timestamp) < 1e-7]
            if len(hits) != 1:
                raise ValueError("Late GNSS fixture is ambiguous")
            rejected = hits[0]
            exclusions = record["excluded_late_gnss_s"]
            if exclusions and rejected <= exclusions[-1]:
                raise ValueError("Late GNSS rejection did not progress")
            exclusions.append(rejected)
            print(f"  receiver rejected GNSS at {rejected:.9f} s", flush=True)
            config["gnss_masks_s"] = [[t-1e-7, t+1e-7] for t in exclusions]
            result, attempt = replay(binary, inputs, graph_path, config, directory/f"observe-reject-late-{len(exclusions)}")
            record["attempts"].append(attempt)
        if result is not None and record["excluded_late_gnss_s"]:
            exclusions = record["excluded_late_gnss_s"]
            cutoff = exclusions[0] - 1e-6
            control = {"schema": "road-benchmark-v1", "until_s": cutoff, "gnss_masks_s": [], "gnss_arrival_delay_s": 0.}
            prefix, execution = replay(binary, inputs, None, control, directory/"unmodified-prefix")
            assert prefix is not None, execution
            expected = [r for r in result["epochs"] if r["published_at_s"] <= cutoff]
            if baseline_bits(prefix) != baseline_bits({"epochs": expected}):
                raise ValueError("Late-packet exclusion changed the earlier baseline")
            record["prefix_verification"] = {"last_publication_s": prefix["epochs"][-1]["published_at_s"],
                                              "epochs": len(expected), "sha256": baseline_bits(prefix)}
            receiver = [t for t in receiver if t not in exclusions]
        if result is None:
            record["complete"] = False
            (output/"manifest.json").write_text(json.dumps(report, indent=2)+"\n")
            print(attempt["failure"], flush=True)
            continue
        bits = baseline_bits(result)
        expected = case["arms"].get("none", {}).get("baseline_bits_sha256")
        if expected and bits != expected:
            raise ValueError("Map observation changed the independent navigation baseline")
        epochs = result["epochs"]
        rows = result["associations"]
        if not rows or record["input_end_s"] - epochs[-1]["published_at_s"] > .5:
            raise ValueError("Incomplete input coverage")
        archive = output / f"{name}.jsonl.gz"
        with archive.open("wb") as stream, gzip.GzipFile(filename="", fileobj=stream, mode="wb", mtime=0) as compressed:
            for row in compact_rows(result, edges, index, graph["origin_lla_deg_m"], receiver):
                compressed.write((json.dumps(row, separators=(",", ":"), allow_nan=False)+"\n").encode())
        record.update(complete=True, epochs=len(epochs), association_epochs=len(rows),
                      first_epoch_s=epochs[0]["epoch_s"], last_epoch_s=epochs[-1]["epoch_s"],
                      last_publication_s=epochs[-1]["published_at_s"], baseline_bits_sha256=bits,
                      baseline_verified=expected is not None, rows_sha256=digest(archive))
        (output/"manifest.json").write_text(json.dumps(report, indent=2)+"\n")
        print(f"{len(epochs)} navigation and {len(rows)} association epochs", flush=True)
    if not all(c["complete"] for c in report["cases"]):
        raise SystemExit(1)


if __name__ == "__main__":
    main()
