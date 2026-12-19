"""Full recording: Barefoot with the original Schmidt corridor at NHC updates."""
from __future__ import annotations

import argparse
from collections import Counter
import csv
import gzip
import importlib.util
import json
import math
import os
from pathlib import Path
import statistics
import subprocess

HERE = Path(__file__).resolve().parent
spec = importlib.util.spec_from_file_location(
    "lateral", HERE.parent / "centerline/latch/lateral_position/run.py"
)
lateral = importlib.util.module_from_spec(spec)
spec.loader.exec_module(lateral)


def continuity(track, baseline, origin):
    previous = None
    changes = []
    for t, lon, lat, _ in track["samples"]:
        if t not in baseline:
            continue
        base, _ = baseline[t]
        xy = lateral.position(lon, lat, origin)
        offset = [xy[i] - base[i] for i in range(2)]
        if previous and t - previous[0] < 0.2:
            changes.append(math.dist(previous[1], offset))
        previous = t, offset
    return {
        "adjacent_offset_changes_gt_1m": sum(value > 1. for value in changes),
        "max_adjacent_offset_change_m": max(changes, default=None),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for argument in ("build", "binary", "jar", "output"):
        parser.add_argument("--" + argument, type=Path, required=True)
    parser.add_argument("--full-state-gain", action="store_true", help="Use the original unrestricted Schmidt navigation gain")
    args = parser.parse_args()
    checkout, binary, jar, output = (p.resolve() for p in (args.build, args.binary, args.jar, args.output))
    patch = HERE / "schmidt-nhc.patch"
    if subprocess.check_output(["git", "diff"], cwd=checkout) != patch.read_bytes():
        raise ValueError("Evaluator patch differs")
    output.mkdir()
    classes = output / "classes"
    classes.mkdir()
    (classes / "barefoot-logback.xml").write_text('<configuration><root level="ERROR"/></configuration>')
    subprocess.run(["javac", "-cp", str(jar), "-d", str(classes), str(lateral.FUSION / "BarefootFusion.java")], check=True)
    graph_path = lateral.CURRENT / "maps/road-graph.json"
    graph = json.loads(graph_path.read_text())
    origin = graph["origin_lla_deg_m"]
    index = lateral.nearest.SegmentIndex(graph["edges"])
    trafalgar = lateral.nearest.SegmentIndex([edge for edge in graph["edges"] if edge["tags"].get("name") == "Trafalgar Road"])
    original = json.loads((lateral.FUSION / "map_view/evidence/summary.json").read_text())["full_run"]
    if lateral.sha(graph_path) != original["graph_sha256"]:
        raise ValueError("Frozen road graph differs")
    case = next(c for c in original["cases"] if c["dataset"] == lateral.DATASET and c["variant"] == "full")
    source = checkout / "web/datasets" / lateral.DATASET
    inputs = output / "inputs"
    if lateral.materialize_dataset(source, inputs, source / "manifest.json") != case["inputs"]:
        raise ValueError("Recording input hashes differ")
    with (inputs / "gnss.csv").open() as stream:
        fixes = [float(row["t_s"]) for row in csv.DictReader(stream)]
    acquisition_gaps = [(lo, hi) for lo, hi in zip(fixes, fixes[1:]) if hi - lo > 5.]
    config = {
        "schema": "road-benchmark-v1", "gnss_masks_s": [], "gnss_arrival_delay_s": 0.,
        "nhc_synchronized_schmidt": True, "lateral_position_only": not args.full_state_gain,
        "barefoot_classpath": os.pathsep.join(map(str, (classes, jar))),
    }
    sidecar = output / "barefoot.benchmark.json"
    sidecar.write_text(json.dumps(config))
    prefix = output / "barefoot"
    command = [binary, "--generic-replay-dir", inputs, "--profile-only", "--export-run", prefix,
               "--road-benchmark", sidecar, "--road-map", graph_path, "--road-mode", "assist"]
    print("Replaying Barefoot and independent baseline", flush=True)
    with prefix.with_suffix(".log").open("w") as log:
        process = subprocess.run(list(map(str, command)), stdout=log, stderr=subprocess.STDOUT)
    json_path, csv_path = prefix.with_suffix(".json"), prefix.with_suffix(".csv")
    if not json_path.is_file():
        raise RuntimeError(f"Replay failed before export: {prefix.with_suffix('.log')}")
    result = json.loads(json_path.read_text())
    lateral.validate_csv_export(csv_path, result)
    bits = lateral.baseline_hash(result["epochs"])
    if bits != case["arms"]["none"]["baseline_bits_sha256"]:
        raise ValueError("Independent baseline changed")
    tracks = []
    for arm, label in (("baseline", "Navigation baseline"), ("assisted", "Barefoot Schmidt aided")):
        clock = "published_at_s" if arm == "baseline" else "assisted_published_at_s"
        rows = [row for row in result["epochs"] if row.get(arm + "_state") and row.get(clock) is not None]
        samples = [[round(row[clock], 6), *lateral.lonlat(row[arm + "_state"][:3]), None]
                   for i, row in enumerate(rows) if i % 10 == 0 or i == len(rows) - 1]
        tracks.append(lateral.track_with_distance({"name": label, "samples": samples}, index, origin))
    baseline = {t: (lateral.position(lon, lat, origin), distance) for t, lon, lat, distance in tracks[0]["samples"]}
    pairs = lateral.paired(tracks[1], baseline, origin)
    complete = (process.returncode == 0 and not result.get("assisted_failure")
                and len(pairs) == len(baseline) == len(tracks[1]["samples"]))
    associations = result["associations"]
    accepted = set(result["settings"]["assisted_accepted_nhc_epochs_s"])
    applied = [r for r in associations if (r.get("update") or {}).get("status") == "Applied"]
    if any(r["epoch_s"] not in accepted or r.get("assisted_nhc_accepted") is not True for r in applied):
        raise ValueError("Map factor was applied outside an accepted NHC epoch")
    if any(r.get("source_shadow_epoch_s", r["epoch_s"]) > r["epoch_s"]
           or r["published_at_s"] > r["requested_at_s"] for r in applied):
        raise ValueError("Map update used future road association")
    cells = []
    for row in applied:
        candidate = next(c for c in row["candidates"] if c["edge_id"] == row["selected_edge_id"])
        cells.append(tuple(math.floor(value / 10.) for value in candidate["point_enu_m"]))
    if len(set(cells)) != len(applied):
        raise ValueError("A canonical map cell contributed more than once")
    steps = [row["update"]["position_step_m"] for row in applied]
    report = {
        "complete": complete, "dataset": lateral.DATASET, "graph_sha256": lateral.sha(graph_path),
        "binary_sha256": lateral.sha(binary), "jar_sha256": lateral.sha(jar),
        "patch_sha256": lateral.sha(patch), "runner_sha256": lateral.sha(Path(__file__)),
        "baseline_bits_sha256": bits, "full_json_sha256": lateral.sha(json_path),
        "road_epoch_rule": "accepted NHC rear-axle velocity block", "assist_from_s": None,
        "local_std_m": 1., "map_horizontal_sigma_m": graph["map_horizontal_sigma_m"],
        "cell_size_m": 10., "width_source": "frozen graph", "lateral_position_only": not args.full_state_gain, "accepted_nhc_epochs": len(accepted),
        "applied": len(applied), "unique_applied_cells": len(set(cells)),
        "applied_without_accepted_nhc": 0, "median_nhc_interval_s": statistics.median(b - a for a, b in zip(sorted(accepted), sorted(accepted)[1:])),
        "update_statuses": dict(Counter((r.get("update") or {}).get("status", "no factor") for r in associations)),
        "median_map_step_m": statistics.median(steps) if steps else None, "max_map_step_m": max(steps, default=None),
        "gnss_acquisition_gaps_s": acquisition_gaps,
        "applied_during_gnss_gaps": {f"{lo}-{hi}": sum(lo < r["epoch_s"] < hi for r in applied) for lo, hi in acquisition_gaps},
        "full": lateral.stats(pairs), "near_road": lateral.stats([row for row in pairs if row[1] <= 5]),
        "continuity": continuity(tracks[1], baseline, origin),
        "windows": {f"{lo}-{hi}": lateral.window(pairs, associations, lo, hi) for lo, hi in lateral.WINDOWS},
        "trafalgar": {f"{lo}-{hi}": [lateral.nearest.metrics(lateral.track_with_distance(t, trafalgar, origin)["samples"], (lo, hi)) for t in tracks]
                      for lo, hi in (lateral.WINDOWS[0], lateral.WINDOWS[2])},
        "failure": result.get("assisted_failure"), "last_aided_publication_s": tracks[1]["samples"][-1][0],
    }
    # Reuse the frozen map overlay from the previous full-recording comparison.
    previous_dir = HERE.parent / "centerline/latch/lateral_position/nhc_synchronized/evidence"
    payload = gzip.decompress((previous_dir / "comparison.json.gz").read_bytes())
    previous_summary = json.loads((previous_dir / "summary.json").read_text())
    if lateral.hashlib.sha256(payload).hexdigest() != previous_summary["comparison_sha256"]:
        raise ValueError("Prior map comparison differs")
    old = json.loads(payload)["cases"][0]
    if tracks[0]["samples"] != old["traces"][1]["samples"]:
        raise ValueError("Baseline display samples changed")
    view = {
        "dataset": lateral.DATASET + " · Barefoot Schmidt corridor at NHC", "mask": None,
        "traces": tracks, "roads": old["roads"],
        "metrics": [
            {**lateral.nearest.metrics(track["samples"]), "applied": 0 if i == 0 else len(applied),
             "partial": i == 1 and not complete}
            for i, track in enumerate(tracks)
        ],
        "status": "Nearest frozen road centerline distance. Shared 1.5 m map prior, finite corridor, accepted NHC updates."
                  + (" Full-state gain." if args.full_state_gain else " Lateral-position gain.")
                  + ("" if complete else " Barefoot replay incomplete."),
    }
    (output / "comparison.json").write_text(json.dumps({"cases": [view]}, separators=(",", ":"), allow_nan=False))
    report["comparison_sha256"] = lateral.sha(output / "comparison.json")
    (output / "summary.json").write_text(json.dumps(report, indent=2) + "\n")
    json_path.unlink()
    csv_path.unlink()
    print(json.dumps(report, indent=2), flush=True)
    if not complete:
        raise RuntimeError("The aided replay did not complete")


if __name__ == "__main__":
    main()
