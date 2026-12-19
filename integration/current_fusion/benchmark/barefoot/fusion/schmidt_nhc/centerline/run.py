"""Isolate shared Schmidt map uncertainty in the 1 m NHC centerline experiment."""
from __future__ import annotations

import argparse
from collections import Counter
import importlib.util
import json
import math
import os
from pathlib import Path
import statistics
import subprocess

HERE = Path(__file__).resolve().parent
spec = importlib.util.spec_from_file_location("abruptness", HERE.parent / "abruptness/analyze.py")
abruptness = importlib.util.module_from_spec(spec)
spec.loader.exec_module(abruptness)
lateral = abruptness.lateral


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for argument in ("build", "binary", "jar", "output"):
        parser.add_argument("--" + argument, type=Path, required=True)
    args = parser.parse_args()
    checkout, binary, jar, output = (p.resolve() for p in (args.build, args.binary, args.jar, args.output))
    patch = HERE / "continuous-schmidt.patch"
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
        raise ValueError("Frozen graph differs")
    original_case = next(c for c in original["cases"] if c["dataset"] == lateral.DATASET and c["variant"] == "full")
    source = checkout / "web/datasets" / lateral.DATASET
    inputs = output / "inputs"
    if lateral.materialize_dataset(source, inputs, source / "manifest.json") != original_case["inputs"]:
        raise ValueError("Recording inputs differ")
    previous_path = lateral.FUSION / "centerline/latch/lateral_position/nhc_synchronized/evidence"
    previous, previous_summary = abruptness.load_comparison(previous_path)
    baseline = next(t for t in previous["traces"] if t["name"].startswith("Navigation"))
    baseline_by_time = {t: (lateral.position(lon, lat, origin), distance) for t, lon, lat, distance in baseline["samples"]}
    exact = next(t for t in previous["traces"] if t["name"].startswith("Barefoot"))
    config = {
        "schema": "road-benchmark-v1", "gnss_masks_s": [], "gnss_arrival_delay_s": 0.,
        "nhc_synchronized_schmidt": True, "lateral_position_only": True,
        "continuous_centerline": True, "road_update_half_width_m": 0., "assist_from_s": 540.,
        "barefoot_classpath": os.pathsep.join(map(str, (classes, jar))),
    }
    sidecar = output / "barefoot.benchmark.json"
    sidecar.write_text(json.dumps(config))
    prefix = output / "barefoot"
    command = [binary, "--generic-replay-dir", inputs, "--profile-only", "--export-run", prefix,
               "--road-benchmark", sidecar, "--road-map", graph_path, "--road-mode", "assist"]
    print("Replaying Barefoot with continuous Schmidt centerline", flush=True)
    with prefix.with_suffix(".log").open("w") as log:
        process = subprocess.run(list(map(str, command)), stdout=log, stderr=subprocess.STDOUT)
    json_path, csv_path = prefix.with_suffix(".json"), prefix.with_suffix(".csv")
    if not json_path.is_file():
        raise RuntimeError(f"Replay failed before export: {prefix.with_suffix('.log')}")
    result = json.loads(json_path.read_text())
    lateral.validate_csv_export(csv_path, result)
    bits = lateral.baseline_hash(result["epochs"])
    if bits != original_case["arms"]["none"]["baseline_bits_sha256"]:
        raise ValueError("Independent baseline changed")
    settings = result["settings"]
    if settings["map_local_residual_variance_m2"] != 1. or settings["map_independent_spatial_cell_m"] is not None:
        raise ValueError("Incorrect local variance or repeated-cell policy")
    raw_baseline = result["epochs"]
    base_display = [[round(row["published_at_s"], 6), *lateral.lonlat(row["baseline_state"][:3])]
                    for i, row in enumerate(raw_baseline) if i % 10 == 0 or i == len(raw_baseline) - 1]
    if base_display != [r[:3] for r in baseline["samples"]]:
        raise ValueError("Baseline display samples differ")
    rows = [row for row in result["epochs"] if row.get("assisted_state") and row.get("assisted_published_at_s") is not None]
    new = lateral.track_with_distance({
        "name": "Barefoot Schmidt centerline",
        "samples": [[round(row["assisted_published_at_s"], 6), *lateral.lonlat(row["assisted_state"][:3]), None]
                    for i, row in enumerate(rows) if i % 10 == 0 or i == len(rows) - 1],
    }, index, origin)
    pairs = lateral.paired(new, baseline_by_time, origin)
    old_pairs = lateral.paired(exact, baseline_by_time, origin)
    complete = (process.returncode == 0 and not result.get("assisted_failure")
                and len(rows) == len(raw_baseline) and len(pairs) == len(baseline["samples"]))
    associations = result["associations"]
    accepted = set(settings["assisted_accepted_nhc_epochs_s"])
    applied = [row for row in associations if (row.get("update") or {}).get("status") == "Applied"]
    if any(row["epoch_s"] not in accepted or row.get("assisted_nhc_accepted") is not True for row in applied):
        raise ValueError("A road factor was applied outside an accepted NHC epoch")
    if any(row.get("source_shadow_epoch_s", row["epoch_s"]) > row["epoch_s"]
           or row["published_at_s"] > row["requested_at_s"] for row in applied):
        raise ValueError("Map update used future association")
    if any((row.get("update") or {}).get("status") == "DuplicateCell" for row in associations):
        raise ValueError("Repeated-cell restriction remains active")
    cells = []
    for row in applied:
        candidate = next(c for c in row["candidates"] if c["edge_id"] == row["selected_edge_id"])
        cells.append(tuple(math.floor(x / 10.) for x in candidate["point_enu_m"]))
    steps = [row["update"]["position_step_m"] for row in applied]
    tracks = [baseline, exact, new]
    common_times = {row[0] for row in pairs}
    common_exact = [row for row in old_pairs if row[0] in common_times]
    report = {
        "complete": complete, "dataset": lateral.DATASET, "assist_from_s": 540,
        "map_horizontal_sigma_m": graph["map_horizontal_sigma_m"], "local_std_m": 1.,
        "half_width_m": 0., "repeat_cells_allowed": True, "lateral_position_only": True,
        "graph_sha256": lateral.sha(graph_path), "binary_sha256": lateral.sha(binary),
        "jar_sha256": lateral.sha(jar), "patch_sha256": lateral.sha(patch),
        "runner_sha256": lateral.sha(Path(__file__)), "baseline_bits_sha256": bits,
        "full_json_sha256": lateral.sha(json_path), "failure": result.get("assisted_failure"),
        "accepted_nhc_epochs_after_540": sum(t >= 540 for t in accepted),
        "applied": len(applied), "unique_cells": len(set(cells)),
        "reused_cell_updates": len(cells) - len(set(cells)),
        "applied_without_accepted_nhc": 0,
        "update_statuses": dict(Counter((r.get("update") or {}).get("status", "no factor") for r in associations)),
        "map_step": abruptness.stats(steps), "full": lateral.stats(pairs),
        "full_exact_common": lateral.stats(common_exact),
        "near_road": lateral.stats([r for r in pairs if r[0] >= 540 and r[1] <= 5]),
        "near_road_exact_common": lateral.stats([r for r in common_exact if r[0] >= 540 and r[1] <= 5]),
        "windows": {f"{lo}-{hi}": lateral.window(pairs, associations, lo, hi) for lo, hi in lateral.WINDOWS},
        "trafalgar": {f"{lo}-{hi}": [lateral.nearest.metrics(lateral.track_with_distance(t, trafalgar, origin)["samples"], (lo, hi)) for t in tracks]
                      for lo, hi in (lateral.WINDOWS[0], lateral.WINDOWS[2])},
        "sampled_offset_after_540": abruptness.sampled_steps({"traces": [baseline, new]}, origin),
    }
    if complete:
        impulses, bins, impulse_summary = abruptness.full_rate(result, origin)
        events = abruptness.nhc_events(result, impulses, bins, graph)
        report["kinematic_impulse"] = impulse_summary
        report["geometry_events"] = abruptness.event_metrics(events)
        report["largest_map_steps"] = sorted(
            (e for e in events if e["map_step_m"] is not None),
            key=lambda e: e["map_step_m"], reverse=True,
        )[:10]
    # The native viewer assigns distinct map colors to the two named Barefoot tracks.
    view = {
        "dataset": lateral.DATASET + " · Barefoot continuous Schmidt centerline at NHC", "mask": None,
        "roads": previous["roads"],
        "traces": [baseline, {**exact, "name": "Barefoot exact centerline"}, {**new, "name": "Road-aided Barefoot Schmidt"}],
        "metrics": [
            {**lateral.nearest.metrics(t["samples"]), "applied": count, "partial": i == 2 and not complete}
            for i, (t, count) in enumerate(zip(tracks, (0, previous_summary["arms"]["barefoot"]["applied"], len(applied))))
        ],
        "status": "Nearest frozen road centerline distance. Same 1 m NHC factor, shared 1.5 m Schmidt map prior."
                  + ("" if complete else " Schmidt replay incomplete."),
    }
    comparison = output / "comparison.json"
    comparison.write_text(json.dumps({"cases": [view]}, separators=(",", ":"), allow_nan=False))
    report["comparison_sha256"] = lateral.sha(comparison)
    (output / "summary.json").write_text(json.dumps(report, indent=2) + "\n")
    json_path.unlink()
    csv_path.unlink()
    print(json.dumps(report, indent=2), flush=True)
    if not complete:
        raise RuntimeError("Schmidt aided replay did not complete")


if __name__ == "__main__":
    main()
