"""Replay the lateral-only map factor at accepted GNSS position updates."""
from __future__ import annotations

import argparse
import gzip
import importlib.util
import json
import math
import os
from pathlib import Path
import statistics
import subprocess

HERE = Path(__file__).resolve().parent
spec = importlib.util.spec_from_file_location("lateral", HERE.parent / "run.py")
lateral = importlib.util.module_from_spec(spec)
spec.loader.exec_module(lateral)


def continuity(track, baseline, origin):
    previous = None
    changes = []
    worse = []
    for t, lon, lat, distance in track["samples"]:
        if t < 540 or t not in baseline:
            continue
        base_xy, base_distance = baseline[t]
        xy = lateral.position(lon, lat, origin)
        offset = [xy[i] - base_xy[i] for i in range(2)]
        if previous and t - previous[0] < 0.2:
            changes.append(math.dist(offset, previous[1]))
        previous = t, offset
        worse.append(distance - base_distance > 0.1)
    return {
        "samples": len(worse),
        "offset_changes_gt_1m": sum(value > 1. for value in changes),
        "max_offset_change_m": max(changes),
        "farther_from_road_gt_0_1m_fraction": statistics.mean(worse),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for argument in ("build", "binary", "jar", "output"):
        parser.add_argument("--" + argument, type=Path, required=True)
    args = parser.parse_args()
    checkout, binary, jar, output = (p.resolve() for p in (args.build, args.binary, args.jar, args.output))
    patch = HERE / "gnss-synchronized.patch"
    if subprocess.check_output(["git", "diff"], cwd=checkout) != patch.read_bytes():
        raise ValueError("Evaluator patch differs")
    output.mkdir()
    classes = output / "classes"
    classes.mkdir()
    (classes / "barefoot-logback.xml").write_text('<configuration><root level="ERROR"/></configuration>')
    subprocess.run(["javac", "-cp", str(jar), "-d", str(classes), str(lateral.FUSION / "BarefootFusion.java")], check=True)
    classpath = os.pathsep.join(map(str, (classes, jar)))
    graph_path = lateral.CURRENT / "maps/road-graph.json"
    graph = json.loads(graph_path.read_text())
    origin = graph["origin_lla_deg_m"]
    index = lateral.nearest.SegmentIndex(graph["edges"])
    trafalgar = lateral.nearest.SegmentIndex([edge for edge in graph["edges"] if edge["tags"].get("name") == "Trafalgar Road"])
    original = json.loads((lateral.FUSION / "map_view/evidence/summary.json").read_text())["full_run"]
    if lateral.sha(graph_path) != original["graph_sha256"]:
        raise ValueError("Frozen road graph differs")
    original_case = next(case for case in original["cases"] if case["dataset"] == lateral.DATASET and case["variant"] == "full")
    source = checkout / "web/datasets" / lateral.DATASET
    inputs = output / "inputs"
    if lateral.materialize_dataset(source, inputs, source / "manifest.json") != original_case["inputs"]:
        raise ValueError("Recording input hashes differ")
    prior_dir = HERE.parent / "evidence"
    archive = prior_dir / "comparison.json.gz"
    payload = gzip.decompress(archive.read_bytes())
    previous_summary = json.loads((prior_dir / "summary.json").read_text())
    if lateral.hashlib.sha256(payload).hexdigest() != previous_summary["comparison_sha256"]:
        raise ValueError("Prior lateral-only comparison differs")
    previous = json.loads(payload)["cases"][0]
    base_track = previous["traces"][1]
    baseline = {t: (lateral.position(lon, lat, origin), distance) for t, lon, lat, distance in base_track["samples"]}
    view = {
        **previous, "dataset": lateral.DATASET + " · 1 m GNSS-synchronized lateral", "focus": [540, 650],
        "traces": previous["traces"][:2], "metrics": previous["metrics"][:1],
        "status": "Nearest frozen road distance. Lateral-only 1 m road factor at accepted GNSS position updates.",
    }
    report = {
        "complete": False, "dataset": lateral.DATASET, "assist_from_s": 540,
        "road_local_std_m": 1., "map_standard_deviation_m": 0.,
        "road_epoch_rule": "accepted GNSS position block in same filter aperture",
        "graph_sha256": lateral.sha(graph_path), "binary_sha256": lateral.sha(binary),
        "jar_sha256": lateral.sha(jar), "patch_sha256": lateral.sha(patch),
        "runner_sha256": lateral.sha(Path(__file__)), "previous_archive_sha256": lateral.sha(archive),
        "arms": {},
    }
    config = {
        "schema": "road-benchmark-v1", "gnss_masks_s": [], "gnss_arrival_delay_s": 0.,
        "road_update_half_width_m": 0., "continuous_centerline": True,
        "lateral_position_only": True, "gnss_synchronized_lateral": True, "assist_from_s": 540.,
    }
    for i, arm in enumerate(("native", "barefoot"), 2):
        print("Replaying", arm, flush=True)
        sidecar_config = dict(config)
        if arm == "barefoot":
            sidecar_config["barefoot_classpath"] = classpath
        prefix = output / arm
        sidecar = prefix.with_suffix(".benchmark.json")
        sidecar.write_text(json.dumps(sidecar_config))
        command = [binary, "--generic-replay-dir", inputs, "--profile-only", "--export-run", prefix,
                   "--road-benchmark", sidecar, "--road-map", graph_path, "--road-mode", "assist"]
        with prefix.with_suffix(".log").open("w") as log:
            subprocess.run(list(map(str, command)), stdout=log, stderr=subprocess.STDOUT, check=True)
        json_path, csv_path = prefix.with_suffix(".json"), prefix.with_suffix(".csv")
        result = json.loads(json_path.read_text())
        lateral.validate_csv_export(csv_path, result)
        epochs = result["epochs"]
        bits = lateral.baseline_hash(epochs)
        if bits != original_case["arms"]["none"]["baseline_bits_sha256"]:
            raise ValueError("Independent baseline changed")
        if not all(row.get("assisted_state") and row.get("assisted_published_at_s") is not None for row in epochs):
            raise ValueError("Missing aided navigation outputs")
        rows = [row for j, row in enumerate(epochs) if j % 10 == 0 or j == len(epochs) - 1]
        track = lateral.track_with_distance({
            "name": "Road-aided native" if arm == "native" else "Barefoot aided",
            "samples": [[round(row["assisted_published_at_s"], 6), *lateral.lonlat(row["assisted_state"][:3]), None] for row in rows],
        }, index, origin)
        pairs = lateral.paired(track, baseline, origin)
        if len(pairs) != len(base_track["samples"]) or len(pairs) != len(track["samples"]):
            raise ValueError("Published trajectory time grids changed")
        associations = result["associations"]
        applied = [row for row in associations if (row.get("update") or {}).get("status") == "Applied"]
        accepted_epochs = set(result["settings"]["assisted_accepted_gnss_position_epochs_s"])
        if any(row.get("assisted_gnss_position_accepted") is not True or row["epoch_s"] not in accepted_epochs for row in applied):
            raise ValueError("Map update occurred without an accepted GNSS position")
        if any(row.get("source_shadow_epoch_s", row["epoch_s"]) > row["epoch_s"]
               or row["published_at_s"] > row["requested_at_s"] for row in applied):
            raise ValueError("Map update used a future road association")
        steps = [row["update"]["position_step_m"] for row in applied]
        gnss_epochs = [row for row in associations if row.get("assisted_gnss_position_accepted") is True and row["epoch_s"] >= 540]
        actual_after_540 = {t for t in accepted_epochs if t >= 540}
        recorded_after_540 = {row["epoch_s"] for row in gnss_epochs}
        if not recorded_after_540 <= actual_after_540:
            raise ValueError("Association snapshot incorrectly reports accepted GNSS")
        old_pairs = lateral.paired(previous["traces"][i], baseline, origin)
        trafalgar_track = lateral.track_with_distance(track, trafalgar, origin)
        report["arms"][arm] = {
            "complete": True, "baseline_bits_sha256": bits, "full_json_sha256": lateral.sha(json_path),
            "last_publication_s": epochs[-1]["assisted_published_at_s"],
            "applied": len(applied), "applied_without_accepted_gnss": 0,
            "actual_accepted_gnss_position_epochs_after_540": len(actual_after_540),
            "association_epochs_with_accepted_gnss_after_540": len(gnss_epochs),
            "accepted_gnss_epochs_without_road_association": len(actual_after_540 - recorded_after_540),
            "applied_with_earlier_shadow_association": sum(row.get("source_shadow_epoch_s") is not None for row in applied),
            "max_map_position_step_m": max(steps, default=None),
            "median_map_position_step_m": statistics.median(steps) if steps else None,
            "full": lateral.stats(pairs), "previous_full": lateral.stats(old_pairs),
            "road_near_baseline_after_540": lateral.stats([row for row in pairs if row[0] >= 540 and row[1] <= 5]),
            "windows": {f"{lo}-{hi}": lateral.window(pairs, associations, lo, hi) for lo, hi in lateral.WINDOWS},
            "trafalgar": {f"{lo}-{hi}": lateral.nearest.metrics(trafalgar_track["samples"], (lo, hi))
                          for lo, hi in (lateral.WINDOWS[0], lateral.WINDOWS[2])},
            "continuity": continuity(track, baseline, origin),
            "previous_continuity": continuity(previous["traces"][i], baseline, origin),
        }
        view["traces"].append(track)
        view["metrics"].append({**lateral.nearest.metrics(track["samples"]), "partial": False, "applied": len(applied),
                                "focus_rmse_m": lateral.nearest.metrics(track["samples"], lateral.WINDOWS[0])["rmse_m"]})
        json_path.unlink()
        csv_path.unlink()
        del result, epochs
        print(arm, report["arms"][arm], flush=True)
    (output / "comparison.json").write_text(json.dumps({"cases": [view]}, separators=(",", ":"), allow_nan=False))
    report["comparison_sha256"] = lateral.sha(output / "comparison.json")
    report["complete"] = True
    (output / "summary.json").write_text(json.dumps(report, indent=2) + "\n")


if __name__ == "__main__":
    main()
