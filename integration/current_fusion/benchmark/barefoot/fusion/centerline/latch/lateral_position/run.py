"""Compare lateral-position-only centerline updates on the complete parking recording."""
from __future__ import annotations

import argparse
from collections import Counter
import gzip
import hashlib
import importlib.util
import json
import math
import os
from pathlib import Path
import statistics
import struct
import subprocess
import sys

HERE = Path(__file__).resolve().parent
LATCH = HERE.parent
FUSION = HERE.parents[2]
CURRENT = FUSION.parents[2]
sys.path[:0] = [str(FUSION / "map_view"), str(CURRENT)]
from evaluate import materialize_dataset, validate_csv_export
from prepare import lonlat, sha
from prepare_map import project_enu

spec = importlib.util.spec_from_file_location("nearest", FUSION / "nearest_road/evaluate.py")
nearest = importlib.util.module_from_spec(spec)
spec.loader.exec_module(nearest)
DATASET = "covered-parking-urban-drive-gnss-outage-001"
WINDOWS = [(540, 650), (730, 860), (1030, 1070), (1087, 1257), (1620, 1900), (1950, 2065)]


def baseline_hash(epochs):
    hashed = hashlib.sha256()
    for row in epochs:
        values = [row["epoch_s"], row["published_at_s"], *row["baseline_state"]]
        hashed.update(struct.pack("<" + "d" * len(values), *values))
    return hashed.hexdigest()


def position(lon, lat, origin):
    return project_enu([lat, lon, 0.], origin)[:2]


def track_with_distance(track, index, origin):
    return {**track, "samples": [
        [t, lon, lat, round(index.distance(*position(lon, lat, origin)), 5)]
        for t, lon, lat, _ in track["samples"]
    ]}


def paired(track, baseline, origin):
    pairs = []
    for t, lon, lat, distance in track["samples"]:
        if t in baseline:
            xy, baseline_distance = baseline[t]
            pairs.append([t, baseline_distance, distance, math.dist(xy, position(lon, lat, origin))])
    return pairs


def stats(pairs):
    def rms(column):
        return math.sqrt(statistics.mean(row[column] ** 2 for row in pairs)) if pairs else None
    return {
        "samples": len(pairs),
        "baseline_nearest_rms_m": rms(1),
        "aided_nearest_rms_m": rms(2),
        "paired_displacement_rms_m": rms(3),
        "paired_displacement_max_m": max((row[3] for row in pairs), default=None),
        "displacement_gt_50m": sum(row[3] > 50 for row in pairs),
    }


def window(pairs, associations, start, end):
    rows = [row for row in associations if start <= row["published_at_s"] < end]
    return {
        **stats([row for row in pairs if start <= row[0] < end]),
        "factor_statuses": dict(Counter((row.get("update") or {}).get("status", "no factor") for row in rows)),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for argument in ("build", "binary", "jar", "output"):
        parser.add_argument("--" + argument, type=Path, required=True)
    args = parser.parse_args()
    checkout, binary, jar, output = (p.resolve() for p in (args.build, args.binary, args.jar, args.output))
    patch = HERE / "lateral-position.patch"
    if subprocess.check_output(["git", "diff"], cwd=checkout) != patch.read_bytes():
        raise ValueError("Evaluator changes differ from the lateral-position patch")
    output.mkdir()
    classes = output / "classes"
    classes.mkdir()
    (classes / "barefoot-logback.xml").write_text('<configuration><root level="ERROR"/></configuration>')
    subprocess.run(["javac", "-cp", str(jar), "-d", str(classes), str(FUSION / "BarefootFusion.java")], check=True)
    classpath = os.pathsep.join(map(str, (classes, jar)))
    graph_path = CURRENT / "maps/road-graph.json"
    graph = json.loads(graph_path.read_text())
    origin = graph["origin_lla_deg_m"]
    index = nearest.SegmentIndex(graph["edges"])
    trafalgar = nearest.SegmentIndex([edge for edge in graph["edges"] if edge["tags"].get("name") == "Trafalgar Road"])
    prior = json.loads((FUSION / "map_view/evidence/summary.json").read_text())["full_run"]
    if sha(graph_path) != prior["graph_sha256"]:
        raise ValueError("Frozen road graph differs")
    original = next(case for case in prior["cases"] if case["dataset"] == DATASET and case["variant"] == "full")
    source = checkout / "web/datasets" / DATASET
    inputs = output / "inputs"
    if materialize_dataset(source, inputs, source / "manifest.json") != original["inputs"]:
        raise ValueError("Recording input hashes differ")
    archive = LATCH / "evidence/comparison.json.gz"
    manifest = json.loads((LATCH / "evidence/manifest.json").read_text())
    if sha(archive) != manifest["comparison.json.gz"]:
        raise ValueError("Original continuous centerline trajectory differs")
    previous = json.loads(gzip.decompress(archive.read_bytes()))["cases"][0]
    base_track = track_with_distance(previous["traces"][1], index, origin)
    baseline = {t: (position(lon, lat, origin), distance) for t, lon, lat, distance in base_track["samples"]}
    view = {
        **previous, "dataset": DATASET + " · lateral position only", "focus": [540, 650],
        "traces": [{"name": "Reference unavailable", "samples": []}, base_track],
        "metrics": [{**nearest.metrics(base_track["samples"]), "partial": False, "applied": 0,
                     "focus_rmse_m": nearest.metrics(base_track["samples"], WINDOWS[0])["rmse_m"]}],
        "status": "RMS distance to nearest frozen road segment. Continuous lateral-position-only map gain.",
    }
    report = {
        "complete": False, "dataset": DATASET, "assist_from_s": 540,
        "graph_sha256": sha(graph_path), "binary_sha256": sha(binary), "jar_sha256": sha(jar),
        "patch_sha256": sha(patch), "runner_sha256": sha(Path(__file__)), "previous_archive_sha256": sha(archive),
        "arms": {},
    }
    configuration = {
        "schema": "road-benchmark-v1", "gnss_masks_s": [], "gnss_arrival_delay_s": 0.,
        "road_update_half_width_m": 0., "continuous_centerline": True,
        "lateral_position_only": True, "assist_from_s": 540.,
    }
    for i, arm in enumerate(("native", "barefoot"), 2):
        print("Replaying", arm, flush=True)
        config = dict(configuration)
        if arm == "barefoot":
            config["barefoot_classpath"] = classpath
        prefix = output / arm
        sidecar = prefix.with_suffix(".benchmark.json")
        sidecar.write_text(json.dumps(config))
        command = [binary, "--generic-replay-dir", inputs, "--profile-only", "--export-run", prefix,
                   "--road-benchmark", sidecar, "--road-map", graph_path, "--road-mode", "assist"]
        with prefix.with_suffix(".log").open("w") as log:
            subprocess.run(list(map(str, command)), stdout=log, stderr=subprocess.STDOUT, check=True)
        json_path, csv_path = prefix.with_suffix(".json"), prefix.with_suffix(".csv")
        result = json.loads(json_path.read_text())
        validate_csv_export(csv_path, result)
        epochs = result["epochs"]
        bits = baseline_hash(epochs)
        if bits != original["arms"]["none"]["baseline_bits_sha256"]:
            raise ValueError("Independent baseline changed")
        if not all(row.get("assisted_state") and row.get("assisted_published_at_s") is not None for row in epochs):
            raise ValueError("Missing aided navigation outputs")
        rows = [row for j, row in enumerate(epochs) if j % 10 == 0 or j == len(epochs) - 1]
        track = track_with_distance({
            "name": "Road-aided native" if arm == "native" else "Barefoot aided",
            "samples": [[round(row["assisted_published_at_s"], 6), *lonlat(row["assisted_state"][:3]), None] for row in rows],
        }, index, origin)
        pairs = paired(track, baseline, origin)
        if len(pairs) != len(base_track["samples"]) or len(pairs) != len(track["samples"]):
            raise ValueError("Published trajectory time grids changed")
        old_pairs = paired(track_with_distance(previous["traces"][i], index, origin), baseline, origin)
        common_times = {row[0] for row in old_pairs}
        associations = result["associations"]
        applied = sum((row.get("update") or {}).get("status") == "Applied" for row in associations)
        report["arms"][arm] = {
            "baseline_bits_sha256": bits, "full_json_sha256": sha(json_path), "complete": True,
            "last_publication_s": epochs[-1]["assisted_published_at_s"], "applied": applied,
            "full": stats(pairs), "after_540": stats([row for row in pairs if row[0] >= 540]),
            "road_near_baseline_after_540": stats([row for row in pairs if row[0] >= 540 and row[1] <= 5]),
            "previous_common": stats([row for row in old_pairs if row[0] >= 540]),
            "lateral_only_common": stats([row for row in pairs if row[0] >= 540 and row[0] in common_times]),
            "previous_near_road_common": stats([row for row in old_pairs if row[0] >= 540 and row[1] <= 5]),
            "lateral_only_near_road_common": stats([row for row in pairs if row[0] >= 540 and row[1] <= 5 and row[0] in common_times]),
            "windows": {f"{lo}-{hi}": window(pairs, associations, lo, hi) for lo, hi in WINDOWS},
            "trafalgar": {f"{lo}-{hi}": nearest.metrics(track_with_distance(track, trafalgar, origin)["samples"], (lo, hi))
                          for lo, hi in (WINDOWS[0], WINDOWS[2])},
        }
        view["traces"].append(track)
        view["metrics"].append({**nearest.metrics(track["samples"]), "partial": False, "applied": applied,
                                "focus_rmse_m": nearest.metrics(track["samples"], WINDOWS[0])["rmse_m"]})
        json_path.unlink()
        csv_path.unlink()
        del result, epochs
        print(arm, report["arms"][arm]["full"], flush=True)
    (output / "comparison.json").write_text(json.dumps({"cases": [view]}, separators=(",", ":"), allow_nan=False))
    report["comparison_sha256"] = sha(output / "comparison.json")
    report["complete"] = True
    (output / "summary.json").write_text(json.dumps(report, indent=2) + "\n")


if __name__ == "__main__":
    main()
