"""Replay a correlated GNSS-anchored road-relative offset on the full recording."""
from __future__ import annotations

import argparse
from collections import Counter
import importlib.util
import json
import os
from pathlib import Path
import subprocess

HERE = Path(__file__).resolve().parent
spec = importlib.util.spec_from_file_location("abruptness", HERE.parent / "schmidt_nhc/abruptness/analyze.py")
abruptness = importlib.util.module_from_spec(spec)
spec.loader.exec_module(abruptness)
lateral = abruptness.lateral


def status(row):
    return (row.get("update") or {}).get("status", "no factor")


def cross_track(candidate, xy):
    x, y = candidate["segment_enu_m"][0]
    tx, ty = candidate["tangent_enu"]
    return -ty * (xy[0] - x) + tx * (xy[1] - y)


def support_metrics(associations, epochs, accepted, interval, origin):
    lo, hi = interval
    rows = [r for r in associations if lo <= r["epoch_s"] < hi]
    applied = [r for r in rows if status(r) == "Applied"]
    drift = [[], [], []]
    for row in applied:
        candidate = next(c for c in row["candidates"] if c["edge_id"] == row["selected_edge_id"])
        anchor = row["update"]["relative_offset_m"]
        base = lateral.position(*lateral.lonlat(epochs[row["epoch_s"]][:3]), origin)
        aided = row["assisted_position_enu_m"]
        drift[0].append(cross_track(candidate, base) - anchor)
        drift[1].append(cross_track(candidate, aided) - anchor)
        drift[2].append(row["update"]["prior_cross_track_m"])
    opportunities = sum(lo <= t < hi for t in accepted)
    return {
        "accepted_nhc_epochs": opportunities,
        "applied": len(applied),
        "coverage": len(applied) / opportunities if opportunities else None,
        "statuses": dict(Counter(status(r) for r in rows)),
        "anchor_relative_drift": {
            key: abruptness.stats([abs(v) for v in values])
            for key, values in zip(("baseline", "aided_post", "aided_pre"), drift)
        },
        "map_step": abruptness.stats([r["update"]["position_step_m"] for r in applied]),
        "last_applied_epoch_s": applied[-1]["epoch_s"] if applied else None,
    }


def display_track(rows, name, key, publication_key, index, origin):
    return lateral.track_with_distance({
        "name": name,
        "samples": [[round(row[publication_key], 6), *lateral.lonlat(row[key][:3]), None]
                    for i, row in enumerate(rows) if i % 10 == 0 or i == len(rows) - 1],
    }, index, origin)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for argument in ("build", "binary", "jar", "output"):
        parser.add_argument("--" + argument, type=Path, required=True)
    args = parser.parse_args()
    checkout, binary, jar, output = (p.resolve() for p in (args.build, args.binary, args.jar, args.output))
    patch = HERE / "road-relative.patch"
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
    trafalgar = lateral.nearest.SegmentIndex([e for e in graph["edges"] if e["tags"].get("name") == "Trafalgar Road"])
    original = json.loads((lateral.FUSION / "map_view/evidence/summary.json").read_text())["full_run"]
    if lateral.sha(graph_path) != original["graph_sha256"]:
        raise ValueError("Frozen graph differs")
    cases = [c for c in original["cases"] if c["dataset"] == lateral.DATASET]
    source = checkout / "web/datasets" / lateral.DATASET
    inputs = output / "inputs"
    if lateral.materialize_dataset(source, inputs, source / "manifest.json") != cases[0]["inputs"]:
        raise ValueError("Recording inputs differ")
    previous, _ = abruptness.load_comparison(lateral.FUSION / "schmidt_nhc/centerline/evidence")
    report = {
        "dataset": lateral.DATASET, "graph_sha256": lateral.sha(graph_path),
        "binary_sha256": lateral.sha(binary), "jar_sha256": lateral.sha(jar),
        "patch_sha256": lateral.sha(patch), "runner_sha256": lateral.sha(Path(__file__)),
        "settings": {"local_std_m": 1., "anchor_variance": "posterior nav cross-track variance + 1 m^2",
                     "offset_variance_rate_m2_s": .01, "max_support_gap_s": .5, "road_key": "directed source OSM way"},
        "cases": [],
    }
    views = []
    for case in cases:
        variant, mask = case["variant"], case["mask"]
        config = {
            "schema": "road-benchmark-v1", "gnss_masks_s": [mask] if mask else [], "gnss_arrival_delay_s": 0.,
            "nhc_relative_offset": True, "lateral_position_only": True,
            "continuous_centerline": True, "road_update_half_width_m": 0.,
            "barefoot_classpath": os.pathsep.join(map(str, (classes, jar))),
        }
        sidecar = output / (variant + ".benchmark.json")
        sidecar.write_text(json.dumps(config))
        prefix = output / variant
        command = [binary, "--generic-replay-dir", inputs, "--profile-only", "--export-run", prefix,
                   "--road-benchmark", sidecar, "--road-map", graph_path, "--road-mode", "assist"]
        print(f"Replaying {variant}: {mask}", flush=True)
        with prefix.with_suffix(".log").open("w") as log:
            process = subprocess.run(list(map(str, command)), stdout=log, stderr=subprocess.STDOUT)
        json_path, csv_path = prefix.with_suffix(".json"), prefix.with_suffix(".csv")
        if not json_path.is_file():
            report["cases"].append({"variant": variant, "mask": mask, "complete": False, "failure": "no export"})
            continue
        result = json.loads(json_path.read_text())
        lateral.validate_csv_export(csv_path, result)
        bits = lateral.baseline_hash(result["epochs"])
        if bits != case["arms"]["none"]["baseline_bits_sha256"]:
            raise ValueError(f"Independent baseline changed for {variant}")
        settings = result["settings"]
        if settings["map_local_residual_variance_m2"] != 1. or settings["map_independent_spatial_cell_m"] is not None:
            raise ValueError("Incorrect local variance or repeated-cell policy")
        all_rows = result["epochs"]
        aided_rows = [r for r in all_rows if r.get("assisted_state") and r.get("assisted_published_at_s") is not None]
        complete = process.returncode == 0 and not result.get("assisted_failure") and len(all_rows) == len(aided_rows)
        baseline = display_track(all_rows, "Navigation baseline", "baseline_state", "published_at_s", index, origin)
        aided = display_track(aided_rows, "Barefoot road-relative aided", "assisted_state", "assisted_published_at_s", index, origin)
        by_time = {t: (lateral.position(lon, lat, origin), d) for t, lon, lat, d in baseline["samples"]}
        pairs = lateral.paired(aided, by_time, origin)
        associations = result["associations"]
        accepted = set(settings["assisted_accepted_nhc_epochs_s"])
        applied = [r for r in associations if status(r) == "Applied"]
        anchors = [r for r in associations if status(r) == "RelativeAnchorInitialized"]
        if any(r["epoch_s"] not in accepted or r.get("assisted_nhc_accepted") is not True for r in applied):
            raise ValueError("Map factor applied outside accepted NHC epoch")
        if any(r.get("assisted_gnss_position_accepted") is not True for r in anchors):
            raise ValueError("Road offset anchored without accepted GNSS")
        if any(r.get("source_shadow_epoch_s", r["epoch_s"]) > r["epoch_s"]
               or r["published_at_s"] > r["requested_at_s"] for r in applied + anchors):
            raise ValueError("Map factor used future association")
        if any(status(r) == "DuplicateCell" for r in associations):
            raise ValueError("Repeated-cell restriction is active")
        epochs = {r["epoch_s"]: r["baseline_state"] for r in all_rows}
        relevant = tuple(mask) if mask else (540, 650)
        record = {
            "variant": variant, "mask": mask, "complete": complete,
            "epochs": len(all_rows), "aided_epochs": len(aided_rows), "baseline_bits_sha256": bits,
            "failure": result.get("assisted_failure"), "anchors": len(anchors),
            "full": lateral.stats(pairs), "focus": lateral.stats([r for r in pairs if relevant[0] <= r[0] < relevant[1]]),
            "full_support": support_metrics(associations, epochs, accepted, (-float("inf"), float("inf")), origin),
            "focus_support": support_metrics(associations, epochs, accepted, relevant, origin),
        }
        if not mask:
            record["trafalgar_540_650"] = [lateral.nearest.metrics(lateral.track_with_distance(t, trafalgar, origin)["samples"], relevant) for t in (baseline, aided)]
            record["windows"] = {f"{lo}-{hi}": lateral.window(pairs, associations, lo, hi) for lo, hi in lateral.WINDOWS}
        if complete:
            impulses, _, impulse_summary = abruptness.full_rate(result, origin)
            record["kinematic_impulse"] = {"full": impulse_summary["full"],
                "focus": {name: abruptness.stats([v[i] for t, v in impulses.items() if relevant[0] <= t < relevant[1]])
                          for i, name in enumerate(("baseline_impulse", "aided_impulse", "paired_excess_impulse"))}}
        tracks = [baseline, aided]
        metrics = []
        for i, track in enumerate(tracks):
            m = {**lateral.nearest.metrics(track["samples"]), "applied": 0 if i == 0 else len(applied), "partial": i == 1 and not complete}
            focus = lateral.nearest.metrics(track["samples"], relevant)["rmse_m"]
            if mask:
                m["mask_metrics"] = {"reference_errors_m": {"baseline" if i == 0 else "assisted": {"rmse": focus}}}
            else:
                m["focus_rmse_m"] = focus
            metrics.append(m)
        view = {"dataset": lateral.DATASET + " · road-relative offset", "mask": mask,
                "roads": previous["roads"], "traces": tracks, "metrics": metrics,
                "status": "Nearest frozen road centerline distance. Offset anchored from accepted GNSS; map updates at accepted NHC epochs."
                          + ("" if complete else " Aided replay incomplete.")}
        if mask is None:
            view["focus"] = list(relevant)
        views.append(view)
        report["cases"].append(record)
        comparison = output / "comparison.json"
        comparison.write_text(json.dumps({"cases": [v for v in views if v["mask"]] + [v for v in views if v["mask"] is None]},
                                         separators=(",", ":"), allow_nan=False))
        report["comparison_sha256"] = lateral.sha(comparison)
        (output / "summary.json").write_text(json.dumps(report, indent=2) + "\n")
        json_path.unlink()
        csv_path.unlink()
        print(json.dumps({k: record[k] for k in ("variant", "complete", "anchors", "focus", "focus_support", "failure")}), flush=True)
    if not all(c["complete"] for c in report["cases"]):
        raise RuntimeError("Incomplete aided replays")


if __name__ == "__main__":
    main()
