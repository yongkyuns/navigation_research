"""Characterize Barefoot road-induced discontinuities and geometry changes."""
from __future__ import annotations

import argparse
from collections import Counter, defaultdict
import gzip
import importlib.util
import json
import math
import os
from pathlib import Path
import statistics
import subprocess

HERE = Path(__file__).resolve().parent
FUSION = HERE.parents[1]
spec = importlib.util.spec_from_file_location("lateral", FUSION / "centerline/latch/lateral_position/run.py")
lateral = importlib.util.module_from_spec(spec)
spec.loader.exec_module(lateral)
START = 540.
THRESHOLDS = (0.05, 0.1, 0.25, 0.5, 1.0)


def stats(values):
    values = sorted(values)
    if not values:
        return {"count": 0}
    return {
        "count": len(values),
        "rms_m": math.sqrt(statistics.mean(v * v for v in values)),
        "median_m": statistics.median(values),
        "p95_m": values[round(0.95 * (len(values) - 1))],
        "p99_m": values[round(0.99 * (len(values) - 1))],
        "p999_m": values[round(0.999 * (len(values) - 1))],
        "max_m": values[-1],
        "counts_above_m": {str(t): sum(v > t for v in values) for t in THRESHOLDS},
    }


def load_comparison(directory):
    summary = json.loads((directory / "summary.json").read_text())
    raw = gzip.decompress((directory / "comparison.json.gz").read_bytes())
    if lateral.hashlib.sha256(raw).hexdigest() != summary["comparison_sha256"]:
        raise ValueError(f"Comparison hash differs: {directory}")
    case = json.loads(raw)["cases"][0]
    return case, summary


def sampled_steps(case, origin):
    baseline = next(t for t in case["traces"] if t["name"].startswith("Navigation"))
    aided = next(t for t in case["traces"] if t["name"].startswith("Barefoot"))
    baseline = {t: lateral.position(lon, lat, origin) for t, lon, lat, _ in baseline["samples"]}
    previous = None
    changes = []
    apparent_speed = []
    for t, lon, lat, _ in aided["samples"]:
        if t < START or t not in baseline:
            continue
        xy = lateral.position(lon, lat, origin)
        offset = tuple(a - b for a, b in zip(xy, baseline[t]))
        if previous is not None and 0. < t - previous[0] < 0.2:
            change = math.dist(offset, previous[1])
            changes.append(change)
            apparent_speed.append(change / (t - previous[0]))
        previous = t, offset
    return {
        "offset_step": stats(changes),
        "apparent_relative_speed_mps": {
            "median": statistics.median(apparent_speed),
            "p99": sorted(apparent_speed)[round(0.99 * (len(apparent_speed) - 1))],
            "maximum": max(apparent_speed),
        },
    }


def enu_basis(origin):
    lat, lon = map(math.radians, origin[:2])
    return (
        (-math.sin(lon), math.cos(lon), 0.),
        (-math.sin(lat) * math.cos(lon), -math.sin(lat) * math.sin(lon), math.cos(lat)),
    )


def horizontal(vector, basis):
    return tuple(sum(a * b for a, b in zip(vector, axis)) for axis in basis)


def residual(previous, current, dt, basis):
    # Position injection minus the velocity integral over one physical aperture.
    # Using ECEF differences before projection avoids large-coordinate subtraction.
    return horizontal(tuple(current[i] - previous[i] - 0.5 * dt * (current[i + 3] + previous[i + 3])
                            for i in range(3)), basis)


def full_rate(result, origin):
    basis = enu_basis(origin)
    rows = result["epochs"]
    by_epoch = {}
    bins = defaultdict(lambda: [0., 0., 0., 0.])
    for previous, row in zip(rows, rows[1:]):
        dt = row["epoch_s"] - previous["epoch_s"]
        if dt <= 0. or dt > 0.05:
            raise ValueError("Unexpected navigation aperture")
        base = residual(previous["baseline_state"], row["baseline_state"], dt, basis)
        aided = residual(previous["assisted_state"], row["assisted_state"], dt, basis)
        values = (math.hypot(*base), math.hypot(*aided), math.dist(base, aided))
        by_epoch[row["epoch_s"]] = values
        bucket = bins[math.floor(row["published_at_s"])]
        for i, value in enumerate(values):
            bucket[i] = max(bucket[i], value)
    names = ("baseline_impulse", "aided_impulse", "paired_excess_impulse")
    summary = {}
    for label, start in (("full", -math.inf), ("after_540", START)):
        summary[label] = {name: stats([v[i] for t, v in by_epoch.items() if t >= start])
                          for i, name in enumerate(names)}
    return by_epoch, bins, summary


def leg(candidate):
    return tuple(sorted(tuple(p) for p in candidate["segment_enu_m"]))


def project_line(candidate, position):
    a, _ = candidate["segment_enu_m"]
    t = candidate["tangent_enu"]
    tangent_distance = sum((x - q) * d for x, q, d in zip(position, a, t))
    return tuple(q + tangent_distance * d for q, d in zip(a, t))


def classify(previous, candidate, position):
    if candidate is None:
        return "no_road", None, None
    if previous is None:
        return "reacquisition", None, None
    if leg(previous) == leg(candidate):
        return "same_leg", 0., 0.
    # Counterfactual change in the line projection evaluated at the same input
    # position, independent of the vehicle's own progress between samples.
    shift = math.dist(project_line(previous, position), project_line(candidate, position))
    dot = abs(sum(a * b for a, b in zip(previous["tangent_enu"], candidate["tangent_enu"])))
    angle = math.degrees(math.acos(min(1., dot)))
    kind = "new_leg_same_way" if previous["source_way_id"] == candidate["source_way_id"] else "way_change"
    return kind, shift, angle


def nhc_events(result, impulses, bins, graph):
    edges = {e["id"]: e for e in graph["edges"]}
    accepted = set(result["settings"]["assisted_accepted_nhc_epochs_s"])
    applied = {r["epoch_s"] for r in result["associations"] if (r.get("update") or {}).get("status") == "Applied"}
    if not applied <= accepted:
        raise ValueError("Road factor outside accepted NHC epoch")
    events = []
    previous = None
    last_epoch = -math.inf
    for row in result["associations"]:
        if not row.get("assisted_nhc_accepted"):
            continue
        t = row["epoch_s"]
        if t not in accepted:
            raise ValueError("Incorrect NHC timing diagnostic")
        selected = row.get("selected_edge_id")
        candidate = next((c for c in row["candidates"] if c["edge_id"] == selected), None)
        if candidate is None and selected is not None:
            raise ValueError("Selected road candidate missing")
        if t - last_epoch > 0.25:
            previous = None
        kind, shift, angle = classify(previous, candidate, row["baseline_position_enu_m"])
        update = row.get("update") or {}
        step = update.get("position_step_m") if update.get("status") == "Applied" else None
        current_impulse = impulses.get(t)
        if step is not None and current_impulse is None:
            raise ValueError("Applied factor not paired to a navigation aperture")
        if step is not None:
            bucket = bins[math.floor(row["assisted_published_at_s"])]
            bucket[3] = max(bucket[3], step)
        event = {
            "epoch_s": t, "published_at_s": row["assisted_published_at_s"],
            "geometry_event": kind, "edge_id": selected,
            "road_name": edges[selected]["tags"].get("name") if selected else None,
            "previous_edge_id": previous["edge_id"] if previous else None,
            "line_projection_change_m": shift, "normal_angle_change_deg": angle,
            "update_status": update.get("status", "no factor"),
            "map_step_m": step,
            "baseline_impulse_m": current_impulse[0] if current_impulse else None,
            "aided_impulse_m": current_impulse[1] if current_impulse else None,
            "paired_excess_impulse_m": current_impulse[2] if current_impulse else None,
        }
        events.append(event)
        previous, last_epoch = candidate, t
    if {r["epoch_s"] for r in events} != accepted:
        raise ValueError("Missing accepted NHC association")
    return events


def event_metrics(events):
    output = {}
    for label, start in (("full", -math.inf), ("after_540", START)):
        groups = defaultdict(list)
        for row in events:
            if row["epoch_s"] >= start:
                groups[row["geometry_event"]].append(row)
                if row["map_step_m"] is not None:
                    groups["all_applied"].append(row)
        output[label] = {}
        for kind, rows in groups.items():
            applied = [r for r in rows if r["map_step_m"] is not None]
            output[label][kind] = {
                "events": len(rows), "applied": len(applied),
                "map_step": stats([r["map_step_m"] for r in applied]),
                "paired_excess_impulse_when_applied": stats([r["paired_excess_impulse_m"] for r in applied]),
                "line_projection_change": stats([r["line_projection_change_m"] for r in applied
                                                  if r["line_projection_change_m"] is not None]),
            }
    return output


def verify_track(result, case):
    for arm, prefix in (("baseline", "Navigation"), ("assisted", "Barefoot")):
        clock = "published_at_s" if arm == "baseline" else "assisted_published_at_s"
        expected = next(track["samples"] for track in case["traces"] if track["name"].startswith(prefix))
        rows = result["epochs"]
        actual = [[round(row[clock], 6), *lateral.lonlat(row[arm + "_state"][:3])]
                  for i, row in enumerate(rows) if i % 10 == 0 or i == len(rows) - 1]
        if actual != [sample[:3] for sample in expected]:
            raise ValueError(f"Published trajectory differs: {arm}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for argument in ("binary", "jar", "dataset", "output"):
        parser.add_argument("--" + argument, type=Path, required=True)
    args = parser.parse_args()
    binary, jar, source, output = (p.resolve() for p in (args.binary, args.jar, args.dataset, args.output))
    model = FUSION / "centerline/latch/lateral_position"
    datasets = {
        "continuous_0_1m": model / "evidence",
        "gnss_1m": model / "gnss_synchronized/evidence",
        "nhc_1m": model / "nhc_synchronized/evidence",
        "schmidt_nhc": HERE.parent / "evidence",
    }
    retained = {name: load_comparison(path) for name, path in datasets.items()}
    schmidt_summary = retained["schmidt_nhc"][1]
    if lateral.sha(binary) != schmidt_summary["binary_sha256"] or lateral.sha(jar) != schmidt_summary["jar_sha256"]:
        raise ValueError("Replay binary or Barefoot jar differs from the completed Schmidt experiment")
    graph_path = lateral.CURRENT / "maps/road-graph.json"
    if lateral.sha(graph_path) != schmidt_summary["graph_sha256"]:
        raise ValueError("Frozen map differs")
    graph = json.loads(graph_path.read_text())
    origin = graph["origin_lla_deg_m"]
    output.mkdir()
    original = json.loads((FUSION / "map_view/evidence/summary.json").read_text())["full_run"]
    case = next(c for c in original["cases"] if c["dataset"] == lateral.DATASET and c["variant"] == "full")
    inputs = output / "inputs"
    if lateral.materialize_dataset(source, inputs, source / "manifest.json") != case["inputs"]:
        raise ValueError("Recording input hashes differ")
    classes = output / "classes"
    classes.mkdir()
    (classes / "barefoot-logback.xml").write_text('<configuration><root level="ERROR"/></configuration>')
    subprocess.run(["javac", "-cp", str(jar), "-d", str(classes), str(FUSION / "BarefootFusion.java")], check=True)
    common = {"schema": "road-benchmark-v1", "gnss_masks_s": [], "gnss_arrival_delay_s": 0.,
              "lateral_position_only": True, "barefoot_classpath": os.pathsep.join(map(str, (classes, jar)))}
    configurations = {
        "schmidt_nhc": {**common, "nhc_synchronized_schmidt": True},
        "nhc_1m": {**common, "nhc_synchronized_lateral": True, "continuous_centerline": True,
                   "road_update_half_width_m": 0., "assist_from_s": START},
    }
    report = {
        "complete": False, "binary_sha256": lateral.sha(binary), "jar_sha256": lateral.sha(jar),
        "graph_sha256": lateral.sha(graph_path), "analyzer_sha256": lateral.sha(Path(__file__)),
        "sampled_offset_after_540": {name: sampled_steps(data[0], origin) for name, data in retained.items()},
        "full_rate": {},
    }
    event_data = {}
    timeline = {}
    for name, config in configurations.items():
        print("Replaying", name, flush=True)
        prefix = output / name
        sidecar = prefix.with_suffix(".benchmark.json")
        sidecar.write_text(json.dumps(config))
        command = [binary, "--generic-replay-dir", inputs, "--profile-only", "--export-run", prefix,
                   "--road-benchmark", sidecar, "--road-map", graph_path, "--road-mode", "assist"]
        with prefix.with_suffix(".log").open("w") as log:
            subprocess.run(list(map(str, command)), stdout=log, stderr=subprocess.STDOUT, check=True)
        json_path, csv_path = prefix.with_suffix(".json"), prefix.with_suffix(".csv")
        result = json.loads(json_path.read_text())
        lateral.validate_csv_export(csv_path, result)
        if result.get("assisted_failure") or any(row.get("assisted_state") is None for row in result["epochs"]):
            raise ValueError("Incomplete navigation output")
        bits = lateral.baseline_hash(result["epochs"])
        if bits != case["arms"]["none"]["baseline_bits_sha256"]:
            raise ValueError("Independent baseline changed")
        verify_track(result, retained[name][0])
        impulses, bins, summary = full_rate(result, origin)
        events = nhc_events(result, impulses, bins, graph)
        applied = [r for r in events if r["map_step_m"] is not None]
        report["full_rate"][name] = {
            "baseline_bits_sha256": bits, "full_json_sha256": lateral.sha(json_path),
            "matched_retained_trajectory": True, "navigation_apertures": len(impulses),
            "kinematic_impulse": summary, "geometry_events": event_metrics(events),
            "largest_map_steps": sorted(applied, key=lambda r: r["map_step_m"], reverse=True)[:10],
            "largest_paired_excess_at_map_updates": sorted(applied, key=lambda r: r["paired_excess_impulse_m"], reverse=True)[:10],
            "map_step_all": stats([r["map_step_m"] for r in applied]),
            "map_step_after_540": stats([r["map_step_m"] for r in applied if r["epoch_s"] >= START]),
        }
        event_data[name] = events
        timeline[name] = [[t, *values] for t, values in sorted(bins.items())]
        del result, impulses
        json_path.unlink()
        csv_path.unlink()
        print(name, report["full_rate"][name]["map_step_after_540"], flush=True)
    for filename, data in (("nhc-events.json.gz", event_data), ("timeline.json.gz", timeline)):
        raw = json.dumps(data, separators=(",", ":"), allow_nan=False).encode()
        (output / filename).write_bytes(gzip.compress(raw, mtime=0))
        report[filename + "_sha256"] = lateral.sha(output / filename)
    report["complete"] = True
    (output / "summary.json").write_text(json.dumps(report, indent=2) + "\n")


if __name__ == "__main__":
    main()
