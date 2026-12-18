"""Prepare measured outage trajectories for the sensor-fusion egui visualizer."""
from __future__ import annotations

import argparse
from bisect import bisect_left
import csv
import gzip
import hashlib
import json
import math
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
FUSION = HERE.parent
CURRENT = FUSION.parents[2]
sys.path.insert(0, str(CURRENT))
from prepare_map import _ecef


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def lonlat(p):
    a, e2 = 6378137.0, 6.6943799901413165e-3
    b = a * math.sqrt(1 - e2)
    x, y, z = p
    radius = math.hypot(x, y)
    theta = math.atan2(z * a, radius * b)
    lat = math.atan2(z + (a*a-b*b)/(b*b)*b*math.sin(theta)**3,
                     radius-e2*a*math.cos(theta)**3)
    return [round(math.degrees(math.atan2(y, x)), 9), round(math.degrees(lat), 9)]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--reference", type=Path, required=True, help="Original reference_position.csv.gz")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    evidence = FUSION / "evidence"
    summary = json.loads((evidence / "summary.json").read_text())
    graph_path = CURRENT / "maps/road-graph.json"
    if not summary["complete"] or sha(graph_path) != summary["graph_sha256"]:
        raise ValueError("Unexpected benchmark evidence or frozen map")
    record = summary["inputs"]["files"]
    ref_record = next(value for key, value in record.items() if "reference_position" in key)
    if sha(args.reference) != ref_record["source_sha256"]:
        raise ValueError("Reference archive differs from benchmark input")
    with gzip.open(args.reference, "rt") as stream:
        references = [(float(r["t_s"]), _ecef([float(r[k]) for k in ("lat_deg", "lon_deg", "height_m")]))
                      for r in csv.DictReader(stream)]
    ref_times = [r[0] for r in references]

    def reference_at(t):
        i = bisect_left(ref_times, t)
        if i < len(ref_times) and ref_times[i] == t:
            return references[i][1]
        if i == 0 or i == len(ref_times) or ref_times[i] - ref_times[i-1] > 0.25:
            raise ValueError(f"Reference unavailable for plotted epoch {t}")
        a, b = references[i-1], references[i]
        weight = (t-a[0])/(b[0]-a[0])
        return [x + weight*(y-x) for x, y in zip(a[1], b[1])]

    graph = json.loads(graph_path.read_text())
    origin = _ecef(graph["origin_lla_deg_m"])
    lat, lon = map(math.radians, graph["origin_lla_deg_m"][:2])
    basis = [[-math.sin(lon), math.cos(lon), 0],
             [-math.sin(lat)*math.cos(lon), -math.sin(lat)*math.sin(lon), math.cos(lat)]]

    def en(p):
        return [sum((p[i]-origin[i])*axis[i] for i in range(3)) for axis in basis]

    def road_lonlat(p):
        return lonlat([origin[i] + basis[0][i]*p[0] + basis[1][i]*p[1] for i in range(3)])

    cases = []
    for case in summary["cases"]:
        rows = {}
        for arm in ("none", "native", "barefoot"):
            path = evidence / case["case"] / f"{arm}-window.json.gz"
            if sha(path) != case["arms"][arm]["rows_sha256"]:
                raise ValueError(f"Evidence hash mismatch: {path}")
            with gzip.open(path, "rt") as stream:
                rows[arm] = json.load(stream)["epochs"]
        count = len(rows["none"])
        if any(len(r) != count for r in rows.values()):
            raise ValueError("Unpaired map trajectories")
        traces = {name: [] for name in ("Reference path", "Navigation baseline", "Road-aided native", "Barefoot aided")}
        bounds = []
        # Display ~10 Hz measured states, including the exact last published row.
        indices = sorted(set(range(0, count, 10)) | {count-1})
        for i in indices:
            selected = [rows[arm][i] for arm in ("none", "native", "barefoot")]
            baseline, native, barefoot = selected
            if any(r["epoch_s"] != baseline["epoch_s"] or r["published_at_s"] != baseline["published_at_s"]
                   for r in selected) or any(r["assisted_published_at_s"] != baseline["published_at_s"] for r in selected[1:]):
                raise ValueError("Publication clocks do not align")
            epoch = baseline["epoch_s"]
            time = baseline["published_at_s"]
            positions = [reference_at(epoch), baseline["baseline_state"][:3], native["assisted_state"][:3], barefoot["assisted_state"][:3]]
            errors = [0, baseline["baseline_reference_error_m"], native["assisted_reference_error_m"], barefoot["assisted_reference_error_m"]]
            for (name, samples), position, error in zip(traces.items(), positions, errors):
                samples.append([round(time, 6), *lonlat(position), round(error, 4)])
                bounds.append(en(position))
        minimum = [min(p[i] for p in bounds)-200 for i in range(2)]
        maximum = [max(p[i] for p in bounds)+200 for i in range(2)]
        geometry, seen = [], set()
        for edge in graph["edges"]:
            points = edge["points_enu_m"]
            if not any(all(min(a[i], b[i]) <= maximum[i] and max(a[i], b[i]) >= minimum[i] for i in range(2))
                       for a,b in zip(points, points[1:])):
                continue
            key = tuple(tuple(p) for p in points)
            if key in seen or key[::-1] in seen:
                continue
            seen.add(key)
            geometry.append({"edge_id": edge["id"], "half_width_m": edge["half_width_m"],
                             "points_lonlat": [road_lonlat(p) for p in points]})
        metrics = []
        for arm in ("none", "native", "barefoot"):
            window = case["arms"][arm]["window"]
            metric = window["reference_errors_m"]
            key = "baseline" if arm == "none" else "assisted"
            endpoint = rows[arm][-1][f"{key}_reference_error_m"]
            metrics.append({"rmse_m": metric[key]["rmse"], "endpoint_m": endpoint,
                            "applied": window["actual_applied_factors"]})
        cases.append({"mask": case["mask_s"], "traces": [{"name": name, "samples": samples} for name,samples in traces.items()],
                      "roads": geometry, "metrics": metrics})
    with args.output.open("x") as stream:
        json.dump({"cases": cases}, stream, separators=(",", ":"), allow_nan=False)
    print(f"Prepared {len(cases)} outage maps")


if __name__ == "__main__":
    main()
