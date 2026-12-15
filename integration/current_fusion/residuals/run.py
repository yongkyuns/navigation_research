"""Run the fixed four-recording reference-to-road residual study.

Inputs are public, pinned source files; reference accuracy remains unqualified.
Every reference row is audited, including stationary and ambiguous samples.
"""
from __future__ import annotations

import argparse
from collections import Counter
import csv
import gzip
import hashlib
import io
import json
import math
from pathlib import Path
import platform
import sys

import numpy as np
import scipy

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[2]
sys.path[:0] = [str(HERE), str(HERE.parent)]
from geometry import EQUIVALENT_PROJECTION_M, associate_reference
from models import analyze_models
from residual_statistics import (MAX_GAP_S, cell_visits, distribution,
                                 revisit_differences, spatial_structure, summarize_cells)

REFERENCE_COLUMNS = ("t_s", "lat_deg", "lon_deg", "height_m", "vn_mps", "ve_mps", "vd_mps")


def sha256(path):
    with Path(path).open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def verified(path, expected):
    actual = sha256(path)
    if actual != expected:
        raise ValueError(f"Pinned source hash mismatch: {path}")
    return actual


def source_hashes():
    paths = [*HERE.glob("*.py"), *HERE.joinpath("tests").glob("*.py"),
             HERE / "inputs.json", HERE / "requirements.txt", HERE.parent / "prepare_map.py"]
    return {str(p.relative_to(REPO)): sha256(p) for p in sorted(paths)}


def load_reference(path, expected_sha256=None):
    archive = Path(path).read_bytes()
    if expected_sha256 is not None and hashlib.sha256(archive).hexdigest() != expected_sha256:
        raise ValueError(f"Pinned reference hash mismatch: {path}")
    reader = csv.DictReader(io.StringIO(gzip.decompress(archive).decode("utf-8"), newline=""))
    fields = reader.fieldnames or []
    if len(fields) != len(set(fields)) or not set(REFERENCE_COLUMNS) <= set(fields):
        raise ValueError("Missing or duplicate reference columns")
    rows = []
    for row in reader:
        if None in row or any(value is None for value in row.values()):
            raise ValueError("Reference row does not match its declared columns")
        rows.append({name: float(row[name]) for name in REFERENCE_COLUMNS})
    if not rows:
        raise ValueError("Reference recording is empty")
    previous = -math.inf
    for row in rows:
        if not all(math.isfinite(v) for v in row.values()) or row["t_s"] <= previous:
            raise ValueError("Reference values must be finite and timestamps strictly increasing")
        if not -90 <= row["lat_deg"] <= 90 or not -180 <= row["lon_deg"] <= 180:
            raise ValueError("Invalid geodetic coordinates")
        previous = row["t_s"]
    return rows


def reference_quality(rows, bounds):
    gaps = [{"before_s": a["t_s"], "after_s": b["t_s"], "duration_s": b["t_s"]-a["t_s"]}
            for a, b in zip(rows, rows[1:]) if b["t_s"]-a["t_s"] > MAX_GAP_S]
    south, west, north, east = bounds
    return {"rows": len(rows), "first_s": rows[0]["t_s"], "last_s": rows[-1]["t_s"],
            "gaps_over_0_5s": gaps,
            "median_interval_s": float(np.median(np.diff([r["t_s"] for r in rows]))) if len(rows)>1 else None,
            "repeated_adjacent_horizontal_positions": sum(
                (a["lat_deg"], a["lon_deg"]) == (b["lat_deg"], b["lon_deg"])
                for a, b in zip(rows, rows[1:])),
            "outside_query_box": sum(not (south <= r["lat_deg"] <= north and west <= r["lon_deg"] <= east)
                                     for r in rows),
            "accuracy_and_sensor_independence_qualified": False}


def write_json(path, value):
    Path(path).write_text(json.dumps(value, indent=2, allow_nan=False) + "\n")


def write_rows(path, rows):
    with Path(path).open("wb") as raw:
        with gzip.GzipFile(filename="", fileobj=raw, mode="wb", mtime=0) as stream:
            for row in rows:
                stream.write((json.dumps(row, separators=(",", ":"), allow_nan=False)+"\n").encode())


def selection_summary(rows):
    selected = [r for r in rows if r["eligible"]]
    sensitivity = {}
    # Competition always uses the complete 100 m audit; shrinking this range
    # must not hide a nearby competing road and manufacture apparent certainty.
    for radius in (6, 20, 50, 100):
        values = [r["residual_m"] for r in selected if r["distance_m"] <= radius]
        sensitivity[str(radius)] = distribution(values)
    return {"rows": len(rows), "eligible": len(selected),
            "eligible_physical_nearest_disagreements": sum(r["physical_nearest_disagreement"] is True for r in selected),
            "eligible_same_way_ambiguities": sum(r["ambiguity_same_way"] for r in selected),
            "reasons": dict(sorted(Counter(r["reason"] for r in rows).items())),
            "sample_weighted": distribution(r["residual_m"] for r in selected),
            "distance_limit_sensitivity_m": sensitivity,
            "sensitivity_definition": "Same 100m competition; only final distance limit varies. The 6m row does not replay the older chain-based labels.",
            "nearest_physical_distance": distribution(r["physical_nearest"]["distance_m"]
                                                        for r in rows if r["physical_nearest"] is not None)}


def nearest_agreement_rows(rows):
    """Secondary structural check added after the documented loop001 preflight.

    Keep a candidate among ALL physically nearest ties, not just the arbitrary
    first tied identity. Equal way IDs alone do not establish equal projections.
    The original broad cohort and every rejected row remain in the evidence.
    """
    result = []
    for row in rows:
        nearest = row["physical_nearest"]
        agrees = (nearest is not None and row["distance_m"] is not None
                  and row["distance_m"] <= nearest["distance_m"] + EQUIVALENT_PROJECTION_M)
        if row["eligible"] and not agrees:
            result.append({**row, "eligible": False, "reason": "physical_nearest_disagreement"})
        else:
            result.append(row)
    return result


def population_report(cells):
    bands = {}
    for fraction in (0.0, 0.5, 0.8):
        chosen = []
        for row in cells:
            length = min(10.0, max(0.0, row["road_length_m"] - 10.0*row["cell_id"]))
            span = row["station_max_m"] - row["station_min_m"]
            ratio = span / length if length > 0 else 0.0
            if ratio + 1e-12 >= fraction:
                chosen.append(row)
        bands[str(fraction)] = {"cell_visits": len(chosen),
                               "roads": len({r["road_id"] for r in chosen}),
                               "directions": dict(sorted(Counter(str(r["direction"]) for r in chosen).items())),
                               "residual": distribution(r["residual_m"] for r in chosen)}
    return {"cells": summarize_cells(cells), "spatial_structure": spatial_structure(cells),
            "revisits": revisit_differences(cells), "models": analyze_models(cells) if cells else None,
            "station_span_sensitivity": {"definition": "Station range divided by physical cell length; no claim of uniform sampling, and no band is selected as the primary result", "bands": bands}}


def execute(dataset_root, output, graph_path):
    inputs = json.loads((HERE / "inputs.json").read_text())
    if inputs["schema"] != "road-residual-inputs-v1" or len(inputs["datasets"]) != 4:
        raise ValueError("Expected the fixed four-recording study")
    if len({d["dataset"] for d in inputs["datasets"]}) != 4:
        raise ValueError("Recordings must be unique")
    graph_bytes = Path(graph_path).read_bytes()
    graph_hash = hashlib.sha256(graph_bytes).hexdigest()
    if graph_hash != inputs["graph_sha256"]:
        raise ValueError(f"Pinned source hash mismatch: {graph_path}")
    graph = json.loads(graph_bytes)
    sources = {}
    for case in inputs["datasets"]:
        name = case["dataset"]
        sources[name] = {key: verified(Path(dataset_root)/name/filename, case[key]["sha256"])
                         for key, filename in (("reference", "reference_position.csv.gz"),
                                               ("manifest", "manifest.json"))}
    initial_sources = source_hashes()
    output = Path(output)
    output.mkdir(parents=True, exist_ok=False)
    try:
        cases, all_cells, all_nearest_cells = [], [], []
        for case in inputs["datasets"]:
            name = case["dataset"]
            reference = load_reference(Path(dataset_root)/name/"reference_position.csv.gz", case["reference"]["sha256"])
            rows = associate_reference(graph, reference)
            if len(rows) != len(reference) or any(a["t_s"] != b["t_s"] for a,b in zip(rows, reference)):
                raise ValueError("Association audit must preserve every input row in order")
            cells, breaks = cell_visits(rows, name)
            if not cells:
                raise ValueError(f"No eligible physical cells: {name}")
            write_rows(output/(name+".jsonl.gz"), rows)
            nearest_rows = nearest_agreement_rows(rows)
            nearest_cells, nearest_breaks = cell_visits(nearest_rows, name)
            secondary = {"selection": selection_summary(nearest_rows),
                         "traversal_breaks": nearest_breaks, **population_report(nearest_cells)}
            result = {"dataset": name,
                      "reference": reference_quality(reference, graph["bbox_south_west_north_east"]),
                      "selection": selection_summary(rows), "traversal_breaks": breaks,
                      **population_report(cells), "nearest_agreement": secondary}
            cases.append(result)
            all_cells.extend(cells)
            all_nearest_cells.extend(nearest_cells)
            print(f"{name}: {len(rows)} audited rows, {len(cells)} cell visits", flush=True)
            del reference, rows, nearest_rows
        write_rows(output/"cell-visits.jsonl.gz", all_cells)
        write_rows(output/"cell-visits-nearest-agreement.jsonl.gz", all_nearest_cells)
        pooled = population_report(all_cells)
        pooled["nearest_agreement"] = population_report(all_nearest_cells)
        if source_hashes() != initial_sources:
            raise ValueError("Study source changed during execution")
        verified(graph_path, inputs["graph_sha256"])
        for case in inputs["datasets"]:
            for key, filename in (("reference", "reference_position.csv.gz"), ("manifest", "manifest.json")):
                verified(Path(dataset_root)/case["dataset"]/filename, case[key]["sha256"])
        summary = {"schema": "road-residual-study-v1", "complete": True, "qualification_passed": True,
                   "qualification_scope": "Complete source-verified execution; model support is reported separately",
                   "research_date": "2026-12-15", "timezone": "America/Toronto",
                   "runtime": {"python": platform.python_version(), "numpy": np.__version__, "scipy": scipy.__version__},
                   "inputs": inputs, "verified_input_hashes": sources, "graph_sha256": graph_hash,
                   "source_sha256": initial_sources,
                   "interpretation": "Conditional, reference-derived associations. No identified map truth, calibrated noise, confidence coverage, or navigation correction.",
                   "sampling": "Every source reference row once; equal cell/visit weight for explanatory models",
                   "cohorts": {"primary": "Declared broad100m finite/heading/ambiguity diagnostic",
                               "secondary": "Selected candidate also belongs to the physically nearest distance ties; added after documented loop001 preflight",
                               "comparison": "Compare models on common support within a cohort. Cross-cohort differences change the observation population, not the navigation algorithm."},
                   "cases": cases, "pooled": pooled}
        write_json(output/"summary.json", summary)
        write_json(output/"manifest.json", {"schema": "road-residual-artifacts-v1", "files": {
            p.name: {"bytes": p.stat().st_size, "sha256": sha256(p)} for p in sorted(output.iterdir()) if p.is_file()}})
        return summary
    except Exception as error:
        # A late artifact-write failure must not leave a successful summary.
        (output/"summary.json").unlink(missing_ok=True)
        write_json(output/"failure.json", {"complete": False, "qualification_passed": False,
                                          "error_type": type(error).__name__, "message": str(error)})
        raise


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--datasets", type=Path, required=True, help="Directory containing the four pinned recording folders")
    parser.add_argument("--graph", type=Path, default=HERE.parent/"maps/road-graph.json")
    parser.add_argument("--output", type=Path, required=True, help="New output directory; existing directories are refused")
    args = parser.parse_args()
    execute(args.datasets, args.output, args.graph)


if __name__ == "__main__":
    main()
