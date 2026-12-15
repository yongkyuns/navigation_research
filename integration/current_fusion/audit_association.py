"""Report map support and cell-history demand from existing evaluator exports.

This optional report tool requires NumPy (tested with 2.3.5). It does not run or
modify a filter, select roads, or read reference positions/error fields for its
calculations. Geometry uses the exported independent baseline only. An export's
stored candidates supply its causal continuity/ambiguity decision.

Example against a complete run:
  python3 integration/current_fusion/audit_association.py \
    --run-dir runs/current-fusion \
    --window covered-parking-urban-drive-gnss-outage-001:1122.5:1250 \
    --window covered-parking-urban-drive-gnss-outage-001:1447:1506 \
    --output runs/current-fusion/association-audit.json

Repeat --replay DATASET=PATH to select files or override a run-directory member.
The output refuses an existing file. Missing recordings are not inferred.
"""

from __future__ import annotations

import argparse
from collections import Counter
import hashlib
import json
import math
from pathlib import Path
import platform
import sys

try:
    import numpy as np
except ImportError as error:
    raise SystemExit("The optional association report requires NumPy; install it in a report environment.") from error

ROOT = Path(__file__).resolve().parent


def sha256(path: Path) -> str:
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def cell(sample: dict) -> tuple[int, int] | None:
    selected = sample.get("selected_edge_id")
    if selected is None:
        return None
    candidate = next(c for c in sample["candidates"] if c["edge_id"] == selected)
    return tuple(math.floor(value / 10.0) for value in candidate["point_enu_m"])


def graph_geometry(graph: dict) -> dict:
    """Group degree-two continuations exactly as the research road matcher does."""
    edges = graph["edges"]
    ids = {edge["id"]: i for i, edge in enumerate(edges)}
    successors = [[] for _ in edges]
    predecessors = [[] for _ in edges]
    for i, edge in enumerate(edges):
        for key in edge["successors"]:
            j = ids[key]
            target = edges[j]
            if (target["end_node_id"] == edge["start_node_id"]
                    and target["points_enu_m"] == edge["points_enu_m"][::-1]):
                continue
            successors[i].append(j)
            predecessors[j].append(i)

    def continuation(i: int) -> int | None:
        if len(successors[i]) != 1:
            return None
        j = successors[i][0]
        same = all(edges[i].get(k) == edges[j].get(k)
                   for k in ("highway", "layer", "half_width_m"))
        return j if len(predecessors[j]) == 1 and same else None

    starts = [i for i in range(len(edges)) if len(predecessors[i]) != 1
              or continuation(predecessors[i][0]) != i] + list(range(len(edges)))
    edge_chain = [None] * len(edges)
    chains = 0
    for start in starts:
        if edge_chain[start] is not None:
            continue
        i = start
        while True:
            edge_chain[i] = chains
            following = continuation(i)
            if following is None or edge_chain[following] is not None:
                break
            i = following
        chains += 1
    a, b, edge_ids, chain_ids, widths = [], [], [], [], []
    for i, edge in enumerate(edges):
        for begin, end in zip(edge["points_enu_m"], edge["points_enu_m"][1:]):
            a.append(begin)
            b.append(end)
            edge_ids.append(i)
            chain_ids.append(edge_chain[i])
            widths.append(edge["half_width_m"])
    a, b = np.asarray(a), np.asarray(b)
    length = np.linalg.norm(b - a, axis=1)
    tangent = (b - a) / length[:, None]
    lat, lon = np.deg2rad(graph["origin_lla_deg_m"][:2])
    basis = np.array([[-math.sin(lon), math.cos(lon), 0.0],
                      [-math.sin(lat)*math.cos(lon), -math.sin(lat)*math.sin(lon), math.cos(lat)]])
    return {"start": a, "length": length, "tangent": tangent,
            "normal": np.stack((-tangent[:, 1], tangent[:, 0]), axis=1),
            "edge": np.asarray(edge_ids), "chain": np.asarray(chain_ids),
            "half_width": np.asarray(widths), "basis": basis, "chains": chains}


def geometry_sample(sample: dict, velocity: np.ndarray, graph: dict, geom: dict) -> dict:
    position = np.asarray(sample["baseline_position_enu_m"])
    covariance = np.asarray(sample["baseline_position_covariance_enu_m2"])
    speed = float(np.linalg.norm(velocity))
    tangent, normal, length = geom["tangent"], geom["normal"], geom["length"]
    raw_along = np.einsum("ij,ij->i", position - geom["start"], tangent)
    projected = geom["start"] + tangent * np.clip(raw_along, 0, length)[:, None]
    separation = np.linalg.norm(position - projected, axis=1)
    nearest = int(np.argmin(separation))
    # Direction duplicates have the same physical geometry. Choose the better
    # heading only among numerically equal nearest-distance diagnostics.
    ties = np.flatnonzero(np.abs(separation - separation[nearest]) < 1e-7)
    if speed >= 2.0:
        nearest = int(ties[np.argmax(tangent[ties] @ velocity)])
    variance = np.einsum("ij,jk,ik->i", normal, covariance, normal) + graph["map_horizontal_sigma_m"]**2
    distance_gate = geom["half_width"] + 3*np.sqrt(np.maximum(variance, 0.0))
    interior = (raw_along >= 0.0) & (raw_along <= length)
    heading_angle = (np.arccos(np.clip(tangent @ velocity / speed, -1, 1))
                     if speed >= 2.0 else np.zeros(len(length)))
    compatible = interior & (variance >= 0.0) & (separation <= distance_gate) & (heading_angle <= math.pi/3)
    cross = np.einsum("ij,ij->i", position - projected, normal)
    cost = cross**2 / (variance + geom["half_width"]**2/3) + (heading_angle/0.35)**2
    radius = float(geom["half_width"].max() + 3*math.sqrt(
        max(float(np.trace(covariance)) + graph["map_horizontal_sigma_m"]**2, 0.0)))
    # A compatible leg must be within this radius. Search all graph legs for
    # distance diagnostics, then retain the nearest projection of each chain.
    nearest_by_chain = {}
    for k in np.flatnonzero(separation <= radius):
        chain = int(geom["chain"][k])
        old = nearest_by_chain.get(chain)
        key = (float(separation[k]), not bool(compatible[k]), float(cost[k]))
        if old is None or key < old[0]:
            nearest_by_chain[chain] = (key, int(k))
    local = np.array([value[1] for value in nearest_by_chain.values()], dtype=int)
    if not len(local):
        cause = "outside_search_radius"
    elif not np.any(separation[local] <= distance_gate[local]):
        cause = "outside_distance_gate"
    elif not np.any((separation[local] <= distance_gate[local]) & interior[local]):
        cause = "endpoint_extrapolation"
    elif not np.any(compatible[local]):
        cause = "heading_gate"
    elif sample.get("selected_edge_id") is not None:
        cause = "supported"
    elif sample["candidates"]:
        cause = "ambiguous_or_other_exported_withholding"
    else:
        cause = "continuity_or_other_exported_withholding"
    if sample.get("selected_edge_id") is not None and cause != "supported":
        raise ValueError(f"Geometry audit disagrees with selected corridor at {sample['epoch_s']}")
    edge = graph["edges"][int(geom["edge"][nearest])]
    return {"epoch_s": sample["epoch_s"], "cause": cause,
            "exported_reason": sample["reason"], "selected_edge_id": sample.get("selected_edge_id"),
            "nearest_distance_m": float(separation[nearest]),
            "nearest_endpoint_excess_m": float(max(-raw_along[nearest], raw_along[nearest]-length[nearest], 0)),
            "nearest_heading_deg": math.degrees(float(heading_angle[nearest])) if speed >= 2 else None,
            "speed_mps": speed, "position_covariance_sqrt_trace_m": float(np.sqrt(np.trace(covariance))),
            "nearest_normal_distance_gate_m": float(distance_gate[nearest]),
            "nearest_edge_id": edge["id"], "nearest_way_id": edge["source_way_id"],
            "nearest_highway": edge["highway"], "nearest_tags": edge.get("tags", {}),
            "baseline_position_enu_m": position.tolist()}


def distribution(values: list[float]) -> dict:
    array = np.asarray(values)
    return {"min": float(np.min(array)), "p50": float(np.median(array)),
            "p95": float(np.quantile(array, .95, method="linear")), "max": float(np.max(array))}


def window_report(samples: list[dict], rows: list[dict], start: float, end: float) -> dict:
    samples = [s for s in samples if start <= s["epoch_s"] <= end]
    rows = [r for r in rows if start <= r["epoch_s"] <= end]
    if not rows:
        raise ValueError(f"No association samples within requested window {start}:{end}")
    ways = Counter((r["nearest_way_id"], r["nearest_highway"], r["nearest_tags"].get("service"),
                    r["nearest_tags"].get("name")) for r in rows)
    ranges = []
    active = False
    for sample in samples:
        if sample.get("selected_edge_id") is None:
            active = False
        else:
            if not active:
                ranges.append({"start_s": sample["epoch_s"], "end_s": sample["epoch_s"], "samples": 0})
            ranges[-1]["end_s"] = sample["epoch_s"]
            ranges[-1]["samples"] += 1
            active = True
    return {"start_s": start, "end_s": end, "association_samples": len(samples),
            "supported_samples": sum(s.get("selected_edge_id") is not None for s in samples),
            "distinct_proposed_cells": len({c for s in samples if (c := cell(s)) is not None}),
            "geometric_causes": dict(sorted(Counter(r["cause"] for r in rows).items())),
            "exported_reasons": dict(sorted(Counter(s["reason"] for s in samples).items())),
            "updates": dict(sorted(Counter(s["update"]["status"] for s in samples if s.get("update")).items())),
            "distributions": {key: distribution([r[key] for r in rows]) for key in (
                "nearest_distance_m", "speed_mps", "position_covariance_sqrt_trace_m", "nearest_normal_distance_gate_m")},
            "nearest_ways": [{"way_id": key[0], "highway": key[1], "service": key[2], "name": key[3], "samples": count}
                             for key, count in ways.most_common()],
            "support_ranges_s": ranges,
            "key_samples": {"first": rows[0], "middle": min(rows, key=lambda r: abs(r["epoch_s"]-(start+end)/2)),
                            "last": rows[-1], "farthest_from_map": max(rows, key=lambda r: r["nearest_distance_m"])}}


def audit_recording(dataset: str, path: Path, intervals: list[tuple[float, float]], graph: dict, geom: dict) -> tuple[dict, set]:
    with path.open() as stream:
        replay = json.load(stream)
    if replay.get("schema") != "road-replay-v1" or replay.get("display_reduced"):
        raise ValueError(f"Expected a full-resolution road-replay-v1 export: {path}")
    samples = replay["associations"]
    used = set()
    first_513th = None
    for sample in samples:
        if (value := cell(sample)) is not None:
            used.add(value)
            if len(used) == 513 and first_513th is None:
                first_513th = sample["epoch_s"]
    chosen = [s for s in samples if any(a <= s["epoch_s"] <= b for a, b in intervals)]
    times = {s["epoch_s"] for s in chosen}
    velocities = {e["epoch_s"]: geom["basis"] @ np.asarray(e["baseline_state"][3:6])
                  for e in replay["epochs"] if e["epoch_s"] in times}
    rows = [geometry_sample(s, velocities[s["epoch_s"]], graph, geom) for s in chosen]
    applied = [s["epoch_s"] for s in samples if (s.get("update") or {}).get("status") == "Applied"]
    full = [s["epoch_s"] for s in samples if (s.get("update") or {}).get("status") == "HistoryFull"]
    return {"dataset": dataset, "input_path": str(path), "input_sha256": sha256(path),
            "mode": replay["mode"], "association_samples": len(samples),
            "supported_samples": sum(s.get("selected_edge_id") is not None for s in samples),
            "distinct_proposed_cells": len(used), "first_513th_distinct_proposed_cell_s": first_513th,
            "updates": dict(sorted(Counter(s["update"]["status"] for s in samples if s.get("update")).items())),
            "last_applied_epoch_s": applied[-1] if applied else None,
            "first_history_full_epoch_s": full[0] if full else None,
            "windows": [window_report(samples, rows, a, b) for a, b in intervals]}, used


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run-dir", type=Path)
    parser.add_argument("--replay", action="append", default=[], metavar="DATASET=PATH")
    parser.add_argument("--window", action="append", default=[], metavar="DATASET:START:END")
    parser.add_argument("--graph", type=Path, default=ROOT / "maps/road-graph.json")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    if args.output.exists():
        parser.error(f"Refusing to overwrite existing output: {args.output}")
    paths = {p.parent.name: p for p in args.run_dir.glob("*/assist.json")} if args.run_dir else {}
    for value in args.replay:
        dataset, path = value.split("=", 1)
        paths[dataset] = Path(path)
    if not paths:
        parser.error("Provide --run-dir or at least one --replay DATASET=PATH")
    windows = {dataset: [] for dataset in paths}
    for value in args.window:
        dataset, begin, finish = value.split(":")
        begin, finish = float(begin), float(finish)
        if dataset not in paths or not math.isfinite(begin) or not math.isfinite(finish) or begin > finish:
            parser.error(f"Invalid window or missing dataset: {value}")
        windows[dataset].append((begin, finish))
    with args.graph.open() as stream:
        graph = json.load(stream)
    geom = graph_geometry(graph)
    recordings, union = [], set()
    for dataset, path in sorted(paths.items()):
        record, cells = audit_recording(dataset, path, windows[dataset], graph, geom)
        recordings.append(record)
        union.update(cells)
    report = {
        "schema": "current-fusion-association-audit-v1",
        "method": {
            "reference_inputs_used": False,
            "reference_exclusion": "No reference positions or reference-error fields enter any calculation. Geometry uses exported map-free position, velocity and covariance plus the frozen graph.",
            "canonical_cell": "floor(east_m/10), floor(north_m/10) of each selected candidate point; unique cells count once per recording regardless of update status.",
            "nearest_geometry": "Finite Euclidean projection; nearest leg per canonical degree-two chain is selected before corridor and heading gates. For physical-nearest diagnostics only, distance ties within 1e-7 m prefer the smaller heading difference.",
            "search_radius_m": "max_half_width + 3*sqrt(trace(P_en) + map_sigma^2)",
            "normal_distance_gate_m": "half_width + 3*sqrt(n^T P_en n + map_sigma^2)",
            "endpoint_gate": "Unclamped along-leg projection must be between 0 and leg length, inclusive.",
            "heading_gate": "At speed >= 2 m/s, angle between directed tangent and velocity must be <= 60 degrees; otherwise heading is unused.",
            "continuity_and_ambiguity": "Causal decisions are taken from the original exported candidates/selection; this report does not rerun or change the matcher.",
            "percentiles": "NumPy linear interpolation; p50 is the median.",
            "evidence_limit": "Limited support for the baseline trace does not by itself distinguish missing parking-interior geometry from navigation error; it is not evidence of surveyed road accuracy.",
        },
        "execution": {"python": platform.python_version(), "numpy": np.__version__,
                      "script_sha256": sha256(Path(__file__)), "arguments": sys.argv[1:]},
        "graph": {"input_path": str(args.graph), "sha256": sha256(args.graph),
                  "edges": len(graph["edges"]), "chains": geom["chains"], "legs": len(geom["length"]),
                  "map_horizontal_sigma_m": graph["map_horizontal_sigma_m"]},
        "recordings": recordings,
        "distinct_proposed_cells_union": len(union),
        "maximum_distinct_proposed_cells_per_recording": max(r["distinct_proposed_cells"] for r in recordings),
        "capacity_interpretation": "History resets for each replay. Capacity for these recordings must cover the per-recording maximum, not the union. Omitted recordings are unmeasured.",
    }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open("x") as stream:
        json.dump(report, stream, indent=2, allow_nan=False)
        stream.write("\n")
    print(f"Wrote {args.output}; {len(recordings)} recordings; maximum {report['maximum_distinct_proposed_cells_per_recording']} proposed cells")


if __name__ == "__main__":
    main()
