"""Create explicitly provisional road labels from retained reference positions.

This is a privileged diagnostic, not independent ground truth. It never changes
the map and never reads evaluated navigation estimates. Ambiguity, low speed,
missing geometry and the last unsupported interval remain explicit null labels.
"""

from __future__ import annotations

import argparse
import csv
import hashlib
import json
import math
from pathlib import Path
import sys

import numpy as np

PARENT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PARENT))
from audit_association import graph_geometry
from prepare_map import project_enu


def digest(path):
    with Path(path).open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def reference_labels(graph: dict, samples: list[dict], end_s: float, *,
                     period_s=0.5, min_speed_mps=3.0, max_distance_m=6.0,
                     max_heading_deg=30.0, min_competitor_margin_m=4.0) -> dict:
    if not math.isfinite(end_s) or end_s <= 0 or not math.isfinite(period_s) or period_s <= 0:
        raise ValueError("Require positive finite label horizon and sample period")
    if (not all(math.isfinite(v) for v in (min_speed_mps, max_distance_m, max_heading_deg, min_competitor_margin_m))
            or min_speed_mps <= 0 or max_distance_m <= 0 or not 0 < max_heading_deg <= 180
            or min_competitor_margin_m < 0):
        raise ValueError("Require finite valid speed, distance, heading and ambiguity thresholds")
    geom = graph_geometry(graph)
    selected, next_time = [], 0.0
    previous_t = -math.inf
    for sample in samples:
        t = sample["t_s"]
        if not math.isfinite(t) or t <= previous_t:
            raise ValueError("Reference timestamps must be finite and strictly increasing")
        previous_t = t
        if t < next_time or t >= end_s:
            continue
        next_time = t + period_s
        position = np.asarray(project_enu([sample["lat_deg"], sample["lon_deg"],
                                          sample["height_m"]], graph["origin_lla_deg_m"])[:2])
        # Reference NED velocity is rotated into the fixed map plane.
        lat, lon = math.radians(sample["lat_deg"]), math.radians(sample["lon_deg"])
        north = np.array([-math.sin(lat)*math.cos(lon), -math.sin(lat)*math.sin(lon), math.cos(lat)])
        east = np.array([-math.sin(lon), math.cos(lon), 0.0])
        down = np.array([-math.cos(lat)*math.cos(lon), -math.cos(lat)*math.sin(lon), -math.sin(lat)])
        velocity = geom["basis"] @ (north*sample["vn_mps"] + east*sample["ve_mps"] + down*sample["vd_mps"])
        speed = float(np.linalg.norm(velocity))
        row = {"start_s": t, "edge_id": None, "reason": "low_speed",
               "position_en_m": position.tolist(), "speed_mps": speed,
               "distance_m": None, "competitor_margin_m": None}
        if speed >= min_speed_mps:
            along = np.einsum("ij,ij->i", position - geom["start"], geom["tangent"])
            projection = geom["start"] + geom["tangent"] * np.clip(along, 0, geom["length"])[:, None]
            distances = np.linalg.norm(position - projection, axis=1)
            heading = np.arccos(np.clip(geom["tangent"] @ velocity / speed, -1, 1))
            valid = (along >= 0) & (along <= geom["length"]) & (heading <= math.radians(max_heading_deg))
            candidates = {}
            for k in np.flatnonzero(valid & (distances <= max_distance_m + min_competitor_margin_m)):
                chain = int(geom["chain"][k])
                if chain not in candidates or distances[k] < distances[candidates[chain]]:
                    candidates[chain] = int(k)
            ordered = sorted(candidates.values(), key=lambda k: (float(distances[k]), int(geom["edge"][k])))
            row["reason"] = "no_supported_reference_geometry"
            if ordered:
                k = ordered[0]
                distance = float(distances[k])
                margin = float(distances[ordered[1]] - distance) if len(ordered) > 1 else None
                row.update(distance_m=distance, competitor_margin_m=margin)
                if distance <= max_distance_m:
                    row["reason"] = "ambiguous_reference_geometry"
                    if margin is None or margin >= min_competitor_margin_m:
                        row.update(edge_id=graph["edges"][int(geom["edge"][k])]["id"],
                                   reason="provisional_reference_supported")
        selected.append(row)
    source = "reference_geometry_diagnostic_v1; not independently established road truth"
    intervals = []
    for i, row in enumerate(selected):
        end = min(end_s, row["start_s"] + period_s,
                  selected[i+1]["start_s"] if i+1 < len(selected) else end_s)
        if end > row["start_s"]:
            intervals.append({"start_s": row["start_s"], "end_s": end,
                              "edge_id": row["edge_id"], "source": source})
    return {"schema": "road-reference-labels-v1", "label_kind": "provisional_reference_diagnostic",
            "independently_verified_road_truth": False,
            "geometry_modified": False,
            "method": {"period_s": period_s, "min_speed_mps": min_speed_mps,
                       "max_distance_m": max_distance_m, "max_heading_deg": max_heading_deg,
                       "min_competitor_margin_m": min_competitor_margin_m},
            "limitations": ["Reference accuracy and sensor independence are unqualified",
                            "Each point label is held for at most the declared sample period",
                            "Missing and ambiguous samples remain unlabeled",
                            "These labels cannot establish a real-world wrong-road rate"],
            "known_roads": intervals, "audit": selected}


def load_reference(path):
    with Path(path).open(newline="") as stream:
        return [{k: float(v) for k, v in row.items()} for row in csv.DictReader(stream)]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--graph", type=Path, required=True)
    parser.add_argument("--reference", type=Path, required=True)
    parser.add_argument("--until", type=float, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    if args.output.exists():
        parser.error("Output already exists")
    result = reference_labels(json.loads(args.graph.read_text()), load_reference(args.reference), args.until)
    result["sources"] = {"graph_sha256": digest(args.graph), "reference_sha256": digest(args.reference)}
    args.output.write_text(json.dumps(result, indent=2, allow_nan=False) + "\n")


if __name__ == "__main__":
    main()
