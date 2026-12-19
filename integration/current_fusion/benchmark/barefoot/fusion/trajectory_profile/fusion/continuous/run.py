"""Replay the continuous correction state against the pinned full-rate baseline."""

from __future__ import annotations

import argparse
from collections import Counter
import gzip
import hashlib
import importlib.util
import json
import math
from pathlib import Path
import subprocess

from correction import (Correction, ProfileStream, POSITION_TIME_S, VELOCITY_TIME_S,
                        MAX_SPEED_MPS, TARGET_DELAY_S, TARGET_MAX_AGE_S)

HERE = Path(__file__).resolve().parent
FUSION = HERE.parents[2]
CURRENT = FUSION.parents[2]
spec = importlib.util.spec_from_file_location("previous_replay", HERE.parent / "run.py")
previous = importlib.util.module_from_spec(spec)
spec.loader.exec_module(previous)
common = previous.common
residual = common.residual


def load_comparison(path, expected_hash):
    data = gzip.decompress(path.read_bytes())
    if hashlib.sha256(data).hexdigest() != expected_hash:
        raise ValueError(f"Retained comparison differs: {path}")
    return json.loads(data)["cases"]


def corrected_rows(rows, samples, axes):
    stream = ProfileStream(samples)
    correction = Correction()
    trace, support = [], []
    target = None
    previous_epoch = None
    for i, row in enumerate(rows):
        epoch, published = row["epoch_s"], row["published_at_s"]
        if previous_epoch is not None:
            dt = epoch - previous_epoch
            old_offset = correction.offset
            correction.advance(dt, target)
            if math.dist(old_offset, correction.offset) > MAX_SPEED_MPS * dt + 1e-9:
                raise ValueError("Correction exceeded rate limit")
        # Messages available at this publication affect subsequent intervals.
        target = stream.observe(epoch, published)
        previous_epoch = epoch
        state = row["baseline_state"].copy()
        for j in range(3):
            state[j] += sum(axes[k][j] * correction.offset[k] for k in range(2))
            state[j+3] += sum(axes[k][j] * correction.velocity[k] for k in range(2))
        row["assisted_state"] = state
        row["assisted_published_at_s"] = published
        if math.hypot(*correction.velocity) > MAX_SPEED_MPS + 1e-9:
            raise ValueError("Correction velocity exceeded bound")
        support.append(target is not None)
        if i % 10 == 0 or i == len(rows)-1:
            trace.append([published, *correction.offset, *correction.velocity, target is not None])
    return trace, support, stream.accepted


def summarize(rows, trace, support, baseline, track, axes, window):
    def inside(t):
        return window is None or window[0] <= t < window[1]

    samples = [s for s in trace if inside(s[0])]
    updates = [math.hypot(b[1]-a[1], b[2]-a[2]) for a, b in zip(trace, trace[1:]) if inside(b[0])]
    speeds = [math.hypot(s[3], s[4]) for s in samples]
    held = [s for s in samples if not s[-1]]
    acceleration = [math.hypot(b[3]-a[3], b[4]-a[4])/(b[0]-a[0])
                    for a, b in zip(trace, trace[1:]) if inside(b[0]) and b[0]>a[0]]
    count = Counter(active for row, active in zip(rows, support) if inside(row["epoch_s"]))
    by_support = {}
    for name, active in (("registered", True), ("gap", False)):
        pairs = [(b, p) for state, b, p in zip(trace, baseline["samples"], track["samples"], strict=True)
                 if inside(state[0]) and state[-1] == active]
        by_support[name] = {"baseline": common.nearest.metrics([b for b, _ in pairs]),
                            "continuous": common.nearest.metrics([p for _, p in pairs])}
    return {"nearest": common.nearest.metrics(track["samples"], window),
            "nearest_by_support": by_support,
            "impulse": common.impulses(rows, axes, window),
            "offset_m": common.stats([math.hypot(s[1], s[2]) for s in samples]),
            "display_correction_increment_m": common.stats(updates),
            "correction_speed_mps": common.stats(speeds),
            "correction_acceleration_mps2": common.stats(acceleration),
            "unsupported_speed_mps": common.stats([math.hypot(s[3], s[4]) for s in held]),
            "supported_epochs": count[True], "unsupported_epochs": count[False],
            "separation": previous.separation(rows, axes, window)}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("upstream", "binary", "output"):
        parser.add_argument("--"+name, type=Path, required=True)
    args = parser.parse_args()
    upstream, binary, output = (getattr(args, k).resolve() for k in ("upstream", "binary", "output"))
    graph_path = CURRENT / "maps/road-graph.json"
    capture_path = HERE.parent / "evidence/capture-manifest.json"
    pins = json.loads(capture_path.read_text())
    old_summary = json.loads((HERE.parent / "evidence/summary.json").read_text())
    registration_summary = json.loads((HERE.parents[1] / "evidence/summary.json").read_text())
    old_views = load_comparison(HERE.parent / "evidence/comparison.json.gz", old_summary["comparison_sha256"])
    profiles = load_comparison(HERE.parents[1] / "evidence/comparison.json.gz", registration_summary["comparison_sha256"])
    input_pins = {c["dataset"]: c["inputs"] for c in json.loads((FUSION / "map_residuals/evidence/manifest.json").read_text())["cases"]}
    digest = common.digest
    upstream_revision = subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=upstream, text=True).strip()
    if upstream_revision != pins["source"]["upstream_revision"]:
        raise ValueError("Upstream recording checkout differs from the pinned revision")
    if digest(graph_path) != pins["graph_sha256"]:
        raise ValueError("Frozen graph changed")
    if digest(capture_path) != old_summary["capture_manifest_sha256"]:
        raise ValueError("Prior baseline manifest changed")
    graph = json.loads(graph_path.read_text())
    origin = common.prepare._ecef(graph["origin_lla_deg_m"])
    axes = common.basis(graph["origin_lla_deg_m"])
    index = common.nearest.SegmentIndex(graph["edges"])
    trafalgar = common.nearest.SegmentIndex([e for e in graph["edges"] if e["tags"].get("name") == "Trafalgar Road"])
    output.mkdir()
    report = {"model": "continuous horizontal output correction", "settings": {
        "position_time_s": POSITION_TIME_S, "velocity_time_s": VELOCITY_TIME_S,
        "max_correction_speed_mps": MAX_SPEED_MPS, "target_delay_s": TARGET_DELAY_S,
        "target_max_age_s": TARGET_MAX_AGE_S}, "baseline_evaluator_sha256": digest(binary),
        "upstream_revision": upstream_revision,
        "baseline_evaluator_matches_recorded_binary": digest(binary) == old_summary["binary_sha256"],
        "graph_sha256": digest(graph_path), "capture_manifest_sha256": digest(capture_path),
        "registration_comparison_sha256": registration_summary["comparison_sha256"],
        "previous_fusion_comparison_sha256": old_summary["comparison_sha256"], "cases": []}
    views = []
    for pin, profile, old, old_case in zip(pins["cases"], profiles, old_views, old_summary["cases"], strict=True):
        name, variant, mask = pin["dataset"], pin["variant"], pin["mask"]
        if (name, variant, mask) != (profile["dataset"], profile["variant"], profile["mask"]) or mask != old["mask"]:
            raise ValueError("Prior case identity differs")
        if (name, variant) != (old_case["dataset"], old_case["variant"]):
            raise ValueError("Prior fusion case identity differs")
        inputs = output / name / "inputs"
        if not inputs.exists():
            inputs.parent.mkdir()
            source = upstream / "web/datasets" / name
            if residual.evaluate.materialize_dataset(source, inputs, source / "manifest.json") != input_pins[name]:
                raise ValueError("Recording inputs changed")
        directory = output / name / variant
        directory.mkdir()
        exclusions = pin["excluded_late_gnss_s"]
        masks = [[t-1e-7, t+1e-7] for t in exclusions] or ([mask] if mask else [])
        config = {"schema": "road-benchmark-v1", "gnss_masks_s": masks, "gnss_arrival_delay_s": 0.}
        print(name, variant, flush=True)
        result, execution = residual.replay(binary, inputs, None, config, directory / "baseline")
        if result is None:
            raise RuntimeError(execution)
        rows = result["epochs"]
        bits = residual.baseline_bits(result)
        if bits != pin["baseline_bits_sha256"] or len(rows) != pin["navigation_epochs"]:
            raise ValueError("Baseline replay differs from the registration capture")
        baseline = common.display(rows, "baseline_state", "published_at_s", "Navigation baseline", index, origin, axes)
        if baseline != old["traces"][0]:
            raise ValueError("Prior baseline display differs")
        trace, support, accepted = corrected_rows(rows, profile["samples"], axes)
        track = common.display(rows, "assisted_state", "assisted_published_at_s", "Continuous profile", index, origin, axes)
        full = summarize(rows, trace, support, baseline, track, axes, None)
        focus = summarize(rows, trace, support, baseline, track, axes, mask) if mask else full
        record = {"dataset": name, "variant": variant, "mask": mask, "epochs": len(rows),
                  "baseline_bits_sha256": bits, "accepted_profile_targets": accepted,
                  "full": full, "focus": focus, "previous": old_case["arms"]}
        if name.startswith("covered-parking") and mask is None:
            road_track = common.display(rows, "assisted_state", "assisted_published_at_s", track["name"], trafalgar, origin, axes)
            record["trafalgar"] = {f"{a}-{b}": common.nearest.metrics(road_track["samples"], (a,b))
                                  for a,b in ((540,650),(1030,1070))}
            record["natural"] = {f"{a}-{b}": summarize(rows, trace, support, baseline, track, axes, (a,b))
                                 for a,b in ((1122.5,1250.),(1447.,1506.))}
        report["cases"].append(record)
        traces = [*old["traces"], track]
        metrics = [*old["metrics"], {**full["nearest"], "applied": accepted, "partial": False,
                   "focus_impulse_p99_m": focus["impulse"]["joint_m"]["p99"],
                   "focus_impulse_max_m": focus["impulse"]["joint_m"]["max"],
                   "focus_pair_rms_m": focus["separation"]["rms"],
                   "focus_map_step_max_m": focus["display_correction_increment_m"]["max"]}]
        if mask:
            metrics[-1]["mask_metrics"] = {"reference_errors_m": {"assisted": {"rmse": focus["nearest"]["rmse_m"]}}}
        impulse = {row[0]: row[2] for row in previous.kinematic_series(rows, axes)}
        separation = dict(previous.separation_series(rows, axes))
        diagnostics = {key: [row + [values[row[0]]] for row in old["diagnostics"][key]]
                       for key, values in (("impulse", impulse), ("separation", separation))}
        views.append({**old, "dataset": name + " · continuous profile", "traces": traces, "metrics": metrics,
                      "roads": common.road_geometry(graph, traces), "diagnostics": diagnostics,
                      "correction": trace, "status": "Causal continuous horizontal correction of the native INS/GNSS output. Map step: maximum correction increment at ~10 Hz, or direct injection for the EKF arms."})
        comparison = output / "comparison.json"
        comparison.write_text(json.dumps({"cases": views}, separators=(",", ":"), allow_nan=False))
        report["comparison_sha256"] = digest(comparison)
        (output / "summary.json").write_text(json.dumps(report, indent=2, allow_nan=False)+"\n")
        print("  RMS", round(focus["nearest"]["rmse_m"], 3), "impulse P99", round(focus["impulse"]["joint_m"]["p99"], 4),
              "max correction increment", round(focus["display_correction_increment_m"]["max"], 4), "targets", accepted, flush=True)


if __name__ == "__main__":
    main()
