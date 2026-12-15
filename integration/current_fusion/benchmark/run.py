"""Execute the labeled association suite and native outage diagnostics.

Every run uses a new output directory. Inputs, code, binaries, failed commands,
publication checks and all compared epochs remain attributable in summary.json.
"""
from __future__ import annotations

import argparse
from bisect import bisect_left
from collections import Counter
import csv
import gzip
import hashlib
import json
import math
import os
from pathlib import Path
import platform
import shutil
import struct
import subprocess
import sys
import time

import build
from fixtures import association_score, make_fixture, worlds
from labels import digest, load_reference
from matchers import match_trace, vertex_density_diagnostic

ROOT = Path(__file__).resolve().parent
PARENT = ROOT.parent
sys.path.insert(0, str(PARENT))
import evaluate
from prepare_map import _ecef, project_enu


def write_json(path, value):
    Path(path).write_text(json.dumps(value, indent=2, allow_nan=False) + "\n")


def archive_export(path):
    """Retain full evidence compactly, with the original and archive digests."""
    target = path.with_name(path.name + ".gz")
    original_digest = hashlib.sha256()
    original_bytes = path.stat().st_size
    with path.open("rb") as source, target.open("xb") as destination:
        with gzip.GzipFile(filename="", mode="wb", fileobj=destination, mtime=0,
                           compresslevel=6) as archive:
            for chunk in iter(lambda: source.read(1024 * 1024), b""):
                original_digest.update(chunk)
                archive.write(chunk)
    record = {"archive": target.name, "sha256": original_digest.hexdigest(),
              "original_bytes": original_bytes, "archive_sha256": digest(target),
              "archive_bytes": target.stat().st_size}
    path.unlink()
    return record


def execute(args, log, *, cwd=None, env=None):
    started = time.perf_counter()
    with Path(log).open("xb") as stream:
        outcome = subprocess.run([str(a) for a in args], cwd=cwd, env=env,
                                 stdout=stream, stderr=subprocess.STDOUT)
    result = {"command": [str(a) for a in args], "returncode": outcome.returncode,
              "wall_seconds": time.perf_counter() - started, "log": Path(log).name}
    if outcome.returncode:
        result["failure"] = Path(log).read_text(errors="replace")[-3000:]
    return result


def compile_tools(checkout, target, output):
    cargo = shutil.which("cargo") or str(Path.home() / ".cargo/bin/cargo")
    env = {**os.environ, "CARGO_TARGET_DIR": str(target)}
    args = [cargo, "+1.90.0", "build", "--release", "--locked", "-p", "fusion_tools",
            "--bin", "visualizer", "--example", "road_matcher_probe",
            "--example", "road_consistency_probe", "--example", "baseline_probe"]
    record = execute(args, output / "build.log", cwd=checkout, env=env)
    if record["returncode"]:
        raise RuntimeError(record["failure"])
    binaries = output / "bin"
    binaries.mkdir()
    for name in ("visualizer", "road_matcher_probe", "road_consistency_probe", "baseline_probe"):
        source = target / "release" / ("" if name == "visualizer" else "examples") / name
        shutil.copy2(source, binaries / name)
    return binaries, record


def native_matcher(binary, graph, observations, path):
    write_json(path, {"graph": graph, "observations": observations})
    return json.loads(subprocess.check_output([str(binary), str(path)], text=True))


def retain_matcher_result(result, path, observations):
    """Keep execution failures visible instead of scoring them as abstentions."""
    write_json(path, result)
    rows = result["rows"]
    if any(row.get("status") == "engine_failure" for row in rows):
        raise ValueError(f"Matcher execution failed; retained {path.name}")
    # Native serde_json and Python can decode the same decimal one ULP apart.
    # This is representation tolerance only; native prefix/state checks stay exact.
    aligned = len(rows) == len(observations) and all(
        math.isfinite(row["epoch_s"]) and math.isfinite(observation["epoch_s"])
        and abs(row["epoch_s"]-observation["epoch_s"])
        <= 2*max(math.ulp(row["epoch_s"]), math.ulp(observation["epoch_s"]))
        for row, observation in zip(rows, observations))
    if not aligned:
        raise ValueError(f"Matcher did not retain every input epoch in order: {path.name}")


def run_associations(binary, output):
    output.mkdir()
    results = []
    for name in worlds():
        fixture = make_fixture(name)
        graph, observations = fixture["graph"], fixture["observations"]
        case = output / name
        case.mkdir()
        write_json(case / "fixture.json", fixture)
        engines = {"current_native": native_matcher(binary, graph, observations, case / "native-input.json")}
        for mode in ("leuven_causal", "leuven_offline"):
            engines[mode] = match_trace(graph, observations, mode=mode)
        for engine, result in engines.items():
            retain_matcher_result(result, case / f"{engine}.json", observations)
        cut = len(observations) // 2
        prefix = native_matcher(binary, graph, observations[:cut], case / "native-prefix-input.json")
        retain_matcher_result(prefix, case / "native-prefix.json", observations[:cut])
        if prefix["rows"] != engines["current_native"]["rows"][:cut]:
            raise ValueError(f"Native matcher changed a published prefix in {name}")
        leuven_prefix = match_trace(graph, observations[:cut], mode="leuven_causal")
        retain_matcher_result(leuven_prefix, case / "leuven-prefix.json", observations[:cut])
        if leuven_prefix["rows"] != engines["leuven_causal"]["rows"][:cut]:
            raise ValueError(f"Leuven matcher changed a published prefix in {name}")
        changed = [dict(row) for row in observations]
        for row in changed[cut:]:
            row["position_en_m"] = [5000.0, -5000.0]
        changed_native = native_matcher(binary, graph, changed, case / "native-changed-suffix.json")
        changed_leuven = match_trace(graph, changed, mode="leuven_causal")
        retain_matcher_result(changed_native, case / "native-changed.json", changed)
        retain_matcher_result(changed_leuven, case / "leuven-changed.json", changed)
        if changed_native["rows"][:cut] != prefix["rows"] or changed_leuven["rows"][:cut] != leuven_prefix["rows"]:
            raise ValueError(f"Changed suffix altered published prefix in {name}")
        scores = {}
        for engine, result in engines.items():
            scores[engine] = association_score(result["rows"], fixture["labels"])
        results.append({"case": name, "label_kind": fixture["label_kind"], "scores": scores,
                        "prefix_invariance": True, "changed_suffix_invariance": True})
    return results


def baseline_bits(result):
    hashed = hashlib.sha256()
    for row in result["epochs"]:
        values = [row["epoch_s"], row["published_at_s"], *row["baseline_state"]]
        hashed.update(struct.pack("<" + "d" * len(values), *values))
    return hashed.hexdigest()


def published_prefix(result, until):
    """Compare only values already published; reference scoring is offline."""
    baseline, assisted, associations = [], [], []
    for row in result["epochs"]:
        if row["published_at_s"] <= until:
            baseline.append([row["epoch_s"], row["published_at_s"], row["baseline_state"]])
        if row.get("assisted_published_at_s") is not None and row["assisted_published_at_s"] <= until:
            assisted.append([row["epoch_s"], row["assisted_published_at_s"], row["assisted_state"]])
    for original in result["associations"]:
        if original["published_at_s"] > until:
            continue
        row = dict(original)
        if row.get("requested_at_s") is not None and row["requested_at_s"] > until:
            for key in ("requested_at_s", "update", "withheld_reason"):
                row.pop(key, None)
        if row.get("assisted_published_at_s") is not None and row["assisted_published_at_s"] > until:
            for key in ("assisted_published_at_s", "assisted_position_enu_m",
                        "assisted_position_covariance_enu_m2", "assisted_covariance_error"):
                row.pop(key, None)
        associations.append({k: v for k, v in row.items() if v is not None})
    return {"baseline": baseline, "assisted": assisted, "associations": associations}


def distribution(values):
    if not values:
        return None
    values = sorted(abs(value) for value in values)
    return {"count": len(values), "rmse": math.sqrt(sum(v*v for v in values)/len(values)),
            "p95": values[round(0.95*(len(values)-1))], "max": values[-1]}


def reference_series(samples, graph):
    times = [s["t_s"] for s in samples]
    positions = [project_enu([s["lat_deg"], s["lon_deg"], s["height_m"]],
                             graph["origin_lla_deg_m"])[:2] for s in samples]
    _, basis = map_frame(graph)
    velocities = []
    for sample in samples:
        lat, lon = math.radians(sample["lat_deg"]), math.radians(sample["lon_deg"])
        north = [-math.sin(lat)*math.cos(lon), -math.sin(lat)*math.sin(lon), math.cos(lat)]
        east = [-math.sin(lon), math.cos(lon), 0.0]
        down = [-math.cos(lat)*math.cos(lon), -math.cos(lat)*math.sin(lon), -math.sin(lat)]
        ecef = [sample["vn_mps"]*north[i] + sample["ve_mps"]*east[i] + sample["vd_mps"]*down[i] for i in range(3)]
        velocities.append([sum(a*b for a,b in zip(axis,ecef)) for axis in basis])
    return times, positions, velocities


def reference_at(series, epoch):
    times, positions, velocities = series
    index = bisect_left(times, epoch)
    if index < len(times) and times[index] == epoch:
        return positions[index], velocities[index]
    if index == 0 or index == len(times) or times[index] - times[index-1] > 0.25:
        return None
    weight = (epoch-times[index-1])/(times[index]-times[index-1])
    return tuple([[values[index-1][j]*(1-weight)+values[index][j]*weight for j in range(2)]
                  for values in (positions, velocities)])


def replay(binary, inputs, graph, sidecar, mode, prefix):
    write_json(prefix.with_suffix(".benchmark.json"), sidecar)
    args = [binary, "--generic-replay-dir", inputs, "--profile-only", "--export-run", prefix,
            "--road-benchmark", prefix.with_suffix(".benchmark.json")]
    if mode != "none":
        args += ["--road-map", graph, "--road-mode", mode]
    command = execute(args, prefix.with_suffix(".log"))
    if command["returncode"]:
        return None, command
    result = json.loads(prefix.with_suffix(".json").read_text())
    if result["schema"] != "road-replay-v1" or result["display_reduced"]:
        raise ValueError("Expected full-resolution native replay")
    evaluate.validate_csv_export(prefix.with_suffix(".csv"), result)
    command["exports"] = {extension: archive_export(prefix.with_suffix(extension))
                          for extension in (".json", ".csv")}
    return result, command


def replay_failures(result):
    """Do not qualify failed navigation or drop covariance reconstruction errors."""
    if result is None:
        return ["replay command failed"]
    failures = [f"{key}: {result[key]}" for key in ("association_failure", "assisted_failure")
                if result.get(key) is not None]
    for epoch in result["epochs"]:
        if epoch.get("baseline_state") is None or epoch.get("published_at_s") is None:
            failures.append(f"missing published baseline state at {epoch['epoch_s']}")
        if epoch.get("assisted_published_at_s") is not None and epoch.get("assisted_state") is None:
            failures.append(f"missing published assisted state at {epoch['epoch_s']}")
    for sample in result["associations"]:
        if sample.get("assisted_covariance_error") is not None:
            failures.append(f"assisted covariance at {sample['epoch_s']}: {sample['assisted_covariance_error']}")
        elif sample.get("assisted_published_at_s") is not None and (
                sample.get("assisted_position_enu_m") is None
                or sample.get("assisted_position_covariance_enu_m2") is None):
            failures.append(f"missing published assisted position/covariance at {sample['epoch_s']}")
    return failures


def derivative_input(source, destination, cutoff, *, changed_suffix=False, until_s=None):
    destination.mkdir()
    for path in sorted(source.glob("*.csv")):
        with path.open(newline="") as stream, (destination/path.name).open("x", newline="") as out:
            reader = csv.DictReader(stream)
            writer = csv.DictWriter(out, fieldnames=reader.fieldnames)
            writer.writeheader()
            for row in reader:
                t = float(row["t_s"])
                if until_s is not None and t > until_s:
                    continue
                if changed_suffix:
                    if t > cutoff and path.name == "imu.csv":
                        row["gz_radps"] = str(float(row["gz_radps"]) + 0.05)
                    if t > cutoff and path.name == "gnss.csv":
                        row["lat_deg"] = str(float(row["lat_deg"]) + 0.0001)
                elif t > cutoff:
                    continue
                writer.writerow(row)
    return {p.name: digest(p) for p in sorted(destination.glob("*.csv"))}


def window_metrics(result, window, graph, reference):
    start, end = window
    # Compare outputs actually available during the acquisition-time outage.
    # A buffered state with epoch < end may already contain resumed GNSS when
    # it is published after end. Reference errors still use the physical epoch.
    epochs = [e for e in result["epochs"] if start <= e["published_at_s"] < end]
    def aided_available(row):
        published = row.get("assisted_published_at_s")
        return published is not None and start <= published < end
    associations = [a for a in result["associations"] if start <= a["published_at_s"] < end]
    aided_associations = [a for a in result["associations"] if aided_available(a)]
    requests = [a for a in result["associations"] if a.get("requested_at_s") is not None
                and start <= a["requested_at_s"] < end]
    pairs = [e for e in epochs if e.get("baseline_reference_error_m") is not None
             and e.get("assisted_reference_error_m") is not None and aided_available(e)]
    baseline = [e["baseline_reference_error_m"] for e in epochs if e.get("baseline_reference_error_m") is not None]
    reference_errors = {"baseline": distribution(baseline),
                        "paired_baseline": distribution([e["baseline_reference_error_m"] for e in pairs]),
                        "assisted": distribution([e["assisted_reference_error_m"] for e in pairs]),
                        "paired_endpoint_baseline_m": pairs[-1]["baseline_reference_error_m"] if pairs else None,
                        "paired_endpoint_assisted_m": pairs[-1]["assisted_reference_error_m"] if pairs else None}
    coverage = {}
    kinematic = {}
    origin, basis = map_frame(graph)
    for arm in ("baseline", "assisted"):
        along, cross, heading = [], [], []
        for epoch in epochs:
            state = epoch.get(f"{arm}_state")
            if arm == "assisted" and not aided_available(epoch):
                continue
            truth = reference_at(reference, epoch["epoch_s"])
            if state is None or truth is None or math.hypot(*truth[1]) < 2.0:
                continue
            position = [sum(axis[i]*(state[i]-origin[i]) for i in range(3)) for axis in basis]
            velocity = [sum(axis[i]*state[3+i] for i in range(3)) for axis in basis]
            speed = math.hypot(*truth[1])
            tangent = [v/speed for v in truth[1]]
            error = [position[i]-truth[0][i] for i in range(2)]
            along.append(sum(error[i]*tangent[i] for i in range(2)))
            cross.append(-error[0]*tangent[1]+error[1]*tangent[0])
            if math.hypot(*velocity) >= 2.0:
                angle = math.atan2(velocity[0],velocity[1])-math.atan2(truth[1][0],truth[1][1])
                heading.append(math.degrees(math.atan2(math.sin(angle),math.cos(angle))))
        kinematic[arm] = {"along_track_m": distribution(along), "cross_track_m": distribution(cross),
                          "velocity_heading_deg": distribution(heading),
                          "direction": "Interpolated reference velocity in fixed map EN; reference speed >=2 m/s"}
        distances = []
        missing = missing_reference = unpublished = missing_covariance = covariance_errors = 0
        cohort = associations if arm == "baseline" else [a for a in result["associations"]
                  if start <= a["published_at_s"] < end or aided_available(a)]
        for sample in cohort:
            truth = reference_at(reference, sample["epoch_s"])
            position, cov = sample.get(f"{arm}_position_enu_m"), sample.get(f"{arm}_position_covariance_enu_m2")
            available = arm == "baseline" or aided_available(sample)
            if not available:
                position, cov = None, None
            missing_reference += truth is None
            if position is None or cov is None:
                if arm == "assisted" and not available:
                    unpublished += 1
                else:
                    missing_covariance += 1
            if arm == "assisted" and sample.get("assisted_covariance_error") is not None:
                covariance_errors += 1
            if truth is None or position is None or cov is None:
                missing += 1
                continue
            a, b, c = cov[0][0], (cov[0][1]+cov[1][0])*0.5, cov[1][1]
            determinant = a*c-b*b
            if a <= 0 or c <= 0 or determinant <= 0:
                raise ValueError("Non-positive horizontal covariance in benchmark export")
            dx, dy = [position[j]-truth[0][j] for j in range(2)]
            distances.append((c*dx*dx - 2*b*dx*dy + a*dy*dy)/determinant)
        coverage[arm] = {"samples": len(distances), "missing": missing,
                         "missing_reference": missing_reference, "unpublished_estimator": unpublished,
                         "missing_estimator_covariance": missing_covariance,
                         "explicit_covariance_errors": covariance_errors,
                         "fraction_in_gaussian_95pct_ellipse": sum(d <= 5.991464547 for d in distances)/len(distances) if distances else None,
                         "interpretation": "recorded-reference diagnostic; reference uncertainty is not included"}
    outcomes = [a for a in aided_associations if a.get("requested_at_s") is not None
                and a["requested_at_s"] < end]
    updates = Counter((s.get("update") or {}).get("status", "no_update") for s in outcomes)
    ages = [e["published_at_s"]-e["epoch_s"] for e in epochs]
    return {"window_s": window, "scoring_clock": "publication time; reference evaluated at physical state epoch",
            "navigation_epochs": len(epochs), "shadow_association_epochs": len(associations),
            "aided_covariance_epochs": len(aided_associations), "request_epochs": len(requests),
            "baseline_reference_epochs": len(baseline), "paired_reference_epochs": len(pairs),
            "missing_assisted_epochs": sum(e.get("assisted_state") is None or not aided_available(e) for e in epochs),
            "published_state_age_s": {"minimum": min(ages), "maximum": max(ages),
                                       "mean": sum(ages)/len(ages)} if ages else None,
            "paired_endpoint_time": {"epoch_s": pairs[-1]["epoch_s"],
                                      "baseline_published_at_s": pairs[-1]["published_at_s"],
                                      "assisted_published_at_s": pairs[-1]["assisted_published_at_s"]} if pairs else None,
            "reference_errors_m": reference_errors,
            "actual_applied_factors": updates["Applied"], "update_statuses": dict(updates),
            "withholding": dict(Counter(s.get("withheld_reason") for s in requests if s.get("withheld_reason"))),
            "known_road_admission": dict(Counter(s["known_road"]["admission"] for s in requests if s.get("known_road"))),
            "horizontal_coverage_diagnostic": coverage, "kinematic_errors": kinematic}


def map_frame(graph):
    lat, lon = map(math.radians, graph["origin_lla_deg_m"][:2])
    return _ecef(graph["origin_lla_deg_m"]), [[-math.sin(lon), math.cos(lon), 0.0],
             [-math.sin(lat)*math.cos(lon), -math.sin(lat)*math.sin(lon), math.cos(lat)]]


def outage_eligibility(result, case, metrics, *, assisted):
    """A full-duration claim requires a complete initialized, scored window."""
    start, end = case["mask_s"]
    limit = case["max_navigation_gap_s"]
    if not math.isfinite(limit) or limit <= 0:
        raise ValueError("Require a positive finite outage epoch-gap allowance")
    scored = [e for e in result["epochs"] if start <= e["published_at_s"] < end]
    times = [e["published_at_s"] for e in scored]
    initialization = result["epochs"][0]["epoch_s"] if result["epochs"] else None
    first_publication = result["epochs"][0].get("published_at_s") if result["epochs"] else None
    gaps = [b-a for a,b in zip(times, times[1:])]
    reasons = []
    if initialization is None or initialization >= start:
        reasons.append("navigation did not initialize before the outage")
    if first_publication is None or first_publication >= start:
        reasons.append("initialized navigation was not published before the outage")
    if not times:
        reasons.append("no initialized epochs inside the outage")
    else:
        if times[0]-start > limit or end-times[-1] > limit:
            reasons.append("navigation does not cover both outage boundaries")
        if any(gap <= 0 or gap > limit for gap in gaps):
            reasons.append("navigation has a nonmonotonic or excessive internal outage gap")
    if metrics["baseline_reference_epochs"] != len(times):
        reasons.append("reference unavailable for some baseline outage epochs")
    if assisted and metrics["paired_reference_epochs"] != len(times):
        reasons.append("paired reference unavailable for some aided outage epochs")
    return {"eligible": not reasons, "failure_reasons": reasons,
            "initialization_epoch_s": initialization, "initialization_published_at_s": first_publication,
            "max_navigation_gap_s": limit,
            "first_scored_epoch_s": scored[0]["epoch_s"] if scored else None,
            "last_scored_epoch_s": scored[-1]["epoch_s"] if scored else None,
            "first_publication_s": times[0] if times else None,
            "last_publication_s": times[-1] if times else None,
            "maximum_internal_gap_s": max(gaps, default=None),
            "baseline_reference_fraction": metrics["baseline_reference_epochs"]/len(times) if times else None,
            "paired_reference_fraction": metrics["paired_reference_epochs"]/len(times) if times else None}


def trace_observations(result, graph):
    """Use the same causal 1 Hz subset of map-free states for all comparators."""
    epochs = {e["epoch_s"]: e for e in result["epochs"]}
    _, basis = map_frame(graph)
    observations, next_time = [], -math.inf
    for sample in result["associations"]:
        t = sample["epoch_s"]
        if t < next_time:
            continue
        next_time = t + 1.0
        velocity = epochs[t]["baseline_state"][3:6]
        observations.append({"epoch_s": t, "available_s": sample["published_at_s"],
                             "position_en_m": sample["baseline_position_enu_m"],
                             "velocity_en_mps": [sum(a*b for a,b in zip(row,velocity)) for row in basis],
                             "covariance_en_m2": sample["baseline_position_covariance_enu_m2"]})
    return observations


def compare_recorded_matchers(binary, result, graph, output):
    observations = trace_observations(result, graph)
    comparisons = {"current_native": native_matcher(binary, graph, observations, output/"matcher-input.json")}
    for mode in ("leuven_causal", "leuven_offline"):
        comparisons[mode] = match_trace(graph, observations, mode=mode)
    for engine, comparison in comparisons.items():
        retain_matcher_result(comparison, output/f"matcher-{engine}.json", observations)
    return {"input_period_s": 1.0, "rows": len(observations),
            "road_identity_accuracy": None,
            "note": "No independent road labels; selections retained without real-world accuracy claim",
            "status_counts": {engine: dict(Counter(r["status"] for r in comparison["rows"]))
                              for engine, comparison in comparisons.items()}}


def recorded_case(binary, graph_path, graph, inputs, case, output, *, matcher_binary=None):
    output.mkdir()
    label_path = ROOT / case["labels"]
    labels = json.loads(label_path.read_text())
    if labels["sources"]["graph_sha256"] != digest(graph_path):
        raise ValueError("Label geometry differs from benchmark graph")
    if labels["sources"]["reference_sha256"] != digest(inputs / "reference_position.csv"):
        raise ValueError("Label reference differs from verified input")
    reference = reference_series(load_reference(inputs / "reference_position.csv"), graph)
    sidecar = {"schema": "road-benchmark-v1", "until_s": case["until_s"],
               "gnss_masks_s": [case["mask_s"]], "gnss_arrival_delay_s": 0.0}
    record = {**case, "label_sha256": digest(label_path), "arms": {}, "qualification_passed": True}
    raw_baseline = None
    for name in ("none", "current_all", "current_outage", "known_all", "known_outage"):
        config = dict(sidecar)
        if name.startswith("known"):
            config["known_roads"] = labels["known_roads"]
        if name.endswith("outage"):
            config["assist_from_s"] = case["mask_s"][0]
        result, command = replay(binary, inputs, graph_path, config,
                                 "none" if name == "none" else "assist", output / name)
        row = {"command": command, "success": False}
        record["arms"][name] = row
        if result is None:
            record["qualification_passed"] = False
            continue
        if not result["epochs"]:
            raise ValueError(f"No initialized epochs in {case['name']}/{name}")
        digest_bits = baseline_bits(result)
        if name == "none":
            raw_baseline = digest_bits
        elif digest_bits != raw_baseline:
            raise ValueError("Independent baseline or publication changed between arms")
        if name.endswith("outage"):
            for epoch in result["epochs"]:
                if epoch["epoch_s"] >= config["assist_from_s"]:
                    break
                a, b = epoch["baseline_state"], epoch["assisted_state"]
                if b is None or struct.pack("<23d", *a) != struct.pack("<23d", *b):
                    raise ValueError("Aiding-at-outage arm changed the pre-outage baseline")
        row.update(baseline_bits_sha256=digest_bits, output_sha256=command["exports"][".json"]["sha256"],
                   window=window_metrics(result, case["mask_s"], graph, reference),
                   association_failure=result["association_failure"], assisted_failure=result["assisted_failure"])
        row["failure_reasons"] = replay_failures(result)
        row["window"]["eligibility"] = outage_eligibility(result, case, row["window"], assisted=name != "none")
        row["failure_reasons"].extend(row["window"]["eligibility"]["failure_reasons"])
        row["success"] = not row["failure_reasons"]
        row["success"] &= row["window"]["navigation_epochs"] > 0 and row["window"]["baseline_reference_epochs"] > 0
        if name != "none" and row["window"]["missing_assisted_epochs"]:
            row["success"] = False
        record["qualification_passed"] &= row["success"]
        if name == "current_all" and matcher_binary:
            record["recorded_matcher_comparison"] = compare_recorded_matchers(matcher_binary, result, graph, output)
        del result
    return record


def check_replay_prefixes(binary, inputs, graph_path, case, output):
    output.mkdir()
    with (inputs/"gnss.csv").open(newline="") as stream:
        acquisition = next(float(row["t_s"]) for row in csv.DictReader(stream)
                           if float(row["t_s"]) >= case["mask_s"][0])
    # A visible fix is acquired just before the diagnostic outage and delivered
    # inside it. This is legitimate under an acquisition-time mask.
    config = {"schema": "road-benchmark-v1", "until_s": case["until_s"],
              "gnss_masks_s": [[acquisition+0.0005, acquisition+15.0005]],
              "gnss_arrival_delay_s": 0.001}
    full, command = replay(binary, inputs, graph_path, config, "assist", output/"full")
    commands = [command]
    if replay_failures(full) or not full["epochs"]:
        raise ValueError("Full causal replay did not produce initialized output")
    cutoffs = [full["epochs"][0]["published_at_s"]+0.5, acquisition+2.0]
    checks = []
    for index, cutoff in enumerate(cutoffs):
        expected = published_prefix(full, cutoff)
        if not expected["baseline"] or not expected["assisted"] or not expected["associations"]:
            raise ValueError("Prefix test requires published baseline, aided and association evidence")
        capped, outcome = replay(binary, inputs, graph_path, {**config, "until_s": cutoff},
                                 "assist", output/f"capped-{index}")
        commands.append(outcome)
        prefix_dir = output/f"prefix-input-{index}"
        prefix_hashes = derivative_input(inputs, prefix_dir, cutoff)
        truncated, outcome = replay(binary, prefix_dir, graph_path, config,
                                    "assist", output/f"truncated-{index}")
        commands.append(outcome)
        changed_dir = output/f"changed-input-{index}"
        changed_hashes = derivative_input(inputs, changed_dir, cutoff, changed_suffix=True,
                                          until_s=config["until_s"])
        changed, outcome = replay(binary, changed_dir, graph_path, config,
                                  "assist", output/f"changed-{index}")
        commands.append(outcome)
        for label, actual in (("capped", capped), ("truncated", truncated), ("changed", changed)):
            if replay_failures(actual) or published_prefix(actual, cutoff) != expected:
                write_json(output/f"expected-{index}.json", expected)
                write_json(output/f"actual-{label}-{index}.json", None if actual is None else published_prefix(actual, cutoff))
                raise ValueError(f"Published native prefix differs for {label} at {cutoff:.9f} s")
        checks.append({"cutoff_s": cutoff, "published_baseline_epochs": len(expected["baseline"]),
                       "published_assisted_epochs": len(expected["assisted"]),
                       "same_input_horizon": True, "physical_file_truncation": True,
                       "changed_future_sensor_data": True,
                       "prefix_input_sha256": prefix_hashes, "changed_input_sha256": changed_hashes})
    return {"checks": checks, "commands": commands, "benchmark": full["benchmark"],
            "comparison": "baseline, aided states, shadow associations, requests and covariance at their publication times; offline reference scoring excluded"}


def source_checksums():
    paths = list(ROOT.glob("*.py")) + list(ROOT.glob("*.rs"))
    paths += list((ROOT/"labels").glob("*.json"))
    paths += list((PARENT/"consistency").glob("*.py")) + list((PARENT/"consistency").glob("*.rs"))
    paths += [ROOT/"cases.json", PARENT/"requirements-benchmark.txt",
              PARENT/"patches/road-map-poc.patch", build.PATCH,
              PARENT/"prepare.py", PARENT/"prepare_map.py", PARENT/"evaluate.py",
              PARENT/"audit_association.py", PARENT/"upstream.json"]
    return {str(p.relative_to(PARENT)): digest(p) for p in sorted(paths)}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--build", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--target-dir", type=Path, help="Optional existing Cargo compilation cache")
    parser.add_argument("--case", action="append", help="Select a recorded case; default runs all four")
    parser.add_argument("--trials", type=int, default=4096)
    args = parser.parse_args()
    checkout, output = args.build.resolve(), args.output.resolve()
    manifest = json.loads((ROOT/"cases.json").read_text())
    names = {c["name"] for c in manifest["cases"]}
    if args.case and not set(args.case).issubset(names):
        parser.error(f"Unknown case; choose from {sorted(names)}")
    cases = [c for c in manifest["cases"] if not args.case or c["name"] in args.case]
    if output.exists():
        parser.error("Choose a new output directory")
    source = build.verify_benchmark(checkout)
    output.mkdir(parents=True)
    report = {"schema": "road-benchmark-results-v1", "complete": False,
              "qualification_passed": False, "source": source,
              "code_sha256": source_checksums(), "selection": manifest["selection"],
              "environment": {"python": sys.version, "platform": platform.platform()},
              "cases": [], "limitations": [
                  "Real road identities are provisional reference-supported diagnostics",
                  "Authored matcher fixtures are position traces, not GNSS/IMU simulation",
                  "Recorded reference uncertainty is unqualified; ellipse coverage is diagnostic",
                  "Association scores are not calibrated probabilities",
                  "No Barefoot or OSRM execution, external dataset validation, or MCU qualification"]}
    write_json(output/"summary.json", report)
    try:
        target = args.target_dir.resolve() if args.target_dir else checkout/"target"
        binaries, build_command = compile_tools(checkout, target, output)
        report["build_command"] = build_command
        report["binary_sha256"] = {p.name: digest(p) for p in binaries.iterdir()}
        graph_path = evaluate.verify_graph()
        graph = json.loads(graph_path.read_text())
        report["graph_sha256"] = digest(graph_path)
        report["association_cases"] = run_associations(binaries/"road_matcher_probe", output/"association")
        report["vertex_density_diagnostic"] = vertex_density_diagnostic()
        write_json(output/"association/vertex-density.json", report["vertex_density_diagnostic"])
        command = execute([sys.executable, PARENT/"consistency/run.py", "--output", output/"consistency",
                           "--trials", args.trials, "--seed", 20261214,
                           "--native-probe", binaries/"road_consistency_probe"], output/"consistency.log")
        report["consistency_command"] = command
        if command["returncode"]:
            raise RuntimeError("Consistency lab failed; inspect consistency.log")
        report["consistency"] = json.loads((output/"consistency/summary.json").read_text())
        if report["consistency"]["native_verification"]["passed"] is not True:
            raise ValueError("Native equation check did not pass")
        command = execute([binaries/"road_consistency_probe", "--singular-stress"],
                          output/"consistency/singular-stress.json")
        report["singular_stress_command"] = command
        if command["returncode"]:
            raise RuntimeError("Singular-prior stress diagnostic failed")
        stress = json.loads((output/"consistency/singular-stress.json").read_text())
        if (stress.get("schema") != "road-singular-stress-v1"
                or stress.get("passed") is not True
                or stress.get("known_limitation_reproduced") is not True
                or stress.get("rejections_preserve_prediction") is not True
                or stress.get("rows") != 67 or stress.get("control_applied_factors") != 0):
            raise ValueError("Singular-prior stress evidence is incomplete or unsafe")
        report["singular_stress"] = {k: v for k, v in stress.items() if k != "events"}
        inputs_root = output/"inputs"
        inputs_root.mkdir()
        inputs, input_records = {}, {}
        for case in cases:
            dataset = case["dataset"]
            if dataset not in inputs:
                src = checkout/"web/datasets"/dataset
                inputs[dataset] = inputs_root/dataset
                input_records[dataset] = evaluate.materialize_dataset(src, inputs[dataset], src/"manifest.json")
        report["inputs"] = input_records
        for index, case in enumerate(cases):
            print(f"Qualifying {case['name']}", flush=True)
            try:
                record = recorded_case(binaries/"visualizer", graph_path, graph, inputs[case["dataset"]], case,
                                       output/case["name"], matcher_binary=binaries/"road_matcher_probe" if index == 0 else None)
            except Exception as error:
                record = {**case, "qualification_passed": False, "error": f"{type(error).__name__}: {error}"}
            report["cases"].append(record)
            write_json(output/"summary.json", report)
        report["prefix_verification"] = check_replay_prefixes(
            binaries/"visualizer", inputs[cases[0]["dataset"]], graph_path, cases[0], output/"prefix")
        report["complete"] = True
        report["qualification_passed"] = all(c["qualification_passed"] for c in report["cases"])
    except Exception as error:
        report["error"] = f"{type(error).__name__}: {error}"
    finally:
        if report["code_sha256"] != source_checksums():
            report["qualification_passed"] = False
            report["source_changed_during_run"] = True
        write_json(output/"summary.json", report)
    print(json.dumps({key: report.get(key) for key in ("complete", "qualification_passed", "error")}, indent=2))
    raise SystemExit(0 if report["qualification_passed"] else 1)


if __name__ == "__main__":
    main()
