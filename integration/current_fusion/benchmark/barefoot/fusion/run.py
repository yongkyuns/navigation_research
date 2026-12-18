"""Execute the three-arm causal Barefoot road-aiding experiment."""
from __future__ import annotations

import argparse
from bisect import bisect_right
from collections import Counter
import gzip
import json
import os
import platform
from pathlib import Path
import struct
import subprocess
import sys

HERE = Path(__file__).resolve().parent
BENCHMARK = HERE.parent.parent
sys.path.insert(0, str(BENCHMARK))
import run as benchmark
import build
from labels import digest, load_reference
import evaluate


def replay(binary, inputs, graph_path, config, mode, prefix):
    """Use the existing full-resolution replay/export validation."""
    benchmark.write_json(prefix.with_suffix(".benchmark.json"), config)
    args = [binary, "--generic-replay-dir", inputs, "--profile-only", "--export-run", prefix,
            "--road-benchmark", prefix.with_suffix(".benchmark.json")]
    if mode != "none":
        args += ["--road-map", graph_path, "--road-mode", "assist"]
    command = benchmark.execute(args, prefix.with_suffix(".log"))
    if command["returncode"]:
        raise RuntimeError(command.get("failure", "Replay failed"))
    json_path, csv_path = prefix.with_suffix(".json"), prefix.with_suffix(".csv")
    result = json.loads(json_path.read_text())
    if result["schema"] != "road-replay-v1" or result["display_reduced"]:
        raise ValueError("Expected full-resolution native replay")
    evaluate.validate_csv_export(csv_path, result)
    failures = benchmark.replay_failures(result)
    if failures:
        raise ValueError(f"{prefix.name}: {failures}")
    command["full_json_sha256"] = digest(json_path)
    json_path.unlink()
    csv_path.unlink()
    return result, command


def association_diagnostics(result, labels, window, *, barefoot):
    starts = [row["start_s"] for row in labels]
    counts = Counter()
    for row in result["associations"]:
        if not window[0] <= row["published_at_s"] < window[1]:
            continue
        selected = row["selected_edge_id"]
        counts["shadow_epochs"] += 1
        counts["admitted" if selected else "withheld"] += 1
        if barefoot:
            raw = row["barefoot"]["selected_edge_id"]
            counts["barefoot_selected" if raw else "barefoot_empty"] += 1
            if raw and not selected:
                counts["barefoot_geometry_rejected"] += 1
        index = bisect_right(starts, row["epoch_s"]) - 1
        label = labels[index] if index >= 0 else None
        if label and row["epoch_s"] < label["end_s"] and label["edge_id"] is not None:
            counts["provisional_labeled"] += 1
            counts["label_withheld" if selected is None else "label_agreement" if selected == label["edge_id"]
                   else "label_disagreement"] += 1
    return dict(counts)


def retain_window(path, result, window):
    start, end = window
    rows = {"epochs": [e for e in result["epochs"] if start <= e["published_at_s"] < end],
            "associations": [a for a in result["associations"] if start <= a["published_at_s"] < end
                             or start <= (a.get("requested_at_s") or -1) < end]}
    with path.open("xb") as raw:
        with gzip.GzipFile(filename="", fileobj=raw, mode="wb", mtime=0) as archive:
            archive.write(json.dumps(rows, separators=(",", ":"), allow_nan=False).encode())
    return digest(path)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--build", type=Path, required=True, help="Prepared and patched benchmark checkout")
    parser.add_argument("--binary", type=Path, required=True)
    parser.add_argument("--jar", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    checkout, binary, jar, output = (value.resolve() for value in (args.build, args.binary, args.jar, args.output))
    patch = HERE / "road-barefoot.patch"
    if subprocess.check_output(["git", "diff"], cwd=checkout) != patch.read_bytes():
        raise ValueError("Evaluator checkout does not match Barefoot patch")
    source = json.loads((checkout / "benchmark-build.json").read_text())
    if source["benchmark_tree"] != build.git(checkout, "write-tree", "--missing-ok"):
        raise ValueError("Prepared benchmark index differs")
    output.mkdir()
    classes = output / "classes"
    classes.mkdir()
    (classes / "barefoot-logback.xml").write_text('<configuration><root level="ERROR"/></configuration>')
    subprocess.run(["javac", "-cp", str(jar), "-d", str(classes), str(HERE / "BarefootFusion.java")], check=True)
    classpath = os.pathsep.join(map(str, (classes, jar)))
    # Use the exact retained benchmark graph. Platform libm can round a few
    # regenerated vertices differently at the micrometre serialization precision.
    graph_path = BENCHMARK.parent / "maps/road-graph.json"
    original = json.loads((BENCHMARK / "evidence/summary.json").read_text())
    if digest(graph_path) != original["graph_sha256"]:
        raise ValueError("Frozen map differs from the previously executed benchmark")
    graph = json.loads(graph_path.read_text())
    cases = json.loads((BENCHMARK / "cases.json").read_text())["cases"]
    dataset = checkout / "web/datasets" / cases[0]["dataset"]
    inputs = output / "inputs"
    input_record = evaluate.materialize_dataset(dataset, inputs, dataset / "manifest.json")
    if input_record != original["inputs"][cases[0]["dataset"]]:
        raise ValueError("Dataset differs from original benchmark inputs")
    reference = benchmark.reference_series(load_reference(inputs / "reference_position.csv"), graph)
    report = {"complete": False, "source": source, "patch_sha256": digest(patch), "binary_sha256": digest(binary),
              "barefoot_commit": "97f1c03e5df96ef2571f8af443fc6dc39e8b217d", "jar_sha256": digest(jar),
              "graph_sha256": digest(graph_path), "inputs": input_record, "java_adapter_sha256": digest(HERE / "BarefootFusion.java"),
              "runner_sha256": digest(Path(__file__)),
              "environment": {"python": sys.version, "platform": platform.platform(),
                              "java": subprocess.check_output(["java", "-version"], stderr=subprocess.STDOUT, text=True).strip()},
              "settings": {"sigma_m": 5.0, "radius_m": 40.0}, "cases": [], "prefix_verification": {}}
    def save():
        benchmark.write_json(output / "summary.json", report)
    save()
    for case in cases:
        print(case["name"], flush=True)
        directory = output / case["name"]
        directory.mkdir()
        label_path = BENCHMARK / case["labels"]
        labels = json.loads(label_path.read_text())
        if (labels["sources"]["graph_sha256"] != report["graph_sha256"] or
                labels["sources"]["reference_sha256"] != digest(inputs / "reference_position.csv")):
            raise ValueError("Diagnostic labels have different graph/reference lineage")
        config = {"schema": "road-benchmark-v1", "until_s": case["until_s"],
                  "gnss_masks_s": [case["mask_s"]], "gnss_arrival_delay_s": 0.0}
        record = {"case": case["name"], "mask_s": case["mask_s"], "label_sha256": digest(label_path), "arms": {}}
        report["cases"].append(record)
        baseline = None
        for arm in ("none", "native", "barefoot"):
            sidecar = dict(config)
            if arm != "none":
                sidecar["assist_from_s"] = case["mask_s"][0]
            if arm == "barefoot":
                sidecar["barefoot_classpath"] = classpath
            result, command = replay(binary, inputs, graph_path, sidecar, arm, directory / arm)
            bits = benchmark.baseline_bits(result)
            if arm == "none":
                baseline = bits
            elif baseline != bits:
                raise ValueError("Independent baseline changed across arms")
            if arm != "none":
                for epoch in result["epochs"]:
                    if epoch["epoch_s"] >= case["mask_s"][0]:
                        break
                    if epoch["assisted_state"] is None or struct.pack("<23d", *epoch["baseline_state"]) != struct.pack("<23d", *epoch["assisted_state"]):
                        raise ValueError("Aided state changed before outage")
            metrics = benchmark.window_metrics(result, case["mask_s"], graph, reference)
            eligibility = benchmark.outage_eligibility(result, case, metrics, assisted=arm != "none")
            if not eligibility["eligible"] or (arm != "none" and metrics["missing_assisted_epochs"]):
                raise ValueError(f"Incomplete outage window: {arm} {eligibility}")
            record["arms"][arm] = {"command": command, "baseline_bits_sha256": bits, "window": metrics,
                                  "eligibility": eligibility, "rows_sha256": retain_window(directory / f"{arm}-window.json.gz", result, case["mask_s"])}
            if arm != "none":
                record["arms"][arm]["association_diagnostics"] = association_diagnostics(
                    result, labels["known_roads"], case["mask_s"], barefoot=arm == "barefoot")
            save()
            errors = metrics["reference_errors_m"]
            print(arm, errors["baseline" if arm == "none" else "assisted"]["rmse"], metrics["actual_applied_factors"], flush=True)
            if arm == "barefoot" and case in (cases[0], cases[-1]):
                # A future change can affect later outputs, but never an earlier
                # published matcher decision, correction request or filter state.
                cut = sum(case["mask_s"]) / 2
                expected = benchmark.published_prefix(result, cut)
                checks = []
                for name, changed in (("truncated", False), ("changed", True)):
                    derivative = output / f"{case['name']}-prefix-{name}"
                    hashes = benchmark.derivative_input(inputs, derivative, cut,
                                                        changed_suffix=changed, until_s=case["until_s"])
                    probe_config = dict(sidecar)
                    if not changed:
                        probe_config["until_s"] = cut
                    probe, probe_command = replay(binary, derivative, graph_path, probe_config, arm, directory / name)
                    if benchmark.published_prefix(probe, cut) != expected:
                        raise ValueError(f"Barefoot replay changed published prefix: {name}")
                    checks.append({"kind": name, "input_sha256": hashes, "command": probe_command})
                report["prefix_verification"][case["name"]] = {"cutoff_s": cut, "passed": True, "checks": checks}
                save()
    report["complete"] = True
    save()


if __name__ == "__main__":
    main()
