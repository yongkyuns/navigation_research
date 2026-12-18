"""Evaluate the zero-width factor on the same full recordings and outdoor masks."""
from __future__ import annotations

import argparse
import gzip
import json
import math
import os
from pathlib import Path
import statistics
import struct
import subprocess
import sys

HERE = Path(__file__).resolve().parent
FUSION = HERE.parent
sys.path.insert(0, str(FUSION / "map_view"))
from full_drive import (CURRENT, BENCHMARK, benchmark, evaluate, fusion,
                        distribution, references)
from retain_full_map import samples
from prepare import sha


def lateral_diagnostics(associations, mask=None):
    baseline, aided, steps = [], [], []
    for row in associations:
        t = row.get("assisted_published_at_s")
        if t is None or (mask and not mask[0] <= t < mask[1]):
            continue
        selected = row.get("selected_edge_id")
        candidate = next((c for c in row["candidates"] if c["edge_id"] == selected), None)
        position = row.get("assisted_position_enu_m")
        update = row.get("update") or {}
        if update.get("status") == "Applied" and update.get("position_step_m") is not None:
            steps.append(update["position_step_m"])
        if candidate is None or position is None:
            continue
        start, end = candidate["segment_enu_m"]
        tangent = candidate["tangent_enu"]
        delta = [position[i]-start[i] for i in range(2)]
        along = sum(a*b for a,b in zip(tangent,delta))
        if not 0 <= along <= math.dist(start,end):
            continue
        baseline.append(abs(candidate["cross_track_m"]))
        aided.append(abs(-tangent[1]*delta[0]+tangent[0]*delta[1]))
    return {"paired_finite_selected_segments": len(aided),
            "baseline_centerline_offset_m": benchmark.distribution(baseline),
            "aided_centerline_offset_m": benchmark.distribution(aided),
            "applied_step_count": len(steps), "applied_step_median_m": statistics.median(steps) if steps else None,
            "applied_step_max_m": max(steps, default=None)}


def replay_allow_failure(binary, inputs, graph, config, arm, prefix):
    try:
        result, command = fusion.replay(binary, inputs, graph, config, arm, prefix)
        return result, command, []
    except Exception as error:
        json_path, csv_path = prefix.with_suffix(".json"), prefix.with_suffix(".csv")
        if not json_path.is_file() or not csv_path.is_file():
            return None, {}, [str(error)]
        result = json.loads(json_path.read_text())
        evaluate.validate_csv_export(csv_path, result)
        command = {"full_json_sha256": sha(json_path)}
        json_path.unlink(); csv_path.unlink()
        failures = benchmark.replay_failures(result)
        if not failures:
            raise
        return result, command, failures


def retained_compare(case, arm, result):
    old_path = FUSION / "evidence" / case["name"] / f"{arm}-window.json.gz"
    with gzip.open(old_path, "rt") as stream:
        old = json.load(stream)["associations"]
    start, end = case["mask_s"]
    wanted = {r["epoch_s"]: r for r in old if start <= r["published_at_s"] < end}
    actual = {r["epoch_s"]: r for r in result["associations"] if start <= r["published_at_s"] < end}
    fields = ("epoch_s", "published_at_s", "selected_edge_id", "reason", "barefoot", "candidates")
    if wanted.keys() != actual.keys() or any(any(wanted[t].get(f) != actual[t].get(f) for f in fields) for t in wanted):
        raise ValueError("Zero-width correction changed the retained shadow road association")
    return {"identical_association_rows": len(actual), "corridor_comparison": lateral_diagnostics(old, [start,end])}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--build", type=Path, required=True)
    parser.add_argument("--binary", type=Path, required=True)
    parser.add_argument("--jar", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    checkout, binary, jar, output = (p.resolve() for p in (args.build,args.binary,args.jar,args.output))
    patch = HERE / "zero-width.patch"
    if subprocess.check_output(["git","diff"],cwd=checkout) != patch.read_bytes():
        raise ValueError("Evaluator working changes differ from zero-width patch")
    output.mkdir(); classes = output/"classes"; classes.mkdir()
    (classes/"barefoot-logback.xml").write_text('<configuration><root level="ERROR"/></configuration>')
    subprocess.run(["javac","-cp",str(jar),"-d",str(classes),str(FUSION/"BarefootFusion.java")],check=True)
    classpath = os.pathsep.join(map(str,(classes,jar)))
    old_dir = FUSION/"map_view/evidence"
    original = json.loads((old_dir/"summary.json").read_text())
    with gzip.open(old_dir/"comparison.json.gz","rt") as stream:
        previous_map = json.load(stream)["cases"]
    previous_cases = {(c["dataset"],c["variant"]): c for c in original["full_run"]["cases"]}
    map_cases = {(c["dataset"],c["variant"]): c for c in previous_map}
    graph_path = CURRENT/"maps/road-graph.json"
    if sha(graph_path) != original["full_run"]["graph_sha256"]:
        raise ValueError("Frozen graph differs from full-recording comparison")
    graph = json.loads(graph_path.read_text())
    masked = {c["name"]: c for c in json.loads((BENCHMARK/"cases.json").read_text())["cases"]}
    report = {"complete":False,"road_update_half_width_m":0,"graph_sha256":sha(graph_path),
              "binary_sha256":sha(binary),"jar_sha256":sha(jar),"patch_sha256":sha(patch),
              "runner_sha256":sha(Path(__file__)),"source":json.loads((checkout/"benchmark-build.json").read_text()),
              "corridor_summary_sha256":sha(old_dir/"summary.json"),"cases":[]}
    views = []
    def save():
        benchmark.write_json(output/"summary.json",report)
        (output/"comparison.json").write_text(json.dumps({"cases":views},separators=(",",":"),allow_nan=False))
    # Run the four fixed outage cases first, then the five natural full recordings.
    plan = sorted(previous_cases.values(),key=lambda c: c["mask"] is None)
    inputs_by_name = {}
    for old in plan:
        name, variant, mask = old["dataset"],old["variant"],old["mask"]
        print(name,variant,flush=True)
        if name not in inputs_by_name:
            dataset = checkout/"web/datasets"/name
            inputs = output/name/"inputs"; inputs.parent.mkdir()
            record = evaluate.materialize_dataset(dataset,inputs,dataset/"manifest.json")
            if record != old["inputs"]:
                raise ValueError("Full-recording input hashes changed")
            reference = benchmark.reference_series(fusion.load_reference(inputs/"reference_position.csv"),graph) if (inputs/"reference_position.csv").exists() else None
            inputs_by_name[name] = inputs,reference
        inputs, reference = inputs_by_name[name]
        folder = output/name/variant; folder.mkdir()
        comparison = map_cases[(name,variant)]
        record = {"dataset":name,"variant":variant,"mask":mask,"arms":{}}
        report["cases"].append(record)
        view = {**comparison,"dataset":name+" · width 0", "traces":comparison["traces"][:2],
                "metrics":comparison["metrics"][:1]}
        statuses = []
        common = {"schema":"road-benchmark-v1","gnss_masks_s":[] if mask is None else [mask],
                  "gnss_arrival_delay_s":0.0,"road_update_half_width_m":0.0}
        if mask is not None: common["assist_from_s"] = mask[0]
        for arm,label in (("native","Road-aided native"),("barefoot","Barefoot aided")):
            config = dict(common)
            if arm == "barefoot": config["barefoot_classpath"] = classpath
            result,command,failures = replay_allow_failure(binary,inputs,graph_path,config,arm,folder/arm)
            data = {"command":command,"failures":failures,"complete":False}
            record["arms"][arm] = data
            if result is None:
                statuses.append(f"{arm}: no export ({failures[0]})")
                view["traces"].append({"name":label,"samples":[]})
                view["metrics"].append({"rmse_m":None,"endpoint_m":None,"applied":0,"partial":True})
                save(); continue
            bits = benchmark.baseline_bits(result)
            if "none" in old["arms"] and bits != old["arms"]["none"]["baseline_bits_sha256"]:
                raise ValueError("Independent baseline differs from retained full-recording baseline")
            data["baseline_bits_sha256"] = bits
            if mask is not None:
                for row in result["epochs"]:
                    if row["epoch_s"] >= mask[0]: break
                    if row["assisted_state"] is None or struct.pack("<23d",*row["baseline_state"]) != struct.pack("<23d",*row["assisted_state"]):
                        raise ValueError("Zero-width update changed prior state before outage")
                data["association_verification"] = retained_compare(masked[variant],arm,result)
                window = benchmark.window_metrics(result,mask,graph,reference)
                data["mask_metrics"] = window
                data["mask_eligibility"] = benchmark.outage_eligibility(result,masked[variant],window,assisted=True)
                data["mask_lateral_diagnostics"] = lateral_diagnostics(result["associations"],mask)
                fusion.retain_window(folder/f"{arm}-window.json.gz",result,mask)
            rows = [r for r in result["epochs"] if r.get("assisted_state") is not None and r.get("assisted_published_at_s") is not None]
            metric = distribution(rows,"assisted_reference_error_m") if rows else {"rmse_m":None,"endpoint_m":None,"reference_pairs":0}
            complete = bool(rows) and not failures and len(rows)==len(result["epochs"])
            metric.update(epochs=len(rows),partial=not complete,applied=sum((r.get("update") or {}).get("status")=="Applied" for r in result["associations"]))
            if rows: metric["last_publication_s"] = rows[-1]["assisted_published_at_s"]
            if mask is not None: metric["mask_metrics"] = data["mask_metrics"]
            data.update(complete=complete,metric=metric,lateral_diagnostics=lateral_diagnostics(result["associations"]))
            if not complete: statuses.append(f"{arm}: incomplete ({'; '.join(failures) or 'missing aided epochs'}); last publication {metric.get('last_publication_s','unavailable')}")
            view["traces"].append({"name":label,"samples":samples(result["epochs"],"assisted_state","assisted_published_at_s","assisted_reference_error_m")})
            view["metrics"].append(metric)
            print(arm,"full RMSE",metric["rmse_m"],"mask RMSE", (data.get("mask_metrics",{}).get("reference_errors_m",{}).get("assisted") or {}).get("rmse"), "complete", complete, flush=True)
            del result
            save()
        view["status"] = " · ".join(statuses) if statuses else None
        views.append(view); save()
    report["complete"] = True
    report["all_arms_complete"] = all(a["complete"] for c in report["cases"] for a in c["arms"].values())
    save()


if __name__ == "__main__":
    main()
