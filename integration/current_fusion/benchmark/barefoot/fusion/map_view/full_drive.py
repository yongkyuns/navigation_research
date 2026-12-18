"""Full-recording native/Barefoot comparisons and map-view input."""
from __future__ import annotations

import argparse
from bisect import bisect_left
import csv
import gzip
import importlib.util
import json
import math
import os
from pathlib import Path
import struct
import subprocess
import sys

HERE = Path(__file__).resolve().parent
FUSION = HERE.parent
CURRENT = FUSION.parents[2]
BENCHMARK = FUSION.parents[1]
from prepare import lonlat, sha, _ecef

spec = importlib.util.spec_from_file_location("fusion_runner", FUSION / "run.py")
fusion = importlib.util.module_from_spec(spec)
spec.loader.exec_module(fusion)
benchmark, evaluate = fusion.benchmark, fusion.evaluate


def references(path):
    if not path.exists():
        return [], []
    with path.open() as stream:
        values = [(float(r["t_s"]), _ecef([float(r[k]) for k in ("lat_deg", "lon_deg", "height_m")]))
                  for r in csv.DictReader(stream)]
    return [r[0] for r in values], [r[1] for r in values]


def reference_at(times, values, t):
    i = bisect_left(times, t)
    if i < len(times) and times[i] == t:
        return values[i]
    if i == 0 or i == len(times) or times[i] - times[i-1] > .25:
        return None
    weight = (t-times[i-1])/(times[i]-times[i-1])
    return [a+weight*(b-a) for a,b in zip(values[i-1], values[i])]


def distribution(rows, field):
    values = [r[field] for r in rows if r.get(field) is not None]
    if not values:
        return {"rmse_m": None, "endpoint_m": None, "reference_pairs": 0}
    return {"rmse_m": math.sqrt(sum(v*v for v in values)/len(values)),
            "endpoint_m": rows[-1].get(field), "reference_pairs": len(values)}


def case_info(result, arm, mask, graph, reference):
    rows = result["epochs"]
    if not rows:
        raise ValueError("No initialized navigation outputs")
    key = "baseline" if arm == "none" else "assisted"
    if arm != "none" and any(r["assisted_state"] is None or r.get("assisted_published_at_s") is None for r in rows):
        raise ValueError("Missing aided output within the full recording")
    clock = "published_at_s" if arm == "none" else "assisted_published_at_s"
    error = f"{key}_reference_error_m"
    full = distribution(rows, error)
    full.update({"epochs": len(rows), "first_publication_s": rows[0][clock],
                 "last_publication_s": rows[-1][clock],
                 "applied": sum((a.get("update") or {}).get("status") == "Applied" for a in result["associations"])})
    if mask is not None:
        window = benchmark.window_metrics(result, mask, graph, reference)
        if not benchmark.outage_eligibility(result, {"mask_s": mask, "max_navigation_gap_s": .05}, window, assisted=arm != "none")["eligible"]:
            raise ValueError("Masked outage lacks required coverage")
        full["mask_metrics"] = window
    indices = sorted(set(range(0, len(rows), 10)) | {len(rows)-1})
    samples = [[round(rows[i][clock], 6), *lonlat(rows[i][f"{key}_state"][:3]),
                None if rows[i].get(error) is None else round(rows[i][error], 4)] for i in indices]
    return full, samples, [(rows[i]["epoch_s"], rows[i][clock]) for i in indices]


def map_roads(graph, traces):
    # All measured trajectories are in geographic coordinates; keep the full
    # extent plus approximately 200 m around every plotted point.
    samples = [s for t in traces for s in t["samples"]]
    low = [min(s[axis] for s in samples)-.003 for axis in (1,2)]
    high = [max(s[axis] for s in samples)+.003 for axis in (1,2)]
    origin = _ecef(graph["origin_lla_deg_m"])
    lat, lon = map(math.radians, graph["origin_lla_deg_m"][:2])
    basis = [[-math.sin(lon), math.cos(lon), 0],
             [-math.sin(lat)*math.cos(lon), -math.sin(lat)*math.sin(lon), math.cos(lat)]]
    def project(p):
        return lonlat([origin[i]+basis[0][i]*p[0]+basis[1][i]*p[1] for i in range(3)])
    geometry, seen = [], set()
    for edge in graph["edges"]:
        points = tuple(tuple(p) for p in edge["points_enu_m"])
        if points in seen or points[::-1] in seen:
            continue
        seen.add(points)
        coordinates = [project(p) for p in points]
        if any(all(min(a[i], b[i]) <= high[i] and max(a[i], b[i]) >= low[i] for i in range(2))
               for a,b in zip(coordinates, coordinates[1:])):
            geometry.append({"edge_id": edge["id"], "half_width_m": edge["half_width_m"], "points_lonlat": coordinates})
    return geometry


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--build", type=Path, required=True)
    parser.add_argument("--binary", type=Path, required=True)
    parser.add_argument("--jar", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    checkout, binary, jar, output = (p.resolve() for p in (args.build,args.binary,args.jar,args.output))
    output.mkdir()
    classes = output / "classes"; classes.mkdir()
    (classes / "barefoot-logback.xml").write_text('<configuration><root level="ERROR"/></configuration>')
    subprocess.run(["javac", "-cp", str(jar), "-d", str(classes), str(FUSION/"BarefootFusion.java")], check=True)
    classpath = os.pathsep.join(map(str,(classes,jar)))
    graph_path = CURRENT / "maps/road-graph.json"
    original = json.loads((FUSION/"evidence/summary.json").read_text())
    if sha(graph_path) != original["graph_sha256"]:
        raise ValueError("Map differs from the original benchmark")
    graph = json.loads(graph_path.read_text())
    datasets = json.loads((CURRENT/"cases.json").read_text())["cases"]
    masks = json.loads((BENCHMARK/"cases.json").read_text())["cases"]
    report = {"complete": False, "graph_sha256": sha(graph_path), "binary_sha256": sha(binary),
              "jar_sha256": sha(jar), "source": json.loads((checkout/"benchmark-build.json").read_text()),
              "runner_sha256": sha(Path(__file__)), "cases": []}
    map_cases = []
    def save():
        benchmark.write_json(output/"summary.json", report)
        (output/"comparison.json").write_text(json.dumps({"cases": map_cases},separators=(",",":"),allow_nan=False))
    for item in datasets:
        name = item["dataset"]
        dataset = checkout / "web/datasets" / name
        dataset_root = output / name; dataset_root.mkdir()
        inputs = dataset_root / "inputs"
        input_record = evaluate.materialize_dataset(dataset, inputs, dataset/"manifest.json")
        if name == masks[0]["dataset"] and input_record != original["inputs"]:
            raise ValueError("Previously benchmarked recording changed")
        ref_times, ref_positions = references(inputs/"reference_position.csv")
        reference = benchmark.reference_series(fusion.load_reference(inputs/"reference_position.csv"),graph) if ref_times else None
        variants = [("full", None)] + [(c["name"],c["mask_s"]) for c in masks if c["dataset"] == name]
        for variant, mask in variants:
            print(name, variant, flush=True)
            directory = dataset_root / variant; directory.mkdir()
            record = {"dataset": name, "variant": variant, "mask": mask,"inputs": input_record,"arms": {}}
            report["cases"].append(record)
            config = {"schema":"road-benchmark-v1","gnss_masks_s": [] if mask is None else [mask],"gnss_arrival_delay_s":0.0}
            traces, metrics = [], []
            baseline = None
            try:
                for arm, label in (("none","Navigation baseline"),("native","Road-aided native"),("barefoot","Barefoot aided")):
                    sidecar = dict(config)
                    if arm != "none" and mask is not None:
                        sidecar["assist_from_s"] = mask[0]
                    if arm == "barefoot":
                        sidecar["barefoot_classpath"] = classpath
                    result, command = fusion.replay(binary, inputs, graph_path, sidecar, arm, directory/arm)
                    bits = benchmark.baseline_bits(result)
                    if arm == "none":
                        baseline = bits
                    elif baseline != bits:
                        raise ValueError("Independent baseline changed across arms")
                    if arm != "none" and mask is not None:
                        for epoch in result["epochs"]:
                            if epoch["epoch_s"] >= mask[0]: break
                            if epoch["assisted_state"] is None or struct.pack("<23d", *epoch["assisted_state"]) != struct.pack("<23d", *epoch["baseline_state"]):
                                raise ValueError("Aided replay changed before outage mask")
                    metric, samples, epochs = case_info(result,arm,mask,graph,reference)
                    if arm == "none":
                        reference_samples = []
                        for epoch,published in epochs:
                            p = reference_at(ref_times,ref_positions,epoch)
                            if p is not None: reference_samples.append([round(published,6),*lonlat(p),0])
                        traces.append({"name":"Reference path","samples":reference_samples})
                    traces.append({"name":label,"samples":samples})
                    metrics.append(metric)
                    record["arms"][arm] = {"command":command,"baseline_bits_sha256":bits,**metric}
                    print(arm, metric["rmse_m"], metric["epochs"], metric["applied"], flush=True)
                    del result
                    save()
                map_cases.append({"dataset": name,"variant":variant,"mask":mask,"traces":traces,"metrics":metrics,"roads":map_roads(graph,traces)})
                record["complete"] = True
            except Exception as error:
                record["complete"] = False
                record["error"] = f"{type(error).__name__}: {error}"
                print(record["error"],flush=True)
            save()
    report["complete"] = all(c.get("complete") for c in report["cases"])
    save()
    if not report["complete"]: raise SystemExit(1)


if __name__ == "__main__":
    main()
