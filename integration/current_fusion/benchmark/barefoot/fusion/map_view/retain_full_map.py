"""Retain complete and incomplete full-drive results without mistaking a failed arm for accuracy."""
from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path

from full_drive import (CURRENT, benchmark, distribution, fusion, lonlat, map_roads,
                        reference_at, references, sha)


def samples(rows, state, clock, error):
    rows = [r for r in rows if r.get(state) is not None and r.get(clock) is not None]
    if not rows:
        return []
    return [[round(r[clock], 6), *lonlat(r[state][:3]), None if r.get(error) is None else round(r[error], 4)]
            for i, r in enumerate(rows) if i % 10 == 0 or i == len(rows)-1]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run", type=Path, required=True)
    parser.add_argument("--binary", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    run, binary, output = (p.resolve() for p in (args.run,args.binary,args.output))
    report = json.loads((run/"summary.json").read_text())
    if sha(binary) != report["binary_sha256"]:
        raise ValueError("Recovery must use the original evaluator binary")
    graph_path = CURRENT/"maps/road-graph.json"
    if sha(graph_path) != report["graph_sha256"]:
        raise ValueError("Unexpected graph")
    graph = json.loads(graph_path.read_text())
    completed = json.loads((run/"comparison.json").read_text())["cases"]
    map_cases = {(c["dataset"],c["variant"]): c for c in completed}
    recovered = []
    for case in report["cases"]:
        key = case["dataset"],case["variant"]
        if key in map_cases:
            continue
        root = run/key[0]; directory = root/key[1]
        if "barefoot" in case["arms"]:
            raise ValueError("Unexpected incomplete arm state")
        if (directory/"barefoot.json").exists() and "native" in case["arms"]:
            # The full evaluator preserved its independent shadow output even
            # when the assisted filter terminated. Never extend the failed path.
            partial = json.loads((directory/"barefoot.json").read_text())
            bits = benchmark.baseline_bits(partial)
            if any(bits != r["baseline_bits_sha256"] for r in case["arms"].values()):
                raise ValueError("Failed replay's independent baseline changed")
            config = json.loads((directory/"native.benchmark.json").read_text())
            native, command = fusion.replay(binary, root/"inputs", graph_path, config, "native", directory/"native-map-recovery")
            if benchmark.baseline_bits(native) != bits or command["full_json_sha256"] != case["arms"]["native"]["command"]["full_json_sha256"]:
                raise ValueError("Native recovery did not reproduce full replay")
            ref_times, ref_positions = references(root/"inputs/reference_position.csv")
            epochs = native["epochs"]
            reference_samples = []
            for i, row in enumerate(epochs):
                if i % 10 != 0 and i != len(epochs)-1: continue
                p = reference_at(ref_times,ref_positions,row["epoch_s"])
                if p is not None: reference_samples.append([round(row["published_at_s"],6),*lonlat(p),0.0])
            traces = [{"name":"Reference path","samples":reference_samples},
                      {"name":"Navigation baseline","samples":samples(epochs,"baseline_state","published_at_s","baseline_reference_error_m")},
                      {"name":"Road-aided native","samples":samples(epochs,"assisted_state","assisted_published_at_s","assisted_reference_error_m")},
                      {"name":"Barefoot aided","samples":samples(partial["epochs"],"assisted_state","assisted_published_at_s","assisted_reference_error_m")}]
            valid = [r for r in partial["epochs"] if r.get("assisted_state") is not None]
            metric = distribution(valid,"assisted_reference_error_m")
            metric.update(partial=True, applied=sum((r.get("update") or {}).get("status")=="Applied" for r in partial["associations"]),
                          last_publication_s=valid[-1]["assisted_published_at_s"],epochs=len(valid))
            failure = partial["assisted_failure"]
            status = f"Barefoot stopped at {failure['epoch_s']:.2f} s ({failure['reason']}); baseline and native completed."
            map_cases[key] = {"dataset":key[0],"variant":key[1],"mask":case["mask"],"traces":traces,"roads":map_roads(graph,traces),
                              "metrics":[case["arms"]["none"],case["arms"]["native"],metric],"status":status}
            recovered.append({"dataset":key[0],"variant":key[1],"failure":failure,"partial_metrics":metric,
                              "full_baseline_bits_sha256":bits,"native_replay_sha256":command["full_json_sha256"]})
        else:
            # No independent navigation export survived. Show the actual raw
            # input GNSS route, with all estimator layers explicitly absent.
            with (root/"inputs/gnss.csv").open() as stream:
                gps = [[float(r["t_s"]),float(r["lon_deg"]),float(r["lat_deg"]),None] for r in csv.DictReader(stream)]
            traces = [{"name":"GNSS input path","samples":gps}, {"name":"Navigation baseline","samples":[]},
                      {"name":"Road-aided native","samples":[]}, {"name":"Barefoot aided","samples":[]}]
            map_cases[key] = {"dataset":key[0],"variant":key[1],"mask":case["mask"],"traces":traces,"roads":map_roads(graph,traces),
                              "metrics":[{"rmse_m":None,"endpoint_m":None,"applied":0,"partial":True} for _ in range(3)],
                              "status":case["error"]+"; showing original GNSS input only."}
            recovered.append({"dataset":key[0],"variant":key[1],"failure":case["error"]})
    output.mkdir()
    (output/"comparison.json").write_text(json.dumps({"cases":[map_cases[(c["dataset"],c["variant"])] for c in report["cases"]]},separators=(",",":"),allow_nan=False))
    (output/"summary.json").write_text(json.dumps({"full_run":report,"incomplete_case_views":recovered,"comparison_sha256":sha(output/"comparison.json")},indent=2)+"\n")
    print("Map cases",len(map_cases),"incomplete cases",len(recovered))


if __name__ == "__main__":
    main()
