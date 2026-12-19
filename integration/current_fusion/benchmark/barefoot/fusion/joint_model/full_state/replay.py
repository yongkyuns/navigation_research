"""Replay the unchanged navigation baseline and retain its actual linear factors."""
from __future__ import annotations

import argparse
import gzip
import hashlib
import importlib.util
import json
import os
from pathlib import Path
import subprocess

HERE = Path(__file__).resolve().parent
FUSION = HERE.parents[1]
CURRENT = FUSION.parents[2]
spec = importlib.util.spec_from_file_location("residual_replay", FUSION/"map_residuals/run.py")
residual = importlib.util.module_from_spec(spec)
spec.loader.exec_module(residual)


def digest(path):
    hash_ = hashlib.sha256()
    with path.open("rb") as stream:
        while block := stream.read(1<<20):
            hash_.update(block)
    return hash_.hexdigest()


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    for name in ("build","binary","jar","output"):
        parser.add_argument("--"+name,type=Path,required=True)
    args=parser.parse_args()
    checkout,binary,jar,output=(p.resolve() for p in (args.build,args.binary,args.jar,args.output))
    patch=HERE/"capture.patch"
    if subprocess.check_output(["git","diff","HEAD"],cwd=checkout)==b"":
        raise ValueError("Missing evaluator patches")
    if subprocess.check_output(["git","diff"],cwd=checkout)!=patch.read_bytes():
        raise ValueError("Linearization capture differs from recorded patch")
    archive_root=FUSION/"map_residuals/evidence"
    original=json.loads((FUSION/"map_view/evidence/summary.json").read_text())["full_run"]
    prior=json.loads((archive_root/"manifest.json").read_text())
    prior_cases={c["dataset"]:c for c in prior["cases"]}
    graph_path=CURRENT/"maps/road-graph.json"
    if digest(graph_path)!=prior["graph_sha256"] or digest(jar)!=prior["jar_sha256"]:
        raise ValueError("Road graph or matcher jar changed")
    graph=json.loads(graph_path.read_text())
    edges={e["id"]:e for e in graph["edges"]}
    index=residual.nearest.SegmentIndex(graph["edges"])
    output.mkdir()
    classes=output/"classes"
    classes.mkdir()
    (classes/"barefoot-logback.xml").write_text('<configuration><root level="ERROR"/></configuration>')
    subprocess.run(["javac","-cp",str(jar),"-d",str(classes),str(FUSION/"BarefootFusion.java")],check=True)
    classpath=os.pathsep.join(map(str,(classes,jar)))
    report={"source":json.loads((checkout/"benchmark-build.json").read_text()),
            "capture_patch_sha256":digest(patch),"binary_sha256":digest(binary),"jar_sha256":digest(jar),
            "graph_sha256":digest(graph_path),"prior_manifest_sha256":digest(archive_root/"manifest.json"),
            "runner_sha256":digest(Path(__file__)),"cases":[]}
    for c in original["cases"]:
        name,variant,mask=c["dataset"],c["variant"],c["mask"]
        source=checkout/"web/datasets"/name
        inputs=output/name/"inputs"
        if not inputs.exists():
            inputs.parent.mkdir()
            pinned=residual.evaluate.materialize_dataset(source,inputs,source/"manifest.json")
            if pinned!=prior_cases[name]["inputs"]:
                raise ValueError("Recording input hashes differ")
        directory=output/name/variant
        directory.mkdir()
        exclusions=prior_cases[name]["excluded_late_gnss_s"]
        masks=([[t-1e-7,t+1e-7] for t in exclusions] if exclusions else
               [mask] if mask else [])
        config={"schema":"road-benchmark-v1","gnss_masks_s":masks,"gnss_arrival_delay_s":0.,
                "barefoot_classpath":classpath}
        trace=directory/"linearizations.bin"
        os.environ["NAV_RESEARCH_LINEAR_TRACE"]=str(trace)
        print(name,variant,flush=True)
        result,execution=residual.replay(binary,inputs,graph_path,config,directory/"observe")
        os.environ.pop("NAV_RESEARCH_LINEAR_TRACE")
        if result is None:
            raise RuntimeError(execution)
        bits=residual.baseline_bits(result)
        expected=(prior_cases[name]["baseline_bits_sha256"] if variant=="full"
                  else c["arms"]["none"]["baseline_bits_sha256"])
        if bits!=expected:
            raise ValueError(f"Diagnostic changed navigation baseline: {name} {variant}")
        epochs={r["epoch_s"]:r["baseline_state"] for r in result["epochs"]}
        receiver=[t for t in residual.receiver_times(inputs) if not any(lo<=t<hi for lo,hi in masks)]
        archive=directory/"road_rows.jsonl.gz"
        if variant=="full":
            old=archive_root/f"{name}.jsonl.gz"
            if digest(old)!=prior_cases[name]["rows_sha256"]:
                raise ValueError("Prior matched rows changed")
            with gzip.open(old,"rt") as stream:
                previous=[json.loads(line) for line in stream]
        else:
            previous=None
        rows=0
        with archive.open("wb") as stream,gzip.GzipFile(filename="",fileobj=stream,mode="wb",mtime=0) as gz:
            for i,row in enumerate(residual.compact_rows(result,edges,index,graph["origin_lla_deg_m"],receiver)):
                if previous is not None:
                    orig=previous[i]
                    if any(orig[k]!=row[k] for k in ("epoch_s","raw_edge_id","admitted")):
                        raise ValueError("Previously observed Barefoot selection changed")
                if row["admitted"]:
                    row["state"]=epochs[row["epoch_s"]]
                gz.write((json.dumps(row,separators=(",",":"),allow_nan=False)+"\n").encode())
                rows+=1
        if previous is not None and rows!=len(previous):
            raise ValueError("Full association count changed")
        report["cases"].append({"dataset":name,"variant":variant,"mask":mask,"excluded_late_gnss_s":exclusions,
                                "baseline_bits_sha256":bits,"epochs":len(epochs),"association_epochs":rows,
                                "first_epoch_s":min(epochs),"last_epoch_s":max(epochs),
                                "graph_origin":graph["origin_lla_deg_m"],"settings":result["settings"]["navigation"],
                                "trace_sha256":digest(trace),"trace_bytes":trace.stat().st_size,
                                "rows_sha256":digest(archive),"execution":execution})
        (output/"manifest.json").write_text(json.dumps(report,indent=2)+"\n")
        print(f"  verified {len(epochs)} states, {rows} associations, {trace.stat().st_size/1e6:.1f} MB factors",flush=True)
        del result,epochs


if __name__=="__main__":
    main()
