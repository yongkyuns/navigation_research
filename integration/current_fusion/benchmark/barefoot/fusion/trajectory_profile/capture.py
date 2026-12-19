"""Replay the committed Barefoot adapter without navigation feedback."""
from __future__ import annotations

import argparse
import gzip
import hashlib
import importlib.util
import json
import os
from pathlib import Path
import subprocess

HERE=Path(__file__).resolve().parent
FUSION=HERE.parent
CURRENT=FUSION.parents[2]
COMMIT="c9023bb"
spec=importlib.util.spec_from_file_location("residual_capture",FUSION/"map_residuals/run.py")
residual=importlib.util.module_from_spec(spec)
spec.loader.exec_module(residual)


def digest(path):
    return residual.digest(path)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    for name in ("build","binary","jar","output"):
        parser.add_argument("--"+name,type=Path,required=True)
    args=parser.parse_args()
    checkout,binary,jar,output=(p.resolve() for p in (args.build,args.binary,args.jar,args.output))
    root=FUSION.parents[4]
    sources=[FUSION/"BarefootFusion.java",FUSION/"road-barefoot.patch",FUSION/"map_view/egui-comparison.patch"]
    for path in sources:
        rel=path.relative_to(root)
        if subprocess.check_output(["git","show",f"{COMMIT}:{rel}"],cwd=root)!=path.read_bytes():
            raise ValueError(f"Committed Barefoot source changed: {path}")
    subprocess.run(["git","diff","--exit-code"],cwd=checkout,check=True)
    graph_path=CURRENT/"maps/road-graph.json"
    previous=json.loads((FUSION/"joint_model/full_state/evidence/manifest.json").read_text())
    pins=json.loads((FUSION/"map_residuals/evidence/manifest.json").read_text())
    pinned={c["dataset"]:c for c in pins["cases"]}
    if digest(graph_path)!=previous["graph_sha256"] or digest(jar)!=previous["jar_sha256"]:
        raise ValueError("Frozen graph or Barefoot jar changed")
    graph=json.loads(graph_path.read_text())
    edges={e["id"]:e for e in graph["edges"]}
    index=residual.nearest.SegmentIndex(graph["edges"])
    output.mkdir()
    classes=output/"classes"
    classes.mkdir()
    (classes/"barefoot-logback.xml").write_text('<configuration><root level="ERROR"/></configuration>')
    subprocess.run(["javac","-cp",str(jar),"-d",str(classes),str(sources[0])],check=True)
    classpath=os.pathsep.join(map(str,(classes,jar)))
    report={"committed_research_revision":subprocess.check_output(["git","rev-parse",COMMIT],cwd=root,text=True).strip(),
            "source":json.loads((checkout/"benchmark-build.json").read_text()),
            "committed_sources_sha256":{str(p.relative_to(root)):digest(p) for p in sources},
            "binary_sha256":digest(binary),"jar_sha256":digest(jar),"graph_sha256":digest(graph_path),
            "runner_sha256":digest(Path(__file__)),"cases":[]}
    for case in previous["cases"]:
        name,variant,mask=case["dataset"],case["variant"],case["mask"]
        source=checkout/"web/datasets"/name
        inputs=output/name/"inputs"
        if not inputs.exists():
            inputs.parent.mkdir()
            if residual.evaluate.materialize_dataset(source,inputs,source/"manifest.json")!=pinned[name]["inputs"]:
                raise ValueError("Recording inputs changed")
        directory=output/name/variant
        directory.mkdir()
        exclusions=case["excluded_late_gnss_s"]
        masks=[[t-1e-7,t+1e-7] for t in exclusions] or ([mask] if mask else [])
        config={"schema":"road-benchmark-v1","gnss_masks_s":masks,"gnss_arrival_delay_s":0.,
                "barefoot_classpath":classpath}
        print(name,variant,flush=True)
        result,execution=residual.replay(binary,inputs,graph_path,config,directory/"observe")
        if result is None:
            raise RuntimeError(execution)
        bits=residual.baseline_bits(result)
        if bits!=case["baseline_bits_sha256"] or len(result["epochs"])!=case["epochs"]:
            raise ValueError("Independent baseline changed")
        receiver=[t for t in residual.receiver_times(inputs) if not any(a<=t<b for a,b in masks)]
        rows=list(residual.compact_rows(result,edges,index,graph["origin_lla_deg_m"],receiver))
        if any(r["published_s"]<r["epoch_s"] for r in rows):
            raise ValueError("Noncausal publication")
        raw="".join(json.dumps(row,separators=(",",":"),allow_nan=False)+"\n" for row in rows).encode()
        target=directory/"associations.jsonl.gz"
        with target.open("wb") as stream:
            with gzip.GzipFile(filename="",fileobj=stream,mode="wb",mtime=0) as zipped:
                zipped.write(raw)
        record={"dataset":name,"variant":variant,"mask":mask,"excluded_late_gnss_s":exclusions,
                "baseline_bits_sha256":bits,"navigation_epochs":len(result["epochs"]),
                "association_epochs":len(rows),"admitted":sum(r["admitted"] for r in rows),
                "first_epoch_s":result["epochs"][0]["epoch_s"],"last_epoch_s":result["epochs"][-1]["epoch_s"],
                "rows_sha256":hashlib.sha256(raw).hexdigest(),"execution":execution}
        report["cases"].append(record)
        (output/"manifest.json").write_text(json.dumps(report,indent=2,allow_nan=False)+"\n")
        print("  complete",record["navigation_epochs"],"states",len(rows),"associations; admitted",record["admitted"],flush=True)


if __name__=="__main__":main()
