"""Full-drive continuous-centerline stress test and the 540–650 s inspection window."""
from __future__ import annotations

import argparse
import gzip
import importlib.util
import json
import math
import os
from pathlib import Path
import subprocess
import sys

HERE = Path(__file__).resolve().parent
CENTERLINE = HERE.parent
FUSION = CENTERLINE.parent
sys.path.insert(0, str(FUSION / "map_view"))
from prepare import sha
from retain_full_map import samples
from full_drive import CURRENT, benchmark, evaluate, fusion, distribution
from prepare_map import project_enu

spec = importlib.util.spec_from_file_location("centerline_runner", CENTERLINE / "run.py")
centerline = importlib.util.module_from_spec(spec); spec.loader.exec_module(centerline)
FOCUS = [540,650]
DATASET = "covered-parking-urban-drive-gnss-outage-001"


def nearest_line_rms(tracks,graph):
    pts = [[project_enu([r[2],r[1],0.],graph["origin_lla_deg_m"])[:2] for r in track["samples"] if FOCUS[0]<=r[0]<FOCUS[1]] for track in tracks]
    flat = [p for t in pts for p in t]
    if not flat: return {}
    low, high = ([min(p[i] for p in flat)-40 for i in range(2)], [max(p[i] for p in flat)+40 for i in range(2)])
    segments = []
    for edge in graph["edges"]:
        for a,b in zip(edge["points_enu_m"],edge["points_enu_m"][1:]):
            if all(min(a[i],b[i])<=high[i] and max(a[i],b[i])>=low[i] for i in range(2)):
                dx,dy = b[0]-a[0],b[1]-a[1]; segments.append((a[0],a[1],dx,dy,dx*dx+dy*dy))
    result = {}
    for track, positions in zip(tracks,pts):
        ds = []
        for x,y in positions:
            closest = float("inf")
            for a,b,dx,dy,dd in segments:
                frac = min(1.,max(0.,((x-a)*dx+(y-b)*dy)/dd))
                closest = min(closest,(x-a-frac*dx)**2+(y-b-frac*dy)**2)
            ds.append(math.sqrt(closest))
        if ds:
            result[track["name"]] = {"samples":len(ds),"rms_m":math.sqrt(sum(x*x for x in ds)/len(ds)),
                "reference_rms_m":distribution([{"err":r[3]} for r in track["samples"] if FOCUS[0]<=r[0]<FOCUS[1]],"err")["rmse_m"]}
    return result


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    for flag in ("build","binary","jar","output"): parser.add_argument("--"+flag,type=Path,required=True)
    parser.add_argument("--start",type=float,default=None,help="Optional physical epoch to enable the strong constraint")
    args=parser.parse_args(); checkout,binary,jar,output=(p.resolve() for p in (args.build,args.binary,args.jar,args.output))
    patch=HERE/"continuous-centerline.patch"
    if subprocess.check_output(["git","diff"],cwd=checkout)!=patch.read_bytes():raise ValueError("Evaluator patch differs")
    output.mkdir(); classes=output/"classes"; classes.mkdir()
    (classes/"barefoot-logback.xml").write_text('<configuration><root level="ERROR"/></configuration>')
    subprocess.run(["javac","-cp",str(jar),"-d",str(classes),str(FUSION/"BarefootFusion.java")],check=True)
    classpath=os.pathsep.join(map(str,(classes,jar)))
    graph_path=CURRENT/"maps/road-graph.json"; graph=json.loads(graph_path.read_text())
    old=json.loads((FUSION/"map_view/evidence/summary.json").read_text())["full_run"]
    if sha(graph_path)!=old["graph_sha256"]:raise ValueError("Frozen graph differs")
    original=next(c for c in old["cases"] if c["dataset"]==DATASET and c["variant"]=="full")
    dataset=checkout/"web/datasets"/DATASET; inputs=output/"inputs"
    if evaluate.materialize_dataset(dataset,inputs,dataset/"manifest.json")!=original["inputs"]:raise ValueError("Recording inputs differ")
    reference=benchmark.reference_series(fusion.load_reference(inputs/"reference_position.csv"),graph)
    with gzip.open(CENTERLINE/"evidence/comparison.json.gz","rt") as f: previous=next(c for c in json.load(f)["cases"] if c["dataset"].startswith(DATASET) and c["variant"]=="full")
    report={"complete":False,"dataset":DATASET,"focus_s":FOCUS,"assist_from_s":args.start,"gnss_masks_s":[],"graph_sha256":sha(graph_path),"patch_sha256":sha(patch),"binary_sha256":sha(binary),"jar_sha256":sha(jar),"runner_sha256":sha(Path(__file__)),"prior_zero_width_nearest_line":nearest_line_rms(previous["traces"],graph),"arms":{}}
    view={**previous,"dataset":DATASET+" · continuous centerline"+(f" from {args.start:g}s" if args.start is not None else ""),"focus":FOCUS,"traces":previous["traces"][:2],"metrics":previous["metrics"][:1]}
    # The full drive is unchanged. The strong-lock arm starts at initialization,
    # and a second diagnostic is only needed if it fails before the focus window.
    statuses=[]
    for arm,label in (("native","Road-aided native"),("barefoot","Barefoot aided")):
        print(arm,flush=True)
        config={"schema":"road-benchmark-v1","gnss_masks_s":[],"gnss_arrival_delay_s":0.,"road_update_half_width_m":0.,"continuous_centerline":True}
        if args.start is not None:config["assist_from_s"]=args.start
        if arm=="barefoot":config["barefoot_classpath"]=classpath
        result,command,errors=centerline.replay_allow_failure(binary,inputs,graph_path,config,arm,output/arm)
        record={"command":command,"failures":errors,"complete":False}
        report["arms"][arm]=record
        if result is None:
            view["traces"].append({"name":label,"samples":[]});view["metrics"].append({"rmse_m":None,"endpoint_m":None,"partial":True,"applied":0});statuses.append(f"{arm}: no export");continue
        bits=benchmark.baseline_bits(result)
        if bits!=original["arms"]["none"]["baseline_bits_sha256"]:raise ValueError("Independent baseline changed")
        record["baseline_bits_sha256"]=bits
        rows=[r for r in result["epochs"] if r.get("assisted_state") is not None and r.get("assisted_published_at_s") is not None]
        metric=distribution(rows,"assisted_reference_error_m") if rows else {"rmse_m":None,"endpoint_m":None,"reference_pairs":0}
        complete=bool(rows) and not errors and len(rows)==len(result["epochs"])
        metric.update(epochs=len(rows),partial=not complete,applied=sum((r.get("update") or {}).get("status")=="Applied" for r in result["associations"]))
        if rows:metric["last_publication_s"]=rows[-1]["assisted_published_at_s"]
        focus=benchmark.window_metrics(result,FOCUS,graph,reference)
        record.update(complete=complete,metric=metric,focus_metrics=focus,focus_lateral_diagnostics=centerline.lateral_diagnostics(result["associations"],FOCUS))
        record["focus_eligible"]=benchmark.outage_eligibility(result,{"mask_s":FOCUS,"max_navigation_gap_s":.05},focus,assisted=True)["eligible"]
        record["focus_rows_sha256"]=fusion.retain_window(output/f"{arm}-focus.json.gz",result,FOCUS)
        view["traces"].append({"name":label,"samples":samples(result["epochs"],"assisted_state","assisted_published_at_s","assisted_reference_error_m")})
        view["metrics"].append({**metric,"focus_metrics":focus})
        if not complete:statuses.append(f"{arm}: incomplete, {errors}")
        print(arm,"complete",complete,"focus RMSE",focus["reference_errors_m"]["assisted"],"full RMSE",metric["rmse_m"],flush=True)
        benchmark.write_json(output/"summary.json",report)
        del result
    report["continuous_nearest_line"]=nearest_line_rms(view["traces"],graph)
    report["complete"]=True;view["status"]=" · ".join(statuses) if statuses else None
    (output/"comparison.json").write_text(json.dumps({"cases":[view]},separators=(",",":"),allow_nan=False));benchmark.write_json(output/"summary.json",report)


if __name__=="__main__":main()
