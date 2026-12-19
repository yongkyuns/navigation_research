"""Compare causal trajectory registration with instantaneous segment displacement."""
from __future__ import annotations

import argparse
from collections import Counter
import gzip
import hashlib
import importlib.util
import json
import math
from pathlib import Path
import statistics
import time

from registration import (Graph, Registration, WINDOW_M, WINDOW_S, SAMPLE_SPACING_M,
                          MIN_SPAN_M, MAX_GAP_S, STATION_SEARCH_M, LOOKAHEAD_M,
                          MAX_BRANCHES, HUBER_M, RIDGE, MAX_SHIFT_M, MAX_BACKTRACK_M,
                          STATION_MARGIN_M, MIN_SUPPORT, AMBIGUITY_COST_M2, AMBIGUITY_SHIFT_M)

HERE=Path(__file__).resolve().parent
FUSION=HERE.parent
CURRENT=FUSION.parents[2]
spec=importlib.util.spec_from_file_location("map_helpers",FUSION/"joint_model/fusion/run.py")
common=importlib.util.module_from_spec(spec)
spec.loader.exec_module(common)

METHODS=("segment","profile_lateral","profile_projected","profile_translation")
ANGLE_DEG=15.
ADJACENT_S=0.25


def digest(data):
    return hashlib.sha256(data).hexdigest()


def metric(values):
    values=sorted(values)
    if not values:
        return {"count":0}
    return {"count":len(values),"rms":math.sqrt(statistics.mean(v*v for v in values)),
            "median":statistics.median(values),"p95":values[round(.95*(len(values)-1))],
            "p99":values[round(.99*(len(values)-1))],"max":values[-1]}


def segment_displacement(row):
    if not row["admitted"] or row["speed_mps"]<2.:
        return None
    nx,ny=-row["tangent_en"][1],row["tangent_en"][0]
    residual=row["residual_m"]
    return [-residual*nx,-residual*ny]


def classify(old,new,edges):
    if old["segment_en_m"]==new["segment_en_m"]:
        return "Same segment"
    if old["way_id"]==new["way_id"] and old["direction"]==new["direction"]:
        return "Same directed way"
    if new["raw_edge_id"] in edges[old["raw_edge_id"]]["successors"]:
        return "Connected way change"
    return "Other road change"


def analyze(rows,graph,edges):
    estimator=Registration(graph)
    samples=[]
    transitions=[]
    last_eligible=None
    for row in rows:
        result=estimator.estimate(row)
        segment=segment_displacement(row)
        sample={"epoch_s":row["epoch_s"],"published_s":row["published_s"],
                "position_en_m":row["position_en_m"],"edge":row["raw_edge_id"],
                "segment":segment,"profile_lateral":result.get("profile_lateral_en_m"),
                "profile_projected":result.get("profile_projected_en_m"),
                "profile_translation":result.get("profile_translation_en_m"),
                "history_only":result.get("history_only_lateral_en_m"),
                "status":result["status"],"fit_rms":result.get("fit_rms"),
                "rank_ratio":result.get("normal_rank_ratio"),"full_rank_ratio":result.get("full_rank_ratio"),
                "full_status":result.get("full_status",result["status"]),"full_fit_rms":result.get("full_fit_rms"),
                "full_lookahead_used":result.get("full_lookahead_used",False),"branch_count":result.get("branches"),
                "lookahead_used":result.get("lookahead_used",False),
                "history_span_m":result.get("history_span_m")}
        if segment is not None and last_eligible is not None:
            prev,old=last_eligible
            dt=sample["epoch_s"]-prev["epoch_s"]
            adjacent=bool(samples and prev is samples[-1] and dt<=ADJACENT_S)
            if dt<=MAX_GAP_S:
                jumps={k:math.dist(prev[k],sample[k]) if prev[k] is not None and sample[k] is not None else None
                       for k in (*METHODS,"history_only")}
                kind=classify(old,row,edges)
                angle=math.degrees(math.acos(max(-1.,min(1.,sum(a*b for a,b in zip(old["tangent_en"],row["tangent_en"]))))))
                if adjacent:
                    sample["jumps"]=jumps
                    sample["transition"]=kind
                if kind!="Same segment":
                    transitions.append({"epoch_s":sample["epoch_s"],"published_s":sample["published_s"],
                                        "previous_published_s":prev["published_s"],"gap_s":dt,
                                        "adjacent":adjacent,"angle_deg":angle,"kind":kind,
                                        "old_edge":old["raw_edge_id"],"edge":row["raw_edge_id"],"jumps":jumps})
        if segment is not None:
            last_eligible=(sample,row)
        samples.append(sample)
    return samples,transitions


def paired_stats(records,jump=False):
    def value(row,key):
        v=row["jumps"].get(key) if jump else row[key]
        return v if jump or v is None else math.hypot(*v)
    paired=[r for r in records if all(value(r,k) is not None for k in METHODS)]
    raw=[r for r in records if value(r,"segment") is not None]
    primary=[r for r in raw if value(r,"profile_lateral") is not None]
    return {"available_segment":len(raw),"paired":len(paired),"primary_paired":len(primary),
            "primary_pair":{k:metric([value(r,k) for r in primary]) for k in ("segment","profile_lateral")},
            "segment_all":metric([value(r,"segment") for r in raw]),
            **{k:metric([value(r,k) for r in paired]) for k in METHODS}}


def summarize(samples, transitions, window=None):
    def inside(r):
        return window is None or window[0]<=r["epoch_s"]<window[1]
    focus=[r for r in samples if inside(r)]
    events=[r for r in transitions if inside(r)]
    adjacent_events=[r for r in events if r["adjacent"]]
    reentries=[r for r in events if not r["adjacent"]]
    jumps=[r for r in focus if r.get("jumps")]
    sharp=[r for r in adjacent_events if r["angle_deg"]>=ANGLE_DEG]
    reentry_sharp=[r for r in reentries if r["angle_deg"]>=ANGLE_DEG]
    around=[]
    # Compare the maximum *paired* adjacent correction increment within ±1 s
    # of the change to avoid claiming improvement from unobserved hard corners.
    for event in sharp:
        near=[s for s in jumps if abs(s["epoch_s"]-event["epoch_s"])<=1.
              and all(s["jumps"][k] is not None for k in METHODS)]
        if near:
            around.append({k:max(s["jumps"][k] for s in near) for k in METHODS})
    profile=[r for r in focus if r["profile_lateral"] is not None]
    ablation=[r for r in profile if r["history_only"] is not None and (r["branch_count"] or 0)>0]
    ablation_pairs=[r["jumps"] for r in jumps if r["jumps"]["profile_lateral"] is not None
                    and r["jumps"]["history_only"] is not None]
    return {"epochs":len(focus),"statuses":dict(Counter(r["status"] for r in focus)),
            "displacement":paired_stats(focus),"adjacent_change":paired_stats(jumps,True),
            "sharp_corners":paired_stats(sharp,True),
            "reentry_corners":paired_stats(reentry_sharp,True),
            "reentry_transitions":paired_stats(reentries,True),
            "corner_neighborhood":{"total":len(sharp),"paired":len(around),
                                   **{k:metric([r[k] for r in around]) for k in METHODS}},
            "road_transitions":{kind:paired_stats([r for r in adjacent_events if r["kind"]==kind],True)
                                for kind in ("Same directed way","Connected way change","Other road change")},
            "profile_fit_rms":metric([r["fit_rms"] for r in profile]),
            "full_fit_rms":metric([r["full_fit_rms"] for r in focus if r["full_fit_rms"] is not None]),
            "full_statuses":dict(Counter(r["full_status"] for r in focus)),
            "full_normal_rank_ratio":metric([r["full_rank_ratio"] for r in focus if r["full_rank_ratio"] is not None]),
            "normal_rank_ratio":metric([r["rank_ratio"] for r in profile]),
            "lookahead":{"used":sum(r["lookahead_used"] for r in profile),
                         "full_used":sum(r["full_lookahead_used"] for r in focus),"history_only_paired":len(ablation),
                         "lateral_difference_m":metric([math.dist(r["profile_lateral"],r["history_only"]) for r in ablation]),
                         "adjacent_change_paired":len(ablation_pairs),
                         "with_lookahead_change_m":metric([r["profile_lateral"] for r in ablation_pairs]),
                         "without_lookahead_change_m":metric([r["history_only"] for r in ablation_pairs])}}


def display_case(samples,transitions,record,summary,graph):
    origin=common.prepare._ecef(graph["origin_lla_deg_m"])
    axes=common.basis(graph["origin_lla_deg_m"])
    def lonlat(p):
        return common.prepare.lonlat([origin[i]+axes[0][i]*p[0]+axes[1][i]*p[1] for i in range(3)])
    for sample in samples:
        p=sample["position_en_m"]
        sample["baseline_lonlat"]=lonlat(p)
        for key in ("segment","profile_lateral","profile_projected","profile_translation"):
            sample[key+"_lonlat"]=lonlat([p[i]+sample[key][i] for i in range(2)]) if sample[key] is not None else None
    tracks=[{"name":"Navigation baseline","samples":[[s["published_s"],*s["baseline_lonlat"],None] for s in samples]}]
    # Retain all timestamps, including abstention gaps, for the viewer.
    corner_events=sorted(transitions,key=lambda e:e["jumps"]["segment"],reverse=True)
    return {"dataset":record["dataset"],"variant":record["variant"],"mask":record["mask"],
            "samples":samples,"roads":common.road_geometry(graph,tracks),"metrics":summary,
            "corners":corner_events}


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--capture",type=Path,required=True)
    parser.add_argument("--output",type=Path,required=True)
    args=parser.parse_args()
    capture=args.capture.resolve()
    output=args.output.resolve()
    output.mkdir()
    manifest=json.loads((capture/"manifest.json").read_text())
    graph_path=CURRENT/"maps/road-graph.json"
    if digest(graph_path.read_bytes())!=manifest["graph_sha256"]:
        raise ValueError("Frozen graph changed")
    graph=json.loads(graph_path.read_text())
    edges={e["id"]:e for e in graph["edges"]}
    profile_graph=Graph(graph)
    report={"capture_manifest_sha256":digest((capture/"manifest.json").read_bytes()),
            "registration_sha256":digest((HERE/"registration.py").read_bytes()),
            "runner_sha256":digest(Path(__file__).read_bytes()),
            "settings":{"window_m":WINDOW_M,"window_s":WINDOW_S,"sample_spacing_m":SAMPLE_SPACING_M,
                        "min_span_m":MIN_SPAN_M,"max_gap_s":MAX_GAP_S,"station_search_m":STATION_SEARCH_M,
                        "lookahead_m":LOOKAHEAD_M,"max_branches":MAX_BRANCHES,"huber_m":HUBER_M,
                        "ridge":RIDGE,"max_shift_m":MAX_SHIFT_M,"max_backtrack_m":MAX_BACKTRACK_M,
                        "station_margin_m":STATION_MARGIN_M,"min_support":MIN_SUPPORT,
                        "ambiguity_cost_m2":AMBIGUITY_COST_M2,"ambiguity_shift_m":AMBIGUITY_SHIFT_M,
                        "corner_angle_deg":ANGLE_DEG,"adjacent_s":ADJACENT_S},"cases":[]}
    views=[]
    for record in manifest["cases"]:
        started=time.monotonic()
        path=capture/record["dataset"]/record["variant"]/"associations.jsonl.gz"
        raw=gzip.decompress(path.read_bytes())
        if digest(raw)!=record["rows_sha256"]:
            raise ValueError("Association input changed")
        rows=[json.loads(line) for line in raw.splitlines()]
        samples,transitions=analyze(rows,profile_graph,edges)
        summary={"full":summarize(samples,transitions),"focus":summarize(samples,transitions,record["mask"])}
        if record["dataset"].startswith("covered-parking") and record["mask"] is None:
            summary["intervals"]={f"{lo}-{hi}":summarize(samples,transitions,(lo,hi))
                                  for lo,hi in ((540,650),(1030,1070),(1122.5,1250),(1447,1506))}
        report["cases"].append({"dataset":record["dataset"],"variant":record["variant"],"mask":record["mask"],
                                "input_rows_sha256":record["rows_sha256"],**summary})
        views.append(display_case(samples,transitions,record,summary,graph))
        (output/"comparison.json").write_text(json.dumps({"schema":"trajectory-profile-comparison-v1","cases":views},
                                                          separators=(",",":"),allow_nan=False))
        report["comparison_sha256"]=digest((output/"comparison.json").read_bytes())
        (output/"summary.json").write_text(json.dumps(report,indent=2,allow_nan=False)+"\n")
        d=summary["focus"]["displacement"]; c=summary["focus"]["sharp_corners"]
        print(record["dataset"],record["variant"],"paired/eligible",d["paired"],d["available_segment"],
              "sharp corners",c["paired"],"/",c["available_segment"],
              "corner p95",[(k,c[k].get("p95")) for k in METHODS],"seconds",round(time.monotonic()-started,1),flush=True)


if __name__=="__main__":main()
