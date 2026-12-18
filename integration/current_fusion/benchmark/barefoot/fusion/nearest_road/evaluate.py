"""Evaluate the retained map trajectories using only finite frozen road geometry."""
from __future__ import annotations

import argparse
from functools import lru_cache
import gzip
import hashlib
import json
import math
from pathlib import Path
import statistics
import random
import sys

HERE = Path(__file__).resolve().parent
FUSION = HERE.parent
CURRENT = FUSION.parents[2]
sys.path.insert(0, str(CURRENT))
from prepare_map import project_enu

FOCUS = (540,650)
NATURAL = ((1122.5,1250.),(1447.,1506.))


class SegmentIndex:
    """Exact nearest finite line-segment lookup with bounding-box pruning."""
    def __init__(self, edges):
        segments = set()
        for edge in edges:
            for a,b in zip(edge["points_enu_m"],edge["points_enu_m"][1:]):
                segments.add(tuple(sorted((tuple(a),tuple(b)))))
        self.segments = len(segments)
        legs = [(a[0],a[1],b[0],b[1],b[0]-a[0],b[1]-a[1],1/math.dist(a,b)**2) for a,b in sorted(segments)]
        self.root = self._build(legs)

    @staticmethod
    def _bounds(legs):
        return (min(min(v[0],v[2]) for v in legs), min(min(v[1],v[3]) for v in legs),
                max(max(v[0],v[2]) for v in legs), max(max(v[1],v[3]) for v in legs))

    def _build(self,legs):
        box = self._bounds(legs)
        if len(legs)<=12:
            return box, legs, None
        axis = 0 if box[2]-box[0]>=box[3]-box[1] else 1
        legs.sort(key=lambda v:v[axis]+v[axis+2])
        mid = len(legs)//2
        return box, self._build(legs[:mid]), self._build(legs[mid:])

    @staticmethod
    def _lower(box,x,y):
        dx=max(box[0]-x,0.,x-box[2]);dy=max(box[1]-y,0.,y-box[3]);return dx*dx+dy*dy

    def distance(self,x,y):
        lower=self._lower
        best=float("inf")
        stack=[(0., self.root)]
        while stack:
            limit,node=stack.pop()
            if limit>=best: continue
            _,left,right=node
            if right is None:
                for a,b,_,_,dx,dy,inv in left:
                    frac=max(0.,min(1.,((x-a)*dx+(y-b)*dy)*inv))
                    d=(x-a-frac*dx)**2+(y-b-frac*dy)**2
                    if d<best:best=d
            else:
                low_left=lower(left[0],x,y);low_right=lower(right[0],x,y)
                if low_left<=low_right:
                    if low_right<best:stack.append((low_right,right))
                    if low_left<best:stack.append((low_left,left))
                else:
                    if low_left<best:stack.append((low_left,left))
                    if low_right<best:stack.append((low_right,right))
        return math.sqrt(best)


def validate_index(index, edges):
    """Check indexed distances against an exhaustive finite-segment search."""
    segments = [(a, b) for edge in edges for a, b in zip(edge["points_enu_m"], edge["points_enu_m"][1:])]
    rng = random.Random(20261217)
    points = [(rng.uniform(-5000, 7000), rng.uniform(-5000, 4000)) for _ in range(12)]
    points.append((100000., 100000.))
    for x, y in points:
        best = math.inf
        for a, b in segments:
            dx, dy = b[0]-a[0], b[1]-a[1]
            fraction = min(1., max(0., ((x-a[0])*dx+(y-a[1])*dy)/(dx*dx+dy*dy)))
            best = min(best, math.hypot(x-a[0]-fraction*dx, y-a[1]-fraction*dy))
        if not math.isclose(index.distance(x, y), best, abs_tol=1e-8):
            raise ValueError("Indexed distance differs from exhaustive search")
    return len(points)


def metrics(rows,interval=None):
    values=[r[3] for r in rows if interval is None or interval[0]<=r[0]<interval[1]]
    if not values:return {"samples":0,"rmse_m":None,"endpoint_m":None}
    ordered=sorted(values)
    return {"samples":len(values),"rmse_m":math.sqrt(sum(v*v for v in values)/len(values)),
            "median_m":statistics.median(values),"p95_m":ordered[round(.95*(len(values)-1))],
            "maximum_m":ordered[-1],"endpoint_m":values[-1],
            "within_1m_fraction":sum(v<=1 for v in values)/len(values),
            "within_3m_fraction":sum(v<=3 for v in values)/len(values),
            "within_6m_fraction":sum(v<=6 for v in values)/len(values)}


def digest(path):return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    parser=argparse.ArgumentParser(description=__doc__); parser.add_argument("--output",type=Path,required=True);args=parser.parse_args()
    graph_path=CURRENT/"maps/road-graph.json"; graph=json.loads(graph_path.read_text()); index=SegmentIndex(graph["edges"])
    origin=graph["origin_lla_deg_m"]
    # The stored map trajectories are geographical coordinates at ~10 Hz;
    # project them into the same zero-height East/North plane as road vertices.
    @lru_cache(maxsize=250_000)
    def distance(lon,lat):
        e,n,_=project_enu([lat,lon,0.],origin)
        return index.distance(e,n)

    sources={"corridor_12m":FUSION/"map_view/evidence", "centerline_0m":FUSION/"centerline/evidence",
             "continuous_latch":FUSION/"centerline/latch/evidence"}
    output=args.output; output.mkdir()
    report={"complete":False,"metric":"Euclidean distance to nearest finite mapped road segment, regardless of matcher selection, in the frozen local EN map plane",
            "sample_period":"retained map trajectory samples (~0.1 s), including final available state", "graph_sha256":digest(graph_path),
            "unique_segments": index.segments, "exhaustive_validation_points": validate_index(index, graph["edges"]),
            "evaluator_sha256": digest(Path(__file__)), "source_sha256":{},"cases":[]}
    views=[]
    for mode,path in sources.items():
        archive=path/"comparison.json.gz"; payload=gzip.decompress(archive.read_bytes()); report["source_sha256"][mode]=digest(archive)
        summary=json.loads((path/"summary.json").read_text()); original=summary.get("full_run",summary)
        if original.get("graph_sha256")!=report["graph_sha256"]:raise ValueError(f"Frozen graph differs: {mode}")
        if mode=="corridor_12m" and hashlib.sha256(payload).hexdigest()!=summary["comparison_sha256"]:raise ValueError("Corridor payload hash differs")
        if mode=="centerline_0m" and digest(archive)!=json.loads((path/"manifest.json").read_text())["files"]["comparison.json.gz"]:raise ValueError("Centerline payload hash differs")
        if mode=="continuous_latch" and digest(archive)!=json.loads((path/"manifest.json").read_text())["comparison.json.gz"]:raise ValueError("Lock payload hash differs")
        for case in json.loads(payload)["cases"]:
            name=case["dataset"].split(" · ")[0]; variant=case["variant"]
            print(mode,name,variant,flush=True)
            record={"model":mode,"dataset":name,"variant":variant,"mask":case["mask"],"tracks":{}}
            # Reference coordinates/values never enter the distance calculation.
            original_tracks=case["traces"]
            first=original_tracks[0] if original_tracks[0]["name"].startswith("GNSS") else {"name":"Reference unavailable","samples":[]}
            tracks=[first,*original_tracks[1:]]
            comparisons=[]
            for i,track in enumerate(tracks):
                rows=[[t,lon,lat,round(distance(lon,lat),5)] for t,lon,lat,_ in track["samples"]]
                comparisons.append({"name":track["name"],"samples":rows})
                if i==0 and not rows:continue
                key=("input_gnss","baseline","native","barefoot")[i]
                valid=metrics(rows); partial=i>0 and case["metrics"][i-1].get("partial",False)
                record["tracks"][key]={"full":valid,"partial":partial}
                if name.startswith("covered-parking"):
                    record["tracks"][key]["focus_540_650"]=metrics(rows,FOCUS)
                    record["tracks"][key]["natural_parking_intervals"]=[metrics(rows,period) for period in NATURAL]
                if case["mask"] is not None:record["tracks"][key]["mask"]=metrics(rows,case["mask"])
            # Only compare aided and baseline at common sampled publication times.
            baseline={r[0]:r for r in comparisons[1]["samples"]}
            for i,key in ((2,"native"),(3,"barefoot")):
                paired=[(baseline[r[0]],r) for r in comparisons[i]["samples"] if r[0] in baseline]
                record["tracks"][key]["paired_baseline"]=metrics([a for a,_ in paired])
                record["tracks"][key]["paired_aided"]=metrics([b for _,b in paired])
                if name.startswith("covered-parking"):
                    record["tracks"][key]["paired_focus_baseline"] = metrics([a for a,_ in paired], FOCUS)
                    record["tracks"][key]["paired_focus_aided"] = metrics([b for _,b in paired], FOCUS)
            data={**case,"dataset":name+" · "+{"corridor_12m":"12 m corridor","centerline_0m":"0 m centerline","continuous_latch":"continuous lock"}[mode],"traces":comparisons,"metrics":[]}
            if name.startswith("covered-parking") and case["mask"] is None:data["focus"]=FOCUS
            for i,arm in enumerate(("baseline","native","barefoot")):
                score=record["tracks"][arm]; m={**score["full"],"partial":score["partial"],"applied":case["metrics"][i]["applied"]}
                if "focus_540_650" in score:m["focus_rmse_m"]=score["focus_540_650"]["rmse_m"]
                if "mask" in score:
                    key="baseline" if i==0 else "assisted"
                    m["mask_metrics"]={"reference_errors_m":{key:{"rmse":score["mask"]["rmse_m"]}}}
                data["metrics"].append(m)
            data["status"]="Distance to nearest frozen road segment (m); no reference CSV used."+(" "+case["status"] if case.get("status") else "")
            views.append(data);report["cases"].append(record)
        (output/"summary.json").write_text(json.dumps(report,indent=2)+"\n")
    # Keep the requested interval as the initial view, with the unmasked zero-width case selected.
    views.sort(key=lambda c:c.get("focus") is not None and "0 m centerline" in c["dataset"])
    (output/"comparison.json").write_text(json.dumps({"cases":views},separators=(",",":"),allow_nan=False))
    report["complete"] = True
    report["comparison_sha256"] = digest(output/"comparison.json")
    (output/"summary.json").write_text(json.dumps(report,indent=2)+"\n")
    print(f"Completed {len(views)} cases, {index.segments} unique map legs, {distance.cache_info()}",flush=True)


if __name__=="__main__":main()
