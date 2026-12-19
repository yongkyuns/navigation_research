"""Full-recording joint map/lane filter comparison with the independent baseline."""
from __future__ import annotations

import argparse
from collections import Counter
import gzip
import hashlib
import importlib.util
import json
import math
import os
from pathlib import Path
import statistics
import subprocess

HERE=Path(__file__).resolve().parent
FUSION=HERE.parents[1]
CURRENT=FUSION.parents[2]

def load_module(name,path):
    spec=importlib.util.spec_from_file_location(name,path)
    mod=importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod

residual=load_module("residual_replay",FUSION/"map_residuals/run.py")
prepare=load_module("map_display",FUSION/"map_view/prepare.py")
nearest=residual.nearest


def digest(path):
    h=hashlib.sha256()
    with path.open("rb") as stream:
        while block:=stream.read(1<<20): h.update(block)
    return h.hexdigest()


def stats(values):
    if not values:return {"count":0}
    values=sorted(values)
    return {"count":len(values),"rms":math.sqrt(statistics.mean(v*v for v in values)),
            "median":statistics.median(values),"p95":values[round(.95*(len(values)-1))],
            "p99":values[round(.99*(len(values)-1))],"max":values[-1]}


def basis(origin):
    lat,lon=map(math.radians,origin[:2])
    return ((-math.sin(lon),math.cos(lon),0.),
            (-math.sin(lat)*math.cos(lon),-math.sin(lat)*math.sin(lon),math.cos(lat)))


def en(vector,axes):
    return tuple(sum(a*b for a,b in zip(vector,k)) for k in axes)


def road_geometry(graph,tracks):
    samples=[s for t in tracks for s in t["samples"]]
    origin=prepare._ecef(graph["origin_lla_deg_m"])
    axes=basis(graph["origin_lla_deg_m"])
    low=[min(s[i] for s in samples)-.003 for i in (1,2)]
    high=[max(s[i] for s in samples)+.003 for i in (1,2)]
    roads,seen=[],set()
    for e in graph["edges"]:
        points=tuple(tuple(p) for p in e["points_enu_m"])
        if points in seen or points[::-1] in seen: continue
        seen.add(points)
        coords=[prepare.lonlat([origin[i]+axes[0][i]*p[0]+axes[1][i]*p[1] for i in range(3)]) for p in points]
        if any(all(min(a[i],b[i])<=high[i] and max(a[i],b[i])>=low[i] for i in range(2))
               for a,b in zip(coords,coords[1:])):
            roads.append({"edge_id":e["id"],"half_width_m":e["half_width_m"],"points_lonlat":coords})
    return roads


def display(rows,key,time_key,name,index,origin,axes):
    return {"name":name,"samples":[[round(r[time_key],6),*prepare.lonlat(r[key][:3]),
             round(index.distance(*en(tuple(r[key][j]-origin[j] for j in range(3)),axes)),5)]
             for i,r in enumerate(rows) if i%10==0 or i==len(rows)-1]}


def interval_samples(track,window):
    return [s for s in track["samples"] if window is None or window[0]<=s[0]<window[1]]


def summarize_tracks(tracks,window):
    return {("baseline" if i==0 else "joint"):nearest.metrics(t["samples"],window)
            for i,t in enumerate(tracks)}


def step_statistics(events,window):
    selected=[s for s in events if window is None or window[0]<=s["epoch_s"]<window[1]]
    applied=[s for s in selected if (s.get("update") or {}).get("status")=="Applied"]
    groups={"position_m":(0,3),"velocity_mps":(3,6),"attitude_rad":(6,9),
            "accel_correction_mps2":(9,12),"gyro_correction_radps":(12,15),"mount_rad":(15,18),
            "delay_s":(18,19),"height_m":(19,20),"rear_distance_m":(20,21)}
    return {"statuses":dict(Counter(s["update"]["status"] for s in selected)),
            "applied":len(applied),
            "map_residual_abs_m":stats([abs(s["update"]["prior_cross_track_m"]) for s in applied]),
            "direct_navigation_step":{key:stats([math.sqrt(sum(v*v for v in s["update"]["navigation_step"][lo:hi]))
                                                for s in applied]) for key,(lo,hi) in groups.items()},
            "largest_position_steps":[{"epoch_s":s["epoch_s"],"edge":s.get("selected_edge_id"),
                                       **s["update"]} for s in sorted(applied,key=lambda s:s["update"]["position_step_m"],
                                                                    reverse=True)[:8]]}


def impulses(rows,axes,window):
    values=[[],[],[]]
    for prev,r in zip(rows,rows[1:]):
        if window and not window[0]<=r["epoch_s"]<window[1]:continue
        dt=r["epoch_s"]-prev["epoch_s"]
        if not 0.<dt<=0.05:raise ValueError("Unexpected physical aperture")
        if any(x.get("assisted_state") is None for x in (prev,r)):continue
        v=[]
        for key in ("baseline_state","assisted_state"):
            a,b=prev[key],r[key]
            v.append(en([b[i]-a[i]-.5*dt*(a[i+3]+b[i+3]) for i in range(3)],axes))
        values[0].append(math.hypot(*v[0]))
        values[1].append(math.hypot(*v[1]))
        values[2].append(math.dist(*v))
    return {k:stats(v) for k,v in zip(("baseline_m","joint_m","paired_difference_m"),values)}


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    for name in ("build","binary","jar","output"):parser.add_argument("--"+name,type=Path,required=True)
    args=parser.parse_args()
    checkout,binary,jar,output=(p.resolve() for p in (args.build,args.binary,args.jar,args.output))
    patch=HERE/"joint-map-lane.patch"
    if subprocess.check_output(["git","diff"],cwd=checkout)!=patch.read_bytes():
        raise ValueError("Evaluator patch differs")
    prior=json.loads((HERE.parent/"full_state/evidence/manifest.json").read_text())
    pins=json.loads((FUSION/"map_residuals/evidence/manifest.json").read_text())
    pinned={c["dataset"]:c for c in pins["cases"]}
    graph_path=CURRENT/"maps/road-graph.json"
    if digest(graph_path)!=prior["graph_sha256"] or digest(jar)!=prior["jar_sha256"]:
        raise ValueError("Graph or Barefoot jar changed")
    graph=json.loads(graph_path.read_text())
    origin=prepare._ecef(graph["origin_lla_deg_m"])
    axes=basis(graph["origin_lla_deg_m"])
    index=nearest.SegmentIndex(graph["edges"])
    trafalgar=nearest.SegmentIndex([e for e in graph["edges"] if e["tags"].get("name")=="Trafalgar Road"])
    output.mkdir()
    classes=output/"classes"
    classes.mkdir()
    (classes/"barefoot-logback.xml").write_text('<configuration><root level="ERROR"/></configuration>')
    subprocess.run(["javac","-cp",str(jar),"-d",str(classes),str(FUSION/"BarefootFusion.java")],check=True)
    classpath=os.pathsep.join(map(str,(classes,jar)))
    report={"source":json.loads((checkout/"benchmark-build.json").read_text()),
            "patch_sha256":digest(patch),"binary_sha256":digest(binary),"jar_sha256":digest(jar),
            "graph_sha256":digest(graph_path),"runner_sha256":digest(Path(__file__)),
            "cases":[]}
    views=[]
    for c in prior["cases"]:
        name,variant,mask=c["dataset"],c["variant"],c["mask"]
        source=checkout/"web/datasets"/name
        inputs=output/name/"inputs"
        if not inputs.exists():
            inputs.parent.mkdir()
            if residual.evaluate.materialize_dataset(source,inputs,source/"manifest.json")!=pinned[name]["inputs"]:
                raise ValueError("Recording inputs changed")
        directory=output/name/variant
        directory.mkdir()
        exclusions=c["excluded_late_gnss_s"]
        masks=[[t-1e-7,t+1e-7] for t in exclusions] or ([mask] if mask else [])
        config={"schema":"road-benchmark-v1","gnss_masks_s":masks,"gnss_arrival_delay_s":0.,
                "barefoot_classpath":classpath,"joint_map_lane":True}
        sidecar=directory/"config.json"
        sidecar.write_text(json.dumps(config,indent=2)+"\n")
        prefix=directory/"joint"
        command=[binary,"--generic-replay-dir",inputs,"--profile-only","--export-run",prefix,
                 "--road-benchmark",sidecar,"--road-map",graph_path,"--road-mode","assist"]
        print(name,variant,flush=True)
        with prefix.with_suffix(".log").open("w") as log:
            process=subprocess.run(list(map(str,command)),stdout=log,stderr=subprocess.STDOUT)
        record={"dataset":name,"variant":variant,"mask":mask,"excluded_late_gnss_s":exclusions,"complete":False}
        report["cases"].append(record)
        path=prefix.with_suffix(".json")
        if not path.exists():
            record["failure"]=prefix.with_suffix(".log").read_text(errors="replace")[-2000:]
            (output/"summary.json").write_text(json.dumps(report,indent=2)+"\n")
            print(record["failure"],flush=True)
            continue
        result=json.loads(path.read_text())
        residual.evaluate.validate_csv_export(prefix.with_suffix(".csv"),result)
        bits=residual.baseline_bits(result)
        if bits!=c["baseline_bits_sha256"]:
            raise ValueError("Independent baseline changed")
        rows=result["epochs"]
        aided=[r for r in rows if r.get("assisted_state") is not None and r.get("assisted_published_at_s") is not None]
        if not aided:
            raise ValueError("No assisted output")
        complete=process.returncode==0 and not result.get("assisted_failure") and not result.get("association_failure") and len(aided)==len(rows)
        baseline=display(rows,"baseline_state","published_at_s","Navigation baseline",index,origin,axes)
        joint=display(aided,"assisted_state","assisted_published_at_s","Barefoot joint map/lane",index,origin,axes)
        tracks=[baseline,joint]
        settings=result["settings"]["joint_map_lane"]
        accepted=set(settings["accepted_nhc_epochs_s"])
        events=[r for r in result["associations"] if r.get("update")]
        applied=[r for r in events if r["update"]["status"]=="Applied"]
        if any(r["epoch_s"] not in accepted or r.get("assisted_nhc_accepted") is not True for r in applied):
            raise ValueError("Map update outside an accepted NHC epoch")
        if any(r.get("source_shadow_epoch_s",r["epoch_s"])>r["epoch_s"] or r["published_at_s"]>r["requested_at_s"] for r in applied):
            raise ValueError("Map update used future geometry")
        if any(r["update"]["status"]=="DuplicateCell" for r in events):
            raise ValueError("Unexpected repeated-cell guard")
        record.update(complete=complete,epochs=len(rows),aided_epochs=len(aided),baseline_bits_sha256=bits,
                      failure=result.get("assisted_failure"),association_failure=result.get("association_failure"),
                      late_receiver_rejections=settings["late_receiver_rejections"],
                      accepted_nhc_epochs=len(accepted),map_settings={k:v for k,v in settings.items() if k not in ("accepted_nhc_epochs_s","late_receiver_rejections")},
                      full=summarize_tracks(tracks,None),focus=summarize_tracks(tracks,mask),
                      full_events=step_statistics(events,None),focus_events=step_statistics(events,mask),
                      full_impulse=impulses(rows,axes,None),focus_impulse=impulses(rows,axes,mask))
        if mask:
            record["mask_nhc_epochs"]=sum(mask[0]<=t<mask[1] for t in accepted)
        if name.startswith("covered-parking") and mask is None:
            for window in ((540,650),(1030,1070)):
                record.setdefault("trafalgar",{})[f"{window[0]}-{window[1]}"]={
                    **summarize_tracks([display(rows,"baseline_state","published_at_s","baseline",trafalgar,origin,axes),
                                         display(aided,"assisted_state","assisted_published_at_s","joint",trafalgar,origin,axes)],window),
                    "events":step_statistics(events,window)}
        metrics=[]
        for i,t in enumerate(tracks):
            m={**nearest.metrics(t["samples"]),"applied":len(applied) if i else 0,"partial":not complete and i==1}
            if mask:
                m["mask_metrics"]={"reference_errors_m":{"assisted" if i else "baseline":{"rmse":nearest.metrics(t["samples"],mask)["rmse_m"]}}}
            metrics.append(m)
        views.append({"dataset":name+" · joint map/lane","mask":mask,"roads":road_geometry(graph,tracks),
                      "traces":tracks,"metrics":metrics,"centerline_metric":True,
                      "status":"Nearest frozen road centerline distance. Joint full-state map/lane uncertainty at accepted NHC epochs."
                               +("" if complete else " Aided replay incomplete.")})
        comparison=output/"comparison.json"
        comparison.write_text(json.dumps({"cases":views},separators=(",",":"),allow_nan=False))
        report["comparison_sha256"]=digest(comparison)
        (output/"summary.json").write_text(json.dumps(report,indent=2,allow_nan=False)+"\n")
        path.unlink()
        prefix.with_suffix(".csv").unlink()
        print("  complete",complete,"applied",len(applied),"nearest RMS",[(k,round(v["rmse_m"],3)) for k,v in record["focus"].items()],
              "max map step",record["full_events"]["direct_navigation_step"]["position_m"].get("max"),"late",len(record["late_receiver_rejections"]),flush=True)
    if not all(c["complete"] for c in report["cases"]):
        raise RuntimeError("Incomplete aided replay")


if __name__=="__main__":main()
