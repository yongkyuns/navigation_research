"""Full-recording GNSS-anchored drift comparison with the independent baseline."""
from __future__ import annotations

import argparse
import gzip
import importlib.util
import json
import math
import os
from pathlib import Path
import subprocess

HERE=Path(__file__).resolve().parent
FUSION=HERE.parents[1]
CURRENT=FUSION.parents[2]
spec=importlib.util.spec_from_file_location("joint_replay_helpers",HERE.parent/"fusion/run.py")
common=importlib.util.module_from_spec(spec)
spec.loader.exec_module(common)
residual,prepare,nearest=common.residual,common.prepare,common.nearest
digest,basis,en=common.digest,common.basis,common.en
stats,road_geometry,display=common.stats,common.road_geometry,common.display
summarize_tracks,impulses=common.summarize_tracks,common.impulses


def rotate(q,v):
    w,x,y,z=q
    t=(2*(y*v[2]-z*v[1]),2*(z*v[0]-x*v[2]),2*(x*v[1]-y*v[0]))
    return (v[0]+w*t[0]+y*t[2]-z*t[1],
            v[1]+w*t[1]+z*t[0]-x*t[2],
            v[2]+w*t[2]+x*t[1]-y*t[0])


def rear_en(state,rear_fixed,origin,axes):
    q=state[16:20]
    lever=(rear_fixed[0]-state[22],rear_fixed[1],rear_fixed[2])
    lever=rotate((q[0],-q[1],-q[2],-q[3]),lever)
    lever=rotate(state[6:10],lever)
    return en([state[i]+lever[i]-origin[i] for i in range(3)],axes)


def anchor_diagnostic(events,rows,rear_fixed,origin,axes):
    # Both trajectories use an identical diagnostic offset established from
    # the independent baseline at the actual GNSS anchor. The transition
    # continuation probability is shared, while the fresh component is also
    # computed from the independent baseline. No road factor updates this
    # diagnostic offset, so it is separate from the aided EKF's posterior.
    by_epoch={r["epoch_s"]:r for r in rows}
    reference=None
    output=[]
    for event in events:
        update=event["update"]
        status=update["status"]
        if status in ("NoAnchor","AnchorLost"):
            reference=None
        if status not in ("GnssAnchored","LaneTransition") and update.get("anchor_before_m") is None:
            continue
        row=by_epoch[event["epoch_s"]]
        if row.get("assisted_state") is None:
            continue
        candidate=next(c for c in event["candidates"] if c["edge_id"]==event["selected_edge_id"])
        tangent=candidate["tangent_enu"]
        normal=(-tangent[1],tangent[0])
        start=candidate["segment_enu_m"][0]
        def lateral(key):
            p=rear_en(row[key],rear_fixed,origin,axes)
            return sum((p[i]-start[i])*normal[i] for i in range(2))
        b,a=lateral("baseline_state"),lateral("assisted_state")
        if status=="GnssAnchored":
            reference=b
        elif status=="LaneTransition":
            if reference is None:
                raise ValueError("Connected transfer without earlier diagnostic anchor")
            pt=update["transition_probability"]
            reference=pt*reference+(1-pt)*b
        elif reference is not None:
            output.append({"epoch_s":row["epoch_s"],"published_at_s":row["published_at_s"],
                           "edge":event["selected_edge_id"],"status":status,"reference_offset_m":reference,
                           "baseline_m":b-reference,"joint_m":a-reference,
                           "inlier_probability":update.get("interval_probability")})
    return output


def drift_summary(samples,window):
    focus=[r for r in samples if window is None or window[0]<=r["epoch_s"]<window[1]]
    return {**{k:stats([abs(r[k+"_m"]) for r in focus]) for k in ("baseline","joint")},
            "samples":len(focus),"applied":sum(r["status"]=="Applied" for r in focus)}


def step_statistics(events,window):
    result=common.step_statistics(events,window)
    selected=[r["update"] for r in events if window is None or window[0]<=r["epoch_s"]<window[1]]
    result["transition_probability"]=stats([r["transition_probability"] for r in selected if r.get("transition_probability") is not None])
    result["transition_gap_s"]=stats([r["support_gap_s"] for r in selected if r.get("support_gap_s") is not None])
    result["inlier_probability"]=stats([r["interval_probability"] for r in selected if r.get("interval_probability") is not None])
    return result


def impulse_series(rows,axes):
    # Keep the largest 100 Hz horizontal kinematic impulse in each display
    # bin, preserving isolated jumps that point-decimation would miss.
    result=[]
    peak=[0.,0.]
    for i,(prev,row) in enumerate(zip(rows,rows[1:]),1):
        dt=row["epoch_s"]-prev["epoch_s"]
        for j,key in enumerate(("baseline_state","assisted_state")):
            a,b=prev.get(key),row.get(key)
            if a is None or b is None:
                continue
            impulse=math.hypot(*en([b[k]-a[k]-.5*dt*(a[k+3]+b[k+3]) for k in range(3)],axes))
            peak[j]=max(peak[j],impulse)
        if i%10==0 or i==len(rows)-1:
            result.append([row["published_at_s"],*peak])
            peak=[0.,0.]
    return result


def paired_separation(rows,axes,window):
    return stats([math.hypot(*en([r["assisted_state"][i]-r["baseline_state"][i] for i in range(3)],axes))
                  for r in rows if r.get("assisted_state") is not None
                  and (window is None or window[0]<=r["epoch_s"]<window[1])])


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    for name in ("build","binary","jar","output"):parser.add_argument("--"+name,type=Path,required=True)
    args=parser.parse_args()
    checkout,binary,jar,output=(p.resolve() for p in (args.build,args.binary,args.jar,args.output))
    patch=HERE/"anchored-drift.patch"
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
                "barefoot_classpath":classpath,"anchored_drift":True}
        sidecar=directory/"config.json"
        sidecar.write_text(json.dumps(config,indent=2)+"\n")
        prefix=directory/"drift"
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
        joint=display(aided,"assisted_state","assisted_published_at_s","Barefoot anchored drift",index,origin,axes)
        tracks=[baseline,joint]
        settings=result["settings"]["anchored_drift"]
        accepted=set(settings["accepted_nhc_epochs_s"])
        gnss_accepted=set(settings["accepted_gnss_position_epochs_s"])
        events=[r for r in result["associations"] if r.get("update")]
        anchors=[r for r in events if r["update"]["status"]=="GnssAnchored"]
        if any(r["epoch_s"] not in gnss_accepted or r.get("assisted_gnss_position_accepted") is not True for r in anchors):
            raise ValueError("Offset anchored without accepted GNSS position")
        if any(r["epoch_s"] in gnss_accepted for r in events if r["update"]["status"]=="Applied"):
            raise ValueError("Map correction reapplied on GNSS anchor epoch")
        applied=[r for r in events if r["update"]["status"]=="Applied"]
        if any(r["epoch_s"] not in accepted or r.get("assisted_nhc_accepted") is not True for r in applied):
            raise ValueError("Map update outside an accepted NHC epoch")
        transfers=[r for r in events if r["update"]["status"]=="LaneTransition"]
        if any(r["epoch_s"] not in accepted or r.get("assisted_nhc_accepted") is not True for r in transfers):
            raise ValueError("Road transition outside accepted NHC epoch")
        if any(r.get("source_shadow_epoch_s",r["epoch_s"])>r["epoch_s"] or r["published_at_s"]>r["requested_at_s"] for r in applied+anchors+transfers):
            raise ValueError("Map factor or anchor used future geometry")
        if any(r["update"]["status"]=="DuplicateCell" for r in events):
            raise ValueError("Unexpected repeated-cell guard")
        if any(r["update"]["status"]=="InvalidCovariance" for r in events):
            raise ValueError("Invalid joint covariance")
        drift=anchor_diagnostic(events,rows,settings["rear_fixed_car"],origin,axes)
        record.update(complete=complete,epochs=len(rows),aided_epochs=len(aided),baseline_bits_sha256=bits,
                      failure=result.get("assisted_failure"),association_failure=result.get("association_failure"),
                      late_receiver_rejections=settings["late_receiver_rejections"],
                      accepted_nhc_epochs=len(accepted),accepted_gnss_epochs=len(gnss_accepted),
                      map_settings={k:v for k,v in settings.items() if k not in ("accepted_nhc_epochs_s","accepted_gnss_position_epochs_s","late_receiver_rejections")},
                      full_drift=drift_summary(drift,None),focus_drift=drift_summary(drift,mask),
                      full=summarize_tracks(tracks,None),focus=summarize_tracks(tracks,mask),
                      full_events=step_statistics(events,None),focus_events=step_statistics(events,mask),
                      full_impulse=impulses(rows,axes,None),focus_impulse=impulses(rows,axes,mask),
                      full_separation=paired_separation(rows,axes,None),focus_separation=paired_separation(rows,axes,mask))
        if mask:
            record["mask_nhc_epochs"]=sum(mask[0]<=t<mask[1] for t in accepted)
        if name.startswith("covered-parking") and mask is None:
            for window in ((1122.5,1250.),(1447.,1506.)):
                record.setdefault("natural",{})[f"{window[0]}-{window[1]}"]={
                    "nearest":summarize_tracks(tracks,window),"events":step_statistics(events,window),
                    "impulses":impulses(rows,axes,window),"drift":drift_summary(drift,window),
                    "separation":paired_separation(rows,axes,window)}
            for window in ((540,650),(1030,1070)):
                record.setdefault("trafalgar",{})[f"{window[0]}-{window[1]}"]={
                    **summarize_tracks([display(rows,"baseline_state","published_at_s","baseline",trafalgar,origin,axes),
                                         display(aided,"assisted_state","assisted_published_at_s","joint",trafalgar,origin,axes)],window),
                    "events":step_statistics(events,window)}
        metrics=[]
        for i,t in enumerate(tracks):
            m={**nearest.metrics(t["samples"]),"applied":len(applied) if i else 0,"partial":not complete and i==1}
            key="baseline" if i==0 else "joint"
            m["focus_impulse_p99_m"]=record["focus_impulse"][key+"_m"].get("p99")
            m["focus_impulse_max_m"]=record["focus_impulse"][key+"_m"].get("max")
            m["focus_anchored_drift_rmse_m"]=record["focus_drift"][key].get("rms")
            m["focus_map_step_max_m"]=record["focus_events"]["direct_navigation_step"]["position_m"].get("max") if i else 0.
            if mask:
                m["mask_metrics"]={"reference_errors_m":{"assisted" if i else "baseline":{"rmse":nearest.metrics(t["samples"],mask)["rmse_m"]}}}
            metrics.append(m)
        views.append({"dataset":name+" · anchored drift","mask":mask,"roads":road_geometry(graph,tracks),
                      "traces":tracks,"metrics":metrics,"centerline_metric":True,
                      "diagnostics":{"impulse":impulse_series(rows,axes),
                                     "drift":[[r["published_at_s"],abs(r["baseline_m"]),abs(r["joint_m"])] for r in drift]},
                      "status":"Nearest frozen road centerline distance. Anchored drift and kinematic impulse metrics for the selected interval."
                               +("" if complete else " Aided replay incomplete.")})
        comparison=output/"comparison.json"
        comparison.write_text(json.dumps({"cases":views},separators=(",",":"),allow_nan=False))
        report["comparison_sha256"]=digest(comparison)
        (output/"summary.json").write_text(json.dumps(report,indent=2,allow_nan=False)+"\n")
        # Preserve a compact causal anchor/transition and paired drift archive.
        retained={"anchors":[{"epoch_s":r["epoch_s"],"edge":r.get("selected_edge_id"),
                             "update":r["update"]} for r in events if r["update"]["status"] in ("GnssAnchored","LaneTransition","AnchorLost")],
                  "drift_samples":drift}
        with gzip.open(directory/"anchor-drift.json.gz","wt") as stream:
            json.dump(retained,stream,separators=(",",":"),allow_nan=False)
        path.unlink()
        prefix.with_suffix(".csv").unlink()
        print("  complete",complete,"applied",len(applied),"nearest RMS",[(k,round(v["rmse_m"],3)) for k,v in record["focus"].items()],
              "max map step",record["full_events"]["direct_navigation_step"]["position_m"].get("max"),"late",len(record["late_receiver_rejections"]),flush=True)
    if not all(c["complete"] for c in report["cases"]):
        raise RuntimeError("Incomplete aided replay")


if __name__=="__main__":main()
