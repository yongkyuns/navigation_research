"""Compare the committed segment factor and causal 2D profile target in fusion."""
from __future__ import annotations

import argparse
from collections import Counter
import hashlib
import importlib.util
import json
import math
import os
from pathlib import Path
import subprocess

HERE=Path(__file__).resolve().parent
FUSION=HERE.parents[1]
CURRENT=FUSION.parents[2]
spec=importlib.util.spec_from_file_location("previous_comparison",FUSION/"joint_model/fusion/run.py")
common=importlib.util.module_from_spec(spec)
spec.loader.exec_module(common)
digest=common.digest
residual=common.residual
nearest=common.nearest
ARMS=("segment","profile")


def event_stats(events,window):
    focus=[e for e in events if window is None or window[0]<=e["epoch_s"]<window[1]]
    updates=[e for e in focus if e.get("update")]
    applied=[e for e in updates if e["update"]["status"]=="Applied"]
    profile=[e["profile_admission"] for e in applied if e.get("profile_admission")]
    return {"statuses":dict(Counter(e["update"]["status"] for e in updates)),
            "withheld":dict(Counter(e["withheld_reason"] for e in focus if e.get("withheld_reason"))),
            "applied":len(applied),"rank2_applied":sum(p["information_m2_inv"][1]>0 for p in profile),
            "direct_map_step_m":common.stats([e["update"]["position_step_m"] for e in applied]),
            "profile_fit_rms_m":common.stats([p["fit_rms_m"] for p in profile]),
            "information_strong":common.stats([p["information_m2_inv"][0] for p in profile]),
            "information_weak":common.stats([p["information_m2_inv"][1] for p in profile]),
            "dominant_residual_m":common.stats([abs(e["update"]["prior_cross_track_m"]) for e in applied]),
            "largest_steps":[{"epoch_s":e["epoch_s"],"edge":e.get("selected_edge_id"),**e["update"],
                              "profile_admission":e.get("profile_admission")}
                             for e in sorted(applied,key=lambda e:e["update"]["position_step_m"],reverse=True)[:8]]}


def kinematic_series(rows,axes):
    # Preserve the largest full-rate horizontal impulse in each display bin.
    samples=[]
    peaks=[0.,0.]
    for i,(prev,row) in enumerate(zip(rows,rows[1:]),1):
        dt=row["epoch_s"]-prev["epoch_s"]
        for j,key in enumerate(("baseline_state","assisted_state")):
            a,b=prev.get(key),row.get(key)
            if a is None or b is None:
                continue
            v=common.en([b[k]-a[k]-.5*dt*(a[k+3]+b[k+3]) for k in range(3)],axes)
            peaks[j]=max(peaks[j],math.hypot(*v))
        if i%10==0 or i==len(rows)-1:
            samples.append([row["published_at_s"],*peaks])
            peaks=[0.,0.]
    return samples


def separation(rows,axes,window):
    values=[math.hypot(*common.en([r["assisted_state"][i]-r["baseline_state"][i] for i in range(3)],axes))
            for r in rows if r.get("assisted_state") is not None and (window is None or window[0]<=r["epoch_s"]<window[1])]
    return common.stats(values)


def separation_series(rows,axes):
    return [[r["published_at_s"],math.hypot(*common.en([r["assisted_state"][i]-r["baseline_state"][i] for i in range(3)],axes))]
            for j,r in enumerate(rows) if r.get("assisted_state") is not None and (j%10==0 or j==len(rows)-1)]


def arm_result(binary,inputs,graph_path,classpath,case,arm,target_path,directory,graph,index,trafalgar,origin,axes):
    directory.mkdir()
    exclusions=case["excluded_late_gnss_s"]
    masks=[[t-1e-7,t+1e-7] for t in exclusions] or ([case["mask"]] if case["mask"] else [])
    config={"schema":"road-benchmark-v1","gnss_masks_s":masks,"gnss_arrival_delay_s":0.,
            "barefoot_classpath":classpath,"road_update_half_width_m":0.,"continuous_centerline":True,
            "lateral_position_only":True,"nhc_synchronized_lateral":True,"record_late_assisted_rejections":True}
    if arm=="profile":
        config["profile_targets_path"]=str(target_path)
    sidecar=directory/"config.json"
    sidecar.write_text(json.dumps(config,indent=2)+"\n")
    prefix=directory/"fused"
    command=[binary,"--generic-replay-dir",inputs,"--profile-only","--export-run",prefix,
             "--road-benchmark",sidecar,"--road-map",graph_path,"--road-mode","assist"]
    with prefix.with_suffix(".log").open("w") as log:
        process=subprocess.run(list(map(str,command)),stdout=log,stderr=subprocess.STDOUT)
    path=prefix.with_suffix(".json")
    if not path.exists():
        raise RuntimeError(prefix.with_suffix(".log").read_text(errors="replace")[-2000:])
    result=json.loads(path.read_text())
    residual.evaluate.validate_csv_export(prefix.with_suffix(".csv"),result)
    bits=residual.baseline_bits(result)
    if bits!=case["baseline_bits_sha256"]:
        raise ValueError("Independent baseline changed")
    rows=result["epochs"]
    aided=[r for r in rows if r.get("assisted_state") is not None and r.get("assisted_published_at_s") is not None]
    complete=process.returncode==0 and not result.get("assisted_failure") and not result.get("association_failure") and len(aided)==len(rows)
    if not aided:
        raise RuntimeError("No aided output")
    baseline=common.display(rows,"baseline_state","published_at_s","Navigation baseline",index,origin,axes)
    name="Road-aided segment" if arm=="segment" else "Barefoot 2D profile"
    track=common.display(aided,"assisted_state","assisted_published_at_s",name,index,origin,axes)
    settings=result["settings"]
    accepted=set(settings["assisted_accepted_nhc_epochs_s"])
    events=result["associations"]
    applied=[r for r in events if (r.get("update") or {}).get("status")=="Applied"]
    if any(r["epoch_s"] not in accepted or r.get("assisted_nhc_accepted") is not True for r in applied):
        raise ValueError("Map factor outside accepted NHC")
    if any(r.get("source_shadow_epoch_s",r["epoch_s"])>r["epoch_s"] or r["published_at_s"]>r["requested_at_s"] for r in applied):
        raise ValueError("Map factor used future association")
    if arm=="profile":
        sources=[r["profile_admission"] for r in applied]
        if len({s["source_epoch_s"] for s in sources})!=len(sources):
            raise ValueError("Profile source reused")
        for event,s in zip(applied,sources):
            if (s["source_epoch_s"]>event["epoch_s"] or s["source_available_s"]>event["requested_at_s"]
                or s["current_shadow_published_s"]>event["requested_at_s"]):
                raise ValueError("Noncausal profile target")
    elif any(r.get("profile_admission") for r in applied):
        raise ValueError("Segment arm unexpectedly used profile")
    if any((r.get("update") or {}).get("status")=="InvalidCovariance" for r in events):
        raise ValueError("Invalid covariance")
    mask=case["mask"]
    record={"complete":complete,"baseline_bits_sha256":bits,"epochs":len(rows),"aided_epochs":len(aided),
            "failure":result.get("assisted_failure"),"association_failure":result.get("association_failure"),
            "late_receiver_rejections":settings.get("assisted_late_receiver_rejections",[]),
            "accepted_nhc":len(accepted),"mask_accepted_nhc":sum(mask[0]<=t<mask[1] for t in accepted) if mask else None,
            "full":common.summarize_tracks([baseline,track],None),"focus":common.summarize_tracks([baseline,track],mask),
            "full_events":event_stats(events,None),"focus_events":event_stats(events,mask),
            "full_impulse":common.impulses(rows,axes,None),"focus_impulse":common.impulses(rows,axes,mask),
            "full_separation":separation(rows,axes,None),"focus_separation":separation(rows,axes,mask)}
    if case["dataset"].startswith("covered-parking") and mask is None:
        for window in ((540,650),(1030,1070)):
            tracks=[common.display(rows,"baseline_state","published_at_s","baseline",trafalgar,origin,axes),
                    common.display(aided,"assisted_state","assisted_published_at_s","aided",trafalgar,origin,axes)]
            record.setdefault("trafalgar",{})[f"{window[0]}-{window[1]}"]={
                "nearest":common.summarize_tracks(tracks,window),"events":event_stats(events,window)}
        for window in ((1122.5,1250.),(1447.,1506.)):
            record.setdefault("natural",{})[f"{window[0]}-{window[1]}"]={
                "nearest":common.summarize_tracks([baseline,track],window),"events":event_stats(events,window),
                "impulses":common.impulses(rows,axes,window),"separation":separation(rows,axes,window)}
    series=kinematic_series(rows,axes)
    pair=separation_series(rows,axes)
    path.unlink()
    prefix.with_suffix(".csv").unlink()
    print(" ",arm,"complete",complete,"factors",len(applied),"rank2",record["full_events"]["rank2_applied"],
          "mask RMS",round(record["focus"]["joint"]["rmse_m"],3),
          "max step",round(record["full_events"]["direct_map_step_m"].get("max",0),3),
          "late",len(record["late_receiver_rejections"]),flush=True)
    return record,baseline,track,series,pair


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    for name in ("build","binary","capture","targets","jar","output"):
        parser.add_argument("--"+name,type=Path,required=True)
    args=parser.parse_args()
    checkout,binary,capture,targets,jar,output=(getattr(args,k).resolve() for k in ("build","binary","capture","targets","jar","output"))
    patch=HERE/"profile-fusion.patch"
    if subprocess.check_output(["git","diff"],cwd=checkout)!=patch.read_bytes():
        raise ValueError("Evaluator patch differs")
    capture_manifest=json.loads((capture/"manifest.json").read_text())
    target_manifest=json.loads((targets/"manifest.json").read_text())
    graph_path=CURRENT/"maps/road-graph.json"
    if digest(graph_path)!=capture_manifest["graph_sha256"] or digest(jar)!=capture_manifest["jar_sha256"]:
        raise ValueError("Frozen graph or Barefoot changed")
    if digest(capture/"manifest.json")!=target_manifest["capture_manifest_sha256"]:
        raise ValueError("Profile target capture changed")
    graph=json.loads(graph_path.read_text())
    origin=common.prepare._ecef(graph["origin_lla_deg_m"])
    axes=common.basis(graph["origin_lla_deg_m"])
    index=nearest.SegmentIndex(graph["edges"])
    trafalgar=nearest.SegmentIndex([e for e in graph["edges"] if e["tags"].get("name")=="Trafalgar Road"])
    output.mkdir()
    classes=output/"classes"
    classes.mkdir()
    (classes/"barefoot-logback.xml").write_text('<configuration><root level="ERROR"/></configuration>')
    subprocess.run(["javac","-cp",str(jar),"-d",str(classes),str(FUSION/"BarefootFusion.java")],check=True)
    classpath=os.pathsep.join(map(str,(classes,jar)))
    report={"source":json.loads((checkout/"benchmark-build.json").read_text()),
            "patch_sha256":digest(patch),"binary_sha256":digest(binary),"runner_sha256":digest(Path(__file__)),
            "capture_manifest_sha256":digest(capture/"manifest.json"),"target_manifest_sha256":digest(targets/"manifest.json"),
            "graph_sha256":digest(graph_path),"jar_sha256":digest(jar),"cases":[]}
    views=[]
    for case,pin in zip(capture_manifest["cases"],target_manifest["cases"],strict=True):
        name,variant,mask=case["dataset"],case["variant"],case["mask"]
        if (name,variant)!=(pin["dataset"],pin["variant"]):
            raise ValueError("Target case differs")
        target_path=targets/name/variant/"targets.json"
        if digest(target_path)!=pin["targets_sha256"]:
            raise ValueError("Target stream differs")
        inputs=capture/name/"inputs"
        directory=output/name/variant
        directory.mkdir(parents=True)
        print(name,variant,flush=True)
        records={}; tracks=[]; series=[]; pairs=[]
        for arm in ARMS:
            record,baseline,track,impulse,pair=arm_result(binary,inputs,graph_path,classpath,case,arm,target_path,
                                                            directory/arm,graph,index,trafalgar,origin,axes)
            records[arm]=record
            if not tracks:
                tracks.append(baseline)
            elif baseline!=tracks[0]:
                raise ValueError("Baseline display changed")
            tracks.append(track);series.append(impulse);pairs.append(pair)
        report["cases"].append({"dataset":name,"variant":variant,"mask":mask,"arms":records})
        metrics=[]
        for i,t in enumerate(tracks):
            record=records[ARMS[max(i-1,0)]]
            key="baseline" if i==0 else "joint"
            m={**nearest.metrics(t["samples"]),"applied":record["full_events"]["applied"] if i else 0,
               "partial":i>0 and not record["complete"],
               "focus_impulse_p99_m":record["focus_impulse"][key+"_m"].get("p99"),
               "focus_impulse_max_m":record["focus_impulse"][key+"_m"].get("max"),
               "focus_pair_rms_m":record["focus_separation"].get("rms") if i else 0.,
               "focus_map_step_max_m":record["focus_events"]["direct_map_step_m"].get("max") if i else 0.}
            if mask:
                m["mask_metrics"]={"reference_errors_m":{"assisted" if i else "baseline":{"rmse":nearest.metrics(t["samples"],mask)["rmse_m"]}}}
            metrics.append(m)
        # Align diagnostics by shadow publication time, even if an aided arm
        # did not publish at every physical epoch.
        impulse_b={r[0]:r[1:] for r in series[0]}
        impulse_p={r[0]:r[1:] for r in series[1]}
        impulse=[[t,impulse_b[t][0],impulse_b[t][1],impulse_p[t][1]] for t in impulse_b if t in impulse_p]
        pair_b=dict(pairs[0]);pair_p=dict(pairs[1])
        pair=[[t,0.,v,pair_p[t]] for t,v in pair_b.items() if t in pair_p]
        views.append({"dataset":name+" · profile fusion","mask":mask,"traces":tracks,"metrics":metrics,
                      "roads":common.road_geometry(graph,tracks),"centerline_metric":True,
                      "diagnostics":{"impulse":impulse,"separation":pair},
                      "status":"Nearest frozen centerline distance. Actual fused outputs; 2D profile geometry weights at causal NHC epochs."})
        comparison=output/"comparison.json"
        comparison.write_text(json.dumps({"cases":views},separators=(",",":"),allow_nan=False))
        report["comparison_sha256"]=digest(comparison)
        (output/"summary.json").write_text(json.dumps(report,indent=2,allow_nan=False)+"\n")
    if not all(arm["complete"] for case in report["cases"] for arm in case["arms"].values()):
        raise RuntimeError("Incomplete aided replays")


if __name__=="__main__":main()
