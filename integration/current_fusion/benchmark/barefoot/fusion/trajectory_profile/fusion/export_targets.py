"""Export causal 2D profile targets and the unregularized normal information."""
from __future__ import annotations

import argparse
import gzip
import hashlib
import json
from pathlib import Path
import sys

import numpy as np

HERE=Path(__file__).resolve().parent
PROFILE=HERE.parent
FUSION=PROFILE.parent
CURRENT=FUSION.parents[2]
sys.path.insert(0,str(PROFILE))
import registration as reg

TARGET_DELAY_S=0.02
WEAK_RELATIVE_INFORMATION=0.05


def digest(data):
    return hashlib.sha256(data).hexdigest()


class InformationCapture:
    """Record the normal matrix of the exact previously evaluated fit.

    The original registration's optimizer and selection are unchanged. Capture
    the final correspondence information for each full-2D candidate, then use
    the candidate selected by the original estimator.
    """
    def __init__(self,graph):
        self.estimator=reg.Registration(graph)
        self.fits=[]

    def estimate(self,row):
        self.fits.clear()
        original=reg.fit_route
        def instrument(legs,points,reference,travel,seed,direction=None):
            fit=original(legs,points,reference,travel,seed,direction)
            if fit is not None and direction is None:
                shift=fit["shift"]
                match=reg.correspondences(legs,points,reference,travel,shift)
                if match is None:
                    raise ValueError("Selected fit lost finite correspondence")
                normals,_,interior,distance,_=match
                weight=interior*np.minimum(1.,reg.HUBER_M/np.maximum(distance,1e-12))/len(points)
                information=normals.T@(weight[:,None]*normals)
                self.fits.append((shift.copy(),fit["fit_rms"],information))
            return fit
        reg.fit_route=instrument
        try:
            result=self.estimator.estimate(row)
        finally:
            reg.fit_route=original
        shift=result.get("profile_translation_en_m")
        if shift is None:
            return None
        matches=[(rms,info) for d,rms,info in self.fits if np.array_equal(d,np.asarray(shift))
                 and rms==result["full_fit_rms"]]
        if not matches:
            raise ValueError("Could not recover selected 2D fit information")
        rms,information=matches[0]
        eigen,axes=np.linalg.eigh(information)
        # Weak-direction information comes only from actual normal geometry,
        # never from the regularizer that stabilizes the translation estimate.
        strengths=np.maximum(eigen,0.)[::-1]
        directions=axes[:,::-1].T
        strengths[1]=max(0.,strengths[1]-WEAK_RELATIVE_INFORMATION*strengths[0])
        strengths/=max(1.,rms*rms)
        return {"translation_en_m":shift,"directions_en":directions.tolist(),
                "information_m2_inv":strengths.tolist(),"fit_rms_m":rms,
                "normal_rank_ratio":result["full_rank_ratio"]}


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--capture",type=Path,required=True)
    parser.add_argument("--output",type=Path,required=True)
    args=parser.parse_args()
    args.output.mkdir()
    cap=json.loads((args.capture/"manifest.json").read_text())
    old_raw=gzip.decompress((PROFILE/"evidence/comparison.json.gz").read_bytes())
    old_summary=json.loads((PROFILE/"evidence/summary.json").read_text())
    if digest(old_raw)!=old_summary["comparison_sha256"]:
        raise ValueError("Prior evaluated profile targets differ")
    prior=json.loads(old_raw)["cases"]
    graph_path=CURRENT/"maps/road-graph.json"
    if digest(graph_path.read_bytes())!=cap["graph_sha256"]:
        raise ValueError("Frozen graph differs")
    graph=reg.Graph(json.loads(graph_path.read_text()))
    manifest={"target_delay_s":TARGET_DELAY_S,"weak_relative_information":WEAK_RELATIVE_INFORMATION,
              "prior_comparison_sha256":digest(old_raw),"registration_sha256":digest((PROFILE/"registration.py").read_bytes()),
              "capture_manifest_sha256":digest((args.capture/"manifest.json").read_bytes()),"cases":[]}
    for record,view in zip(cap["cases"],prior,strict=True):
        name,variant=record["dataset"],record["variant"]
        if (name,variant)!=(view["dataset"],view["variant"]):
            raise ValueError("Prior and capture cases differ")
        raw=gzip.decompress((args.capture/name/variant/"associations.jsonl.gz").read_bytes())
        if digest(raw)!=record["rows_sha256"]:
            raise ValueError("Capture rows differ")
        rows=[json.loads(line) for line in raw.splitlines()]
        targets=[]
        engine=InformationCapture(graph)
        for row,expected in zip(rows,view["samples"],strict=True):
            if row["epoch_s"]!=expected["epoch_s"] or row["raw_edge_id"]!=expected["edge"]:
                raise ValueError("Prior association identity changed")
            target=engine.estimate(row)
            if (target is None)!=(expected["profile_translation"] is None):
                raise ValueError("Prior target coverage differs")
            if target is not None and not np.array_equal(target["translation_en_m"],expected["profile_translation"]):
                raise ValueError("Prior 2D translation changed")
            targets.append({"epoch_s":row["epoch_s"],"published_s":row["published_s"],
                            "available_s":row["published_s"]+TARGET_DELAY_S,"edge_id":row["raw_edge_id"],"target":target})
        directory=args.output/name/variant
        directory.mkdir(parents=True)
        path=directory/"targets.json"
        path.write_text(json.dumps(targets,separators=(",",":"),allow_nan=False))
        eligible=[t["target"] for t in targets if t["target"] is not None]
        manifest["cases"].append({"dataset":name,"variant":variant,"mask":record["mask"],
                                  "association_epochs":len(rows),"targets":len(eligible),
                                  "rank2_factors":sum(t["information_m2_inv"][1]>0 for t in eligible),
                                  "targets_sha256":digest(path.read_bytes()),"baseline_bits_sha256":record["baseline_bits_sha256"]})
        print(name,variant,len(eligible),"targets",manifest["cases"][-1]["rank2_factors"],"rank 2",flush=True)
    (args.output/"manifest.json").write_text(json.dumps(manifest,indent=2)+"\n")


if __name__=="__main__":main()
