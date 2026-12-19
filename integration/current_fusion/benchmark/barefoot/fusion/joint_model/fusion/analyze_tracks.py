"""Measure paired display-track displacement and natural-outage map agreement."""
from __future__ import annotations

import argparse
import gzip
import hashlib
import importlib.util
import json
import math
from pathlib import Path
import statistics

HERE=Path(__file__).resolve().parent
FUSION=HERE.parents[1]
CURRENT=FUSION.parents[2]
spec=importlib.util.spec_from_file_location("nearest",FUSION/"nearest_road/evaluate.py")
nearest=importlib.util.module_from_spec(spec)
spec.loader.exec_module(nearest)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--evidence",type=Path,required=True)
    args=parser.parse_args()
    directory=args.evidence
    summary=json.loads((directory/"summary.json").read_text())
    raw=gzip.decompress((directory/"comparison.json.gz").read_bytes())
    if hashlib.sha256(raw).hexdigest()!=summary["comparison_sha256"]:
        raise ValueError("Comparison payload differs")
    graph=json.loads((CURRENT/"maps/road-graph.json").read_text())
    origin=graph["origin_lla_deg_m"]
    result={"comparison_sha256":summary["comparison_sha256"],"cases":[]}
    for case,record in zip(json.loads(raw)["cases"],summary["cases"]):
        baseline,aided=case["traces"]
        b,a=baseline["samples"],aided["samples"]
        if not record["complete"] or len(a)!=len(b):
            raise ValueError("Incomplete paired trajectories")
        # Both display tracks are sampled from the same physical navigation rows.
        # Geodetic display coordinates are rounded, so this is an approximate
        # horizontal displacement in map ENU at the recorded same-row epochs.
        pairs=[]
        for br,ar in zip(b,a):
            pb=nearest.project_enu([br[2],br[1],0.],origin)[:2]
            pa=nearest.project_enu([ar[2],ar[1],0.],origin)[:2]
            pairs.append((br[0],ar[0],math.dist(pb,pa)))
        def score(interval):
            rows=[r for r in pairs if interval is None or interval[0]<=r[0]<interval[1]]
            if not rows:return {"samples":0}
            largest=max(rows,key=lambda r:r[2])
            return {"samples":len(rows),"paired_rms_m":math.sqrt(statistics.mean(r[2]**2 for r in rows)),
                    "max_m":largest[2],"max_publication_s":largest[0],
                    "max_publication_difference_s":max(abs(r[0]-r[1]) for r in rows)}
        out={"dataset":record["dataset"],"variant":record["variant"],"full":score(None)}
        if record["mask"]:
            m=record["mask"]
            out.update(mask=score(m),post_mask=score((m[1],math.inf)))
        if record["dataset"].startswith("covered-parking") and record["variant"]=="full":
            out["natural"]={f"{lo}-{hi}":{"baseline":nearest.metrics(b,(lo,hi)),
                           "joint":nearest.metrics(a,(lo,hi)),"paired":score((lo,hi))}
                           for lo,hi in ((1122.5,1250.),(1447.,1506.))}
        result["cases"].append(out)
    (directory/"track-comparison.json").write_text(json.dumps(result,indent=2,allow_nan=False)+"\n")


if __name__=="__main__":main()
