"""Pooled original-recording continuity and lookahead diagnostics."""
from __future__ import annotations

import argparse
import gzip
import hashlib
import json
import math
from pathlib import Path

from run import ANGLE_DEG, METHODS, metric, paired_stats


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--comparison",type=Path,required=True)
    parser.add_argument("--summary",type=Path,required=True)
    parser.add_argument("--output",type=Path,required=True)
    args=parser.parse_args()
    raw=args.comparison.read_bytes()
    if args.comparison.suffix==".gz":
        raw=gzip.decompress(raw)
    summary=json.loads(args.summary.read_text())
    if hashlib.sha256(raw).hexdigest()!=summary["comparison_sha256"]:
        raise ValueError("Comparison differs from executed summary")
    cases=[c for c in json.loads(raw)["cases"] if c["variant"]=="full"]
    samples=[s for c in cases for s in c["samples"]]
    adjacent=[s for s in samples if s.get("jumps")]
    corners=[{**event,"dataset":c["dataset"]} for c in cases for event in c["corners"] if event["angle_deg"]>=ANGLE_DEG]
    paired=[e for e in corners if all(e["jumps"][k] is not None for k in METHODS)]
    primary=[s for s in samples if s["profile_lateral"] is not None]
    ablation=[s for s in primary if s["history_only"] is not None]
    examples={}
    for method in METHODS:
        event=max(paired,key=lambda e:e["jumps"][method])
        case=next(c for c in cases if c["dataset"]==event["dataset"])
        after=next(s for s in case["samples"] if s["epoch_s"]==event["epoch_s"])
        before=next(s for s in case["samples"] if s["published_s"]==event["previous_published_s"])
        examples[method]={"event":event,"before":{k:before[k] for k in (*METHODS,"full_rank_ratio","full_fit_rms")},
                          "after":{k:after[k] for k in (*METHODS,"full_rank_ratio","full_fit_rms")}}
    result={"comparison_sha256":summary["comparison_sha256"],"original_recordings":len(cases),
            "displacement":paired_stats(samples),
            "adjacent_change":paired_stats(adjacent,True),
            "same_segment_change":paired_stats([s for s in adjacent if s.get("transition")=="Same segment"],True),
            "sharp_adjacent_corners":paired_stats([e for e in corners if e["adjacent"]],True),
            "sharp_reentry_corners":paired_stats([e for e in corners if not e["adjacent"]],True),
            "combined_sharp_corners":paired_stats(corners,True),
            "lookahead":{"lateral_registered":len(primary),"lateral_used":sum(s["lookahead_used"] for s in primary),
                         "full_used":sum(s["full_lookahead_used"] for s in samples),
                         "history_only_paired":len(ablation),
                         "lateral_difference_m":metric([math.dist(s["profile_lateral"],s["history_only"]) for s in ablation])},
            "largest_corner_examples":examples}
    args.output.write_text(json.dumps(result,indent=2,allow_nan=False)+"\n")


if __name__=="__main__":main()
