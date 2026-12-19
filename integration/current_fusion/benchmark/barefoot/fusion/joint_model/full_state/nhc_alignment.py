"""Retain navigation states at accepted NHC apertures for causal map alignment."""
from __future__ import annotations

import argparse
import gzip
import hashlib
import importlib.util
import json
from pathlib import Path
import struct

HERE=Path(__file__).resolve().parent
spec=importlib.util.spec_from_file_location("residual_replay",HERE.parents[1]/"map_residuals/run.py")
residual=importlib.util.module_from_spec(spec)
spec.loader.exec_module(residual)
HEADER=struct.Struct("<9B2d18f")


def accepted_nhc(path):
    epochs=set()
    with path.open("rb") as stream:
        while raw:=stream.read(HEADER.size):
            if len(raw)!=HEADER.size: raise ValueError("Truncated trace")
            kind,columns,rows,mask,*rest=HEADER.unpack(raw)
            if kind==1 and mask&4: epochs.add(rest[6])
            stream.seek((21+rows)*columns*4,1)
    return epochs


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run",type=Path,required=True)
    parser.add_argument("--binary",type=Path,required=True)
    args=parser.parse_args()
    manifest=args.run/"manifest.json"
    report={"source_manifest_sha256":digest(manifest),"script_sha256":digest(Path(__file__)),"cases":[]}
    for case in json.loads(manifest.read_text())["cases"]:
        name,variant=case["dataset"],case["variant"]
        directory=args.run/name/variant
        print(name,variant,flush=True)
        masks=[[t-1e-7,t+1e-7] for t in case["excluded_late_gnss_s"]] or ([case["mask"]] if case["mask"] else [])
        config={"schema":"road-benchmark-v1","gnss_masks_s":masks,"gnss_arrival_delay_s":0.}
        result,execution=residual.replay(args.binary,args.run/name/"inputs",None,config,directory/"nhc-state-only")
        if result is None or residual.baseline_bits(result)!=case["baseline_bits_sha256"]:
            raise ValueError("Observation-free recorder changed baseline")
        epochs=accepted_nhc(directory/"linearizations.bin")
        out=directory/"nhc_states.jsonl.gz"
        rows=0
        with out.open("wb") as stream,gzip.GzipFile(filename="",fileobj=stream,mode="wb",mtime=0) as gz:
            for row in result["epochs"]:
                if row["epoch_s"] in epochs:
                    record={"epoch_s":row["epoch_s"],"published_s":row["published_at_s"],"state":row["baseline_state"]}
                    gz.write((json.dumps(record,separators=(",",":"),allow_nan=False)+"\n").encode())
                    rows+=1
        if rows!=len(epochs):
            raise ValueError(f"Missing accepted NHC state: {len(epochs)-rows}")
        report["cases"].append({"dataset":name,"variant":variant,"epochs":rows,
                               "baseline_bits_sha256":case["baseline_bits_sha256"],"nhc_states_sha256":digest(out),
                               "execution":execution})
        (args.run/"nhc-state-manifest.json").write_text(json.dumps(report,indent=2)+"\n")
        print(f"  verified {rows} accepted NHC state epochs",flush=True)


if __name__=="__main__":
    main()
