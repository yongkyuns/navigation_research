"""Validate numerical observability results and rear-axle map linearization."""
from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np

from analyze import frame, rotation, skew, map_row


def exp_rotation(v):
    a=np.linalg.norm(v)
    if not a: return np.eye(3)
    K=skew(v/a)
    return np.eye(3)+np.sin(a)*K+(1-np.cos(a))*(K@K)


def validate_map_row():
    state=np.zeros(23)
    state[6:10]=[.8,.1,-.2,.5]
    state[16:20]=[.9,-.2,.1,.1]
    state[22]=1.7
    rear=np.array([0.,.3,-.2])
    en,_=frame([43.,-79.,100.],{"initialization":{"priorStd":[1.]*21}})
    row={"state":state,"tangent_en":[.6,.8]}
    h,n=map_row(row,en,rear)
    C_es,C_cs=rotation(state[6:10]),rotation(state[16:20])
    def factor(dx):
        C=exp_rotation(dx[6:9])@C_es@C_cs.T@exp_rotation(-dx[15:18])
        r=rear-np.array([state[22]+dx[20],0.,0.])
        return n@en@(dx[:3]+C@r)
    steps=np.eye(21)*1e-5
    numerical=np.array([(factor(d)-factor(-d))/2e-5 for d in steps])
    err=float(np.max(np.abs(numerical-h)))
    assert err<1e-8
    return err


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--summary",type=Path,required=True)
    args=parser.parse_args()
    data=json.loads(args.summary.read_text())
    assert len(data["cases"])==9
    windows=0
    for case in data["cases"]:
        for name,w in case["windows"].items():
            windows+=1
            base=w["sensor_process_noise_whitened"]
            joint=w["process_noise_whitened_map_sensitivity"]
            b,f,g=map(np.asarray,(base["singular_values"],joint["fixed_map"]["singular_values"],
                                  joint["marginalized_map"]["singular_values"]))
            # Adding map constraints with free nuisance cannot remove data
            # information from the original sensor likelihood.
            assert np.all(g+np.maximum(1e-8,b*1e-8)>=b),(case["dataset"],name,"marginal vs sensor")
            assert np.all(f+np.maximum(1e-8,g*1e-8)>=g),(case["dataset"],name,"fixed vs marginal")
            if name.endswith("_strict_gnss_free"):
                assert not w["accepted_blocks"].get("gnss_position",0)
                assert not w["accepted_blocks"].get("gnss_velocity",0)
                for design in (base,joint["fixed_map"],joint["marginalized_map"]):
                    assert design["marginal_block_singular_values"]["delay"][0]<1e-10
                    assert design["marginal_block_singular_values"]["antenna_height"][0]<1e-10
    print(f"Nine full replays; {windows} time-window information spectra satisfy conditional information ordering.")
    print("Strict GNSS-free windows have no admitted receiver factors and zero delay/height sensitivity.")
    print(f"Rear-axle map Jacobian finite-difference max absolute error: {validate_map_row():.3g}")
    print(f"Shared-noise likelihood vs dense batch max difference: {data['noise_whitening_reference_max_error']:.3g}")


if __name__=="__main__":
    main()
