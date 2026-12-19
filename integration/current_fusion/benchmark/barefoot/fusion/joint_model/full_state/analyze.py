"""Actual-runtime 21-state observability and conditional map geometry diagnostics."""
from __future__ import annotations

import argparse
from collections import Counter, defaultdict
from bisect import bisect_right
import gzip
import hashlib
import importlib.util
import json
import math
from pathlib import Path
import struct

import numpy as np

HERE = Path(__file__).resolve().parent
spec=importlib.util.spec_from_file_location("residual_analysis",HERE.parents[1]/"map_residuals/analyze.py")
residual=importlib.util.module_from_spec(spec)
spec.loader.exec_module(residual)
HEADER=struct.Struct("<9B2d18f")
N=21
GROUPS={"position":slice(0,3),"velocity":slice(3,6),"attitude":slice(6,9),
        "accel_correction":slice(9,12),"gyro_correction":slice(12,15),
        "mount":slice(15,18),"delay":slice(18,19),"antenna_height":slice(19,20),
        "rear_distance":slice(20,21)}
BLOCKS=("gnss_position","gnss_velocity","rear_axle","gyro_turn")
LABELS=("p_N","p_E","p_D","v_N","v_E","v_D","att_N","att_E","att_D",
        "accel_x","accel_y","accel_z","gyro_x","gyro_y","gyro_z",
        "mount_x","mount_y","mount_z","delay","height","rear_distance")
RANK_RTOL=1e-10


def digest(path):
    h=hashlib.sha256()
    with path.open("rb") as stream:
        while block:=stream.read(1<<20): h.update(block)
    return h.hexdigest()


def read_trace(path):
    with path.open("rb") as stream:
        while raw:=stream.read(HEADER.size):
            if len(raw)!=HEADER.size: raise ValueError("Truncated trace header")
            kind,columns,rows,mask,rejected,*rest=HEADER.unpack(raw)
            dimensions=rest[:4]
            start,end=rest[4:6]
            if kind not in (0,1,2) or not 21<=columns<=65 or rows>10 or mask&rejected or not start<end:
                raise ValueError("Invalid trace header")
            if rows!=sum(d for i,d in enumerate(dimensions) if mask&(1<<i)):
                raise ValueError("Accepted block dimensions differ from measurement rows")
            payload=stream.read((N+rows)*columns*4)
            if len(payload)!=(N+rows)*columns*4: raise ValueError("Truncated factor rows")
            factors=np.frombuffer(payload,dtype="<f4").reshape((N+rows,columns)).astype(float)
            if not np.isfinite(factors).all(): raise ValueError("Nonfinite factor")
            J=np.eye(N)
            J[6:9,6:9]=np.asarray(rest[6:15]).reshape(3,3)
            J[15:18,15:18]=np.asarray(rest[15:24]).reshape(3,3)
            F=J@factors[:N,:N]
            L=J@factors[:N,N:]
            H=factors[N:,:N]
            V=factors[N:,N:]
            yield kind,start,end,mask,rejected,dimensions,F,L,H,V


def frame(origin,profile):
    lat,lon=map(math.radians,origin[:2])
    east=np.array([-math.sin(lon),math.cos(lon),0.])
    north=np.array([-math.sin(lat)*math.cos(lon),-math.sin(lat)*math.sin(lon),math.cos(lat)])
    down=np.cross(north,east)
    en=np.vstack((east,north))
    ned=np.vstack((north,east,down))
    D=np.eye(N)
    for base in (0,3,6): D[base:base+3,base:base+3]=ned.T
    D=D@np.diag(profile["initialization"]["priorStd"])
    return en,D


def skew(v):
    x,y,z=v
    return np.array([[0.,-z,y],[z,0.,-x],[-y,x,0.]])


def rotation(q):
    q=np.asarray(q,dtype=float)
    q=q/np.linalg.norm(q)
    w,v=q[0],q[1:]
    return (w*w-v@v)*np.eye(3)+2*np.outer(v,v)+2*w*skew(v)


def map_row(row,en,rear):
    tangent=row["tangent_en"]
    n=np.array([-tangent[1],tangent[0]])
    n_e=n@en
    state=row["state"]
    C=rotation(state[6:10])@rotation(state[16:20]).T
    r_c=np.asarray(rear)-np.array([state[22],0.,0.])
    r_e=C@r_c
    h=np.zeros(N)
    h[:3]=n_e
    h[6:9]=-n_e@skew(r_e)
    h[15:18]=n_e@C@skew(r_c)
    h[20]=-n_e@C[:,0]
    return h,n


def align_nhc(rows,states,en,rear,association_groups):
    """Use the latest published moving admission, with actual rear-axle support."""
    times=[r["epoch_s"] for r in rows]
    aligned={}
    reasons=Counter()
    ages=[]
    for sample in states:
        t,published=sample["epoch_s"],sample["published_s"]
        i=bisect_right(times,t)-1
        while i>=0 and rows[i]["published_s"]>published:
            i-=1
        if i<0 or t-times[i]>.2:
            reasons["no_recent_causal_geometry"]+=1
            continue
        source=rows[i]
        if source["epoch_s"] not in association_groups:
            reasons["withheld_or_stationary_source"]+=1
            continue
        state=sample["state"]
        C=rotation(state[6:10])@rotation(state[16:20]).T
        r_e=C@(np.asarray(rear)-np.array([state[22],0.,0.]))
        # The source position is already in the exact frozen graph frame.
        pos=np.asarray(source["position_en_m"])+en@(np.asarray(state[:3])-source["state"][:3]+r_e)
        velocity=en@np.asarray(state[3:6])
        tangent=np.asarray(source["tangent_en"])
        a,b=np.asarray(source["segment_en_m"])
        along=tangent@(pos-a)
        if not 0.<=along<=np.linalg.norm(b-a):
            reasons["rear_axle_outside_finite_segment"]+=1
            continue
        speed=np.linalg.norm(velocity)
        if speed<2. or tangent@velocity<.5*speed:
            reasons["moving_heading_incompatible"]+=1
            continue
        row={**source,"state":state}
        h,n=map_row(row,en,rear)
        aligned[t]=h,n,association_groups[source["epoch_s"]]
        ages.append(t-source["epoch_s"])
        reasons["admitted"]+=1
    return aligned,{"accepted_nhc_epochs":len(states),"outcomes":dict(reasons),
                    "causal_geometry_age_s":{"median":float(np.median(ages)) if ages else None,
                                              "maximum":max(ages) if ages else None}}


def factor_matrix(rows):
    return np.vstack(rows) if rows else np.empty((0,N))


def spectrum(matrix):
    if not len(matrix):
        return {"rows":0,"rank":0,"singular_values":[],"modes_at_least_one":0,"weak_modes":[]}
    R=np.linalg.qr(matrix,mode="r")
    _,s,vt=np.linalg.svd(R,full_matrices=True)
    s=np.pad(s,(0,N-len(s)))
    rank=int(np.count_nonzero(s>s[0]*RANK_RTOL)) if s[0] else 0
    weak=[]
    for i in range(N-1,max(-1,N-6),-1):
        v=vt[i]
        top=sorted(zip(LABELS,np.abs(v)),key=lambda pair:-pair[1])[:4]
        contributions={k:float(v[sl]@v[sl]) for k,sl in GROUPS.items()}
        weak.append({"singular_value":float(s[i]),"dominant_coordinates":dict((k,float(x)) for k,x in top),
                     "block_squared_components":contributions})
    marginal={}
    blocks={**GROUPS,"horizontal_position":slice(0,2),"horizontal_velocity":slice(3,5)}
    for name,sl in blocks.items():
        selected=np.arange(N)[sl]
        other=np.setdiff1d(np.arange(N),selected)
        A,B=R[:,selected],R[:,other]
        U,sv,_=np.linalg.svd(B,full_matrices=False)
        nuisance_rank=int(np.count_nonzero(sv>sv[0]*RANK_RTOL)) if len(sv) and sv[0]>0. else 0
        U=U[:,:nuisance_rank]
        values=np.linalg.svd(A-U@(U.T@A),compute_uv=False)
        marginal[name]=np.pad(values,(0,len(selected)-len(values))).tolist()
    return {"rows":len(matrix),"rank":rank,"rank_relative_1e-8":int(np.count_nonzero(s>s[0]*1e-8)) if s[0] else 0,
            "singular_values":s.tolist(),"modes_at_least_one":int(np.count_nonzero(s>=1.)),
            "weak_modes":weak,"marginal_block_singular_values":marginal}


def marginal_map(rows,normals,groups):
    if not rows:
        return np.empty((0,N)),{"offset_groups":0,"map_translation_rank":0}
    M=np.asarray(rows)
    B=np.asarray(normals)
    by_group=defaultdict(list)
    for i,g in enumerate(groups): by_group[g].append(i)
    for indices in by_group.values():
        M[indices]-=M[indices].mean(axis=0)
        B[indices]-=B[indices].mean(axis=0)
    U,s,_=np.linalg.svd(B,full_matrices=False)
    rank=int(np.count_nonzero(s>1e-10*math.sqrt(len(B))))
    U=U[:,:rank]
    M-=U@(U.T@M)
    return M,{"offset_groups":len(by_group),"map_translation_rank":rank}


def noise_condition(F,L,H,V,S,P):
    """Conditional likelihood of admitted sensor rows given initial error.
    S is state sensitivity, P is covariance due only to process disturbances."""
    if not len(H):
        return F@S,F@P@F.T+L@L.T,np.empty((0,S.shape[1]))
    Y=H@S
    innovation=H@P@H.T+V@V.T
    chol=np.linalg.cholesky((innovation+innovation.T)*.5)
    white=np.linalg.solve(chol,Y)
    C=F@P@H.T+L@V.T
    K=np.linalg.solve(chol.T,np.linalg.solve(chol,C.T)).T
    A=F-K@H
    B=L-K@V
    return A@S,A@P@A.T+B@B.T,white


def receiver_apertures(path):
    """Read only headers to locate actual accepted GNSS blocks."""
    accepted=[]
    with path.open("rb") as stream:
        while raw:=stream.read(HEADER.size):
            if len(raw)!=HEADER.size: raise ValueError("Truncated trace header")
            kind,columns,rows,mask,*rest=HEADER.unpack(raw)
            # The first five entries are rejected flag and four dimensions.
            start,end=rest[5:7]
            if kind==1 and mask&3:
                accepted.append((start,end))
            stream.seek((N+rows)*columns*4,1)
    return accepted


def strict_gap(lo,hi,apertures):
    """Longest subwindow with no admitted GNSS aperture overlapping it."""
    gaps=[]
    cursor=lo
    receiver=[]
    for start,end in apertures:
        if end<=lo or start>=hi: continue
        receiver.append([start,end])
        if start>cursor: gaps.append((cursor,min(start,hi)))
        cursor=max(cursor,end)
    if cursor<hi: gaps.append((cursor,hi))
    return max(gaps,key=lambda pair:pair[1]-pair[0]),receiver


class JointLikelihood:
    """Noise-conditioned sensitivity including free map translation and run offsets.

    Causally aligned road rows at accepted NHC epochs enter this diagnostic. Their
    local variance is a unit sensitivity experiment, not a calibrated map prior.
    """
    def __init__(self,D,groups):
        self.offsets={g:i for i,g in enumerate(sorted(groups))}
        self.S=np.column_stack((D,np.zeros((N,2+len(self.offsets)))))
        self.P=np.zeros((N,N))
        self.rows=[]
        self.map_count=0

    def propagate(self,F,L,H,V):
        self.S,self.P,W=noise_condition(F,L,H,V,self.S,self.P)
        self.P=(self.P+self.P.T)*.5
        if len(W): self.rows.append(W)

    def map(self,h,n,g):
        sensitivity=h@self.S
        sensitivity[N:N+2]-=n
        sensitivity[N+2+self.offsets[g]]-=1.
        variance=float(h@self.P@h+1.)
        self.rows.append(sensitivity[None,:]/math.sqrt(variance))
        gain=self.P@h/variance
        self.S-=np.outer(gain,sensitivity)
        A=np.eye(N)-np.outer(gain,h)
        self.P=A@self.P@A.T+np.outer(gain,gain)
        self.P=(self.P+self.P.T)*.5
        self.map_count+=1

    def summarize(self):
        if not self.rows:
            return {"map_rows":0}
        rows=np.vstack(self.rows)
        reduced=np.linalg.qr(rows,mode="r")
        A,B=reduced[:,:N],reduced[:,N:]
        U,s,_=np.linalg.svd(B,full_matrices=False)
        rank=int(np.count_nonzero(s>s[0]*RANK_RTOL)) if len(s) and s[0]>0. else 0
        U=U[:,:rank]
        marginalized=A-U@(U.T@A)
        fixed,free=spectrum(A),spectrum(marginalized)
        fixed["rows"]=free["rows"]=len(rows)
        return {"map_rows":self.map_count,"nuisance_columns":B.shape[1],"nuisance_rank":rank,
                "fixed_map":fixed,"marginalized_map":free}


class Window:
    def __init__(self,lo,hi,D,map_rows,aligned_rows):
        self.lo,self.hi=lo,hi
        self.D=D
        self.map_rows=map_rows
        self.aligned_rows=aligned_rows
        self.epoch=None
        self.first=None
        self.last=None
        self.phi=D.copy()
        self.S=D.copy()
        self.P=np.zeros((N,N))
        self.sensor=[]
        self.stochastic=[]
        self.map=[]
        self.normals=[]
        self.groups=[]
        self.map_seen=set()
        self.counts=Counter()
        self.block_count=Counter()
        self.block_rows=Counter()
        self.rejected=Counter()
        self.joint=JointLikelihood(D,{g for t,(_,_,g) in aligned_rows.items() if lo<=t<=hi})

    def add_map(self,t,phi):
        if t in self.map_rows and t not in self.map_seen:
            h,n,g=self.map_rows[t]
            self.map.append(h@phi)
            self.normals.append(n)
            self.groups.append(g)
            self.map_seen.add(t)

    def consume(self,entry):
        kind,start,end,mask,rejected,dimensions,F,L,H,V=entry
        if start<self.lo or end>self.hi: return
        if self.epoch is None:
            self.first=self.epoch=start
        if start!=self.epoch:
            raise ValueError(f"Trace transition gap in window: {start} vs {self.epoch}")
        if kind==2:
            self.add_map(end,F@self.phi)
            self.counts["read_only_peeks"]+=1
            return
        self.counts["batch" if kind==0 else "aperture"]+=1
        for i,name in enumerate(BLOCKS):
            if mask&(1<<i):
                self.block_count[name]+=1
                self.block_rows[name]+=dimensions[i]
            if rejected&(1<<i): self.rejected[name]+=1
        if len(H):
            R=V@V.T
            self.sensor.append(np.linalg.solve(np.linalg.cholesky((R+R.T)*.5),H@self.phi))
        self.S,self.P,white=noise_condition(F,L,H,V,self.S,self.P)
        self.P=(self.P+self.P.T)*.5
        if len(white): self.stochastic.append(white)
        self.joint.propagate(F,L,H,V)
        if end in self.aligned_rows:
            self.joint.map(*self.aligned_rows[end])
        self.phi=F@self.phi
        self.epoch=self.last=end
        self.add_map(end,self.phi)

    def summarize(self):
        sensor=factor_matrix(self.sensor)
        stochastic=factor_matrix(self.stochastic)
        fixed=factor_matrix(self.map)
        free,metadata=marginal_map(self.map,self.normals,self.groups)
        expected=sum(self.block_rows.values())
        if len(sensor)!=expected or len(stochastic)!=expected:
            raise ValueError("Measurement row count mismatch")
        return {"requested_window_s":[self.lo if math.isfinite(self.lo) else None,self.hi if math.isfinite(self.hi) else None],
                "first_materialized_boundary_s":self.first,"last_materialized_epoch_s":self.last,
                "transition_counts":dict(self.counts),"accepted_blocks":dict(self.block_count),
                "accepted_rows_by_block":dict(self.block_rows),"rejected_blocks":dict(self.rejected),
                "map_rows":len(fixed),"map_nuisance":metadata,
                "sensor_deterministic":spectrum(sensor),"sensor_process_noise_whitened":spectrum(stochastic),
                "map_fixed_only":spectrum(fixed),"map_marginalized_only":spectrum(free),
                "sensor_plus_fixed_map":spectrum(np.vstack((sensor,fixed))),
                "sensor_plus_marginalized_map":spectrum(np.vstack((sensor,free))),
                "process_noise_whitened_map_sensitivity":self.joint.summarize()}


def verify_noise_whitening():
    """Compare sequential conditional sensitivities with dense joint likelihood."""
    rng=np.random.default_rng(5412)
    F1=np.eye(N)+.02*rng.normal(size=(N,N))
    F2=np.eye(N)+.02*rng.normal(size=(N,N))
    L1=rng.normal(size=(N,6))*.1
    L2=rng.normal(size=(N,8))*.1
    H1=rng.normal(size=(3,N))
    H2=rng.normal(size=(4,N))
    V1=rng.normal(size=(3,6))*.3
    V2=rng.normal(size=(4,8))*.3
    D=np.eye(N)
    S,P,W1=noise_condition(F1,L1,H1,V1,D,np.zeros((N,N)))
    _,_,W2=noise_condition(F2,L2,H2,V2,S,P)
    dense_a=np.vstack((H1,H2@F1))
    dense_noise=np.block([[V1,np.zeros((3,8))],[H2@L1,V2]])
    W=np.linalg.solve(np.linalg.cholesky(dense_noise@dense_noise.T),dense_a)
    sequential=np.vstack((W1,W2))
    err=float(np.max(np.abs(W.T@W-sequential.T@sequential)))
    if not np.allclose(W.T@W,sequential.T@sequential,rtol=1e-9,atol=1e-9):
        raise ValueError("Correlated noise whitening does not match dense reference")
    return err


def case_analysis(root,case,nhc_record):
    directory=root/case["dataset"]/case["variant"]
    trace,archive=directory/"linearizations.bin",directory/"road_rows.jsonl.gz"
    if digest(trace)!=case["trace_sha256"] or digest(archive)!=case["rows_sha256"]:
        raise ValueError("Replay trace or association archive changed")
    with gzip.open(archive,"rt") as stream:
        rows=[json.loads(line) for line in stream]
    en,D=frame(case["graph_origin"],case["settings"])
    map_rows={}
    groups=residual.runs(rows,"moving")
    for g,group in enumerate(groups):
        for row in group:
            h,n=map_row(row,en,case["settings"]["rearFixedCar"])
            map_rows[row["epoch_s"]]=h,n,g
    nhc_path=directory/"nhc_states.jsonl.gz"
    if digest(nhc_path)!=nhc_record["nhc_states_sha256"]:
        raise ValueError("Accepted NHC state archive changed")
    with gzip.open(nhc_path,"rt") as stream:
        nhc_states=[json.loads(line) for line in stream]
    if len(nhc_states)!=nhc_record["epochs"]:
        raise ValueError("Accepted NHC state count changed")
    aligned,alignment=align_nhc(rows,nhc_states,en,case["settings"]["rearFixedCar"],
                                 {t:g for t,(_,_,g) in map_rows.items()})
    windows={"full":(-math.inf,math.inf)}
    if case["mask"]:
        windows["gnss_mask"]=tuple(case["mask"])
    elif case["dataset"].startswith("covered-parking"):
        windows.update({"natural_outage_1":(1122.5,1250.),"natural_outage_2":(1447.,1506.),
                        "trafalgar_outbound":(540.,650.),"trafalgar_return":(1030.,1070.)})
    if case["excluded_late_gnss_s"]:
        windows["unmodified_prefix"]=(-math.inf,case["excluded_late_gnss_s"][0])
    aperture_list=receiver_apertures(trace)
    receiver_inside={}
    for key,(lo,hi) in list(windows.items()):
        if key.startswith("natural_outage") or key=="gnss_mask":
            gap,accepted=strict_gap(lo,hi,aperture_list)
            receiver_inside[key]=accepted
            if accepted:
                windows[key+"_strict_gnss_free"]=gap
    accumulators={name:Window(lo,hi,D,map_rows,aligned) for name,(lo,hi) in windows.items()}
    for entry in read_trace(trace):
        for window in accumulators.values():
            window.consume(entry)
    if accumulators["full"].joint.map_count!=len(aligned):
        raise ValueError("Aligned map epochs were not consumed exactly once")
    unseen=set(map_rows)-accumulators["full"].map_seen
    if unseen:
        raise ValueError(f"Unmatched map epochs: {len(unseen)}, sample {sorted(unseen)[:5]}")
    return {"dataset":case["dataset"],"variant":case["variant"],"mask":case["mask"],
            "excluded_late_gnss_count":len(case["excluded_late_gnss_s"]),"baseline_bits_sha256":case["baseline_bits_sha256"],
            "receiver_apertures_overlapping_outage_windows_s":receiver_inside,
            "causal_nhc_alignment":alignment,
            "windows":{name:w.summarize() for name,w in accumulators.items()}}


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run",type=Path,required=True)
    parser.add_argument("--output",type=Path,required=True)
    args=parser.parse_args()
    manifest=args.run/"manifest.json"
    cases=json.loads(manifest.read_text())["cases"]
    nhc_manifest=args.run/"nhc-state-manifest.json"
    nhc_data=json.loads(nhc_manifest.read_text())
    if nhc_data["source_manifest_sha256"]!=digest(manifest):
        raise ValueError("NHC archive source manifest differs")
    by_case={(c["dataset"],c["variant"]):c for c in nhc_data["cases"]}
    result={"manifest_sha256":digest(manifest),"nhc_state_manifest_sha256":digest(nhc_manifest),"analysis_sha256":digest(Path(__file__)),
            "numpy_version":np.__version__,"relative_rank_tolerance":RANK_RTOL,
            "noise_whitening_reference_max_error":verify_noise_whitening(),"state_labels":LABELS,
            "cases":[]}
    for c in cases:
        print(c["dataset"],c["variant"],flush=True)
        record=case_analysis(args.run,c,by_case[c["dataset"],c["variant"]])
        result["cases"].append(record)
        args.output.parent.mkdir(parents=True,exist_ok=True)
        args.output.write_text(json.dumps(result,indent=2,allow_nan=False)+"\n")
        w=record["windows"]["gnss_mask" if c["mask"] else "full"]
        print({k:(w[k]["rank"],w[k]["singular_values"][-1]) for k in ("sensor_process_noise_whitened","sensor_deterministic","sensor_plus_fixed_map","sensor_plus_marginalized_map")},flush=True)


if __name__=="__main__":
    main()
