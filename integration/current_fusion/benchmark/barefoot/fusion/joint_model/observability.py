"""Verify local observability algebra and measure excitation from retained road normals."""
from __future__ import annotations

import argparse
from collections import Counter
import gzip
import hashlib
import importlib.util
import json
import math
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
RESIDUALS = HERE.parent / "map_residuals"
EVIDENCE = RESIDUALS / "evidence"
spec = importlib.util.spec_from_file_location("residual_analysis", RESIDUALS / "analyze.py")
residual_analysis = importlib.util.module_from_spec(spec)
spec.loader.exec_module(residual_analysis)
RANK_TOLERANCE = 1e-10


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def spectrum(matrix):
    """Normalize by sqrt(row count); state columns have equal physical units."""
    rows, columns = matrix.shape
    if not rows:
        return {"rows": 0, "columns": columns, "rank": None, "singular_values": None}
    singular = np.linalg.svd(matrix / np.sqrt(rows), compute_uv=False)
    singular = np.pad(singular, (0, columns-len(singular)))
    rank = int(np.count_nonzero(singular > RANK_TOLERANCE))
    return {"rows": rows, "columns": columns, "rank": rank,
            "singular_values": singular.tolist()}


def normals(rows):
    t = np.asarray([r["tangent_en"] for r in rows], dtype=float).reshape((-1, 2))
    if not np.allclose(np.linalg.norm(t,axis=1),1.,atol=1e-10,rtol=0.):
        raise ValueError("Non-unit road tangents")
    return np.column_stack((-t[:,1],t[:,0]))


def static_matrix(n):
    return np.column_stack((n,-n,-np.ones(len(n))))


def centered_normals(groups):
    """Schur complement eliminating one unconstrained scalar offset per group."""
    return np.vstack([n-n.mean(axis=0) for n in groups]) if groups else np.empty((0,2))


def geometry(groups, straight_groups, opportunity_count):
    n_groups = [normals(run) for run in groups]
    n = np.vstack(n_groups) if n_groups else np.empty((0,2))
    counts, samples = Counter(), Counter()
    rank3_smallest = []
    for group in n_groups:
        b = spectrum(np.column_stack((group,-np.ones(len(group)))))
        rank = str(b["rank"])
        counts[rank] += 1
        samples[rank] += len(group)
        if b["rank"] == 3:
            rank3_smallest.append(b["singular_values"][-1])
    return {
        "association_epochs": opportunity_count, "moving_admitted_epochs": len(n),
        "continuous_way_runs": len(groups), "same_line_runs": len(straight_groups),
        "fixed_map_fixed_lane": spectrum(n),
        "fixed_map_one_constant_unknown_lane": spectrum(np.column_stack((n,-np.ones(len(n))))),
        "shared_unknown_translation_one_constant_lane": spectrum(static_matrix(n)),
        "relative_translation_unknown_lane_per_way_run": spectrum(centered_normals(n_groups)),
        "relative_translation_unknown_lane_per_line_run": spectrum(centered_normals([normals(r) for r in straight_groups])),
        "way_runs_constant_lane_rank_counts": dict(counts),
        "moving_epochs_by_way_run_rank": dict(samples),
        "rank3_way_run_smallest_singular_value": {
            "count": len(rank3_smallest),
            "median": float(np.median(rank3_smallest)) if rank3_smallest else None,
            "min": min(rank3_smallest) if rank3_smallest else None,
            "max": max(rank3_smallest) if rank3_smallest else None,
        },
    }


def cohort(rows,population="moving"):
    return geometry(residual_analysis.runs(rows,population),
                    residual_analysis.runs(rows,population,same_leg=True),len(rows))


def kinematic_matrix(n,t,lane_rate=False):
    columns = (n,t[:,None]*n,.5*t[:,None]**2*n,-n,-np.ones(len(n)))
    if lane_rate:
        columns += (-t,)
    return np.column_stack(columns)


def analytic_checks():
    """Known null spaces, GNSS anchor and coordinate-change invariance."""
    straight = np.tile([0.,1.],(12,1))
    two = np.repeat([[0.,1.],[1.,0.]],6,axis=0)
    three = np.repeat([[0.,1.],[1.,0.],[2**-.5,2**-.5]],4,axis=0)
    t = np.linspace(0.,1.,12)
    known_gnss = np.column_stack((np.eye(2),np.zeros((2,3))))
    result = {}
    for label,n,expected in (("straight",straight,(1,1,3)),
                             ("two_directions",two,(2,2,6)),
                             ("three_directions",three,(2,3,7))):
        static = static_matrix(n)
        gauge = np.vstack((np.eye(2),np.eye(2),np.zeros((1,2))))
        assert np.max(np.abs(static@gauge))<1e-14
        known_lane = spectrum(n)
        unknown_lane = spectrum(np.column_stack((n,-np.ones(len(n)))))
        shared = spectrum(static)
        anchored = spectrum(np.vstack((static,known_gnss)))
        dynamic = spectrum(kinematic_matrix(n,t))
        drifting_lane = spectrum(kinematic_matrix(n,t,True))
        assert (known_lane["rank"],unknown_lane["rank"],dynamic["rank"])==expected
        assert shared["rank"]==unknown_lane["rank"] and anchored["rank"]==shared["rank"]+2
        result[label]={"fixed_map_fixed_lane":known_lane,"fixed_map_unknown_lane":unknown_lane,
                       "uncertain_map_unknown_lane":shared,"with_absolute_position_anchor":anchored,
                       "constant_acceleration_error_shared_map_constant_lane":dynamic,
                       "constant_acceleration_error_shared_map_linear_lane":drifting_lane}
    separately_free = spectrum(centered_normals([three[:4],three[4:8],three[8:]]))
    assert separately_free["rank"]==0
    result["three_straight_roads_independent_offsets"] = separately_free

    # Information from repeated measurements with a common uncertain offset.
    # Variances are synthetic and do not calibrate the real map.
    offset_variance,local_variance = 4.,1.
    repeated = []
    for count in (1,10,100):
        ones = np.ones(count)
        covariance = local_variance*np.eye(count)+offset_variance*np.outer(ones,ones)
        actual = float(ones@np.linalg.solve(covariance,ones))
        expected = count/(local_variance+count*offset_variance)
        assert math.isclose(actual,expected,rel_tol=1e-12)
        repeated.append({"epochs":count,"information":actual,"limit":1./offset_variance})
    result["shared_offset_information_saturation"]=repeated

    # Re-express the identical physical point in two crossing local charts.
    # The covariance includes both point coordinates and shared map coefficients.
    A = np.eye(2)
    C = np.array([[0.,-1.],[1.,0.]])
    B_i = np.eye(2)
    B_j = np.array([[.5,.0],[.0,.8]])
    J_i = np.column_stack((A,B_i))
    J_j = np.column_stack((C,B_j))
    T = np.eye(4)
    T[:2,:2] = C.T@A
    T[:2,2:] = C.T@(B_i-B_j)
    assert np.allclose(J_j@T,J_i,atol=1e-14)
    L = np.array([[1.,0.,0.,0.],[.2,2.,0.,0.],[.1,.3,1.5,0.],[.4,-.2,.1,1.]])
    P = L@L.T
    before,after = J_i@P@J_i.T,J_j@T@P@T.T@J_j.T
    assert np.allclose(before,after,atol=1e-12)
    result["chart_change_physical_covariance_max_abs_difference"] = float(np.max(np.abs(before-after)))

    # Verify the scalar interior-projection linearization with a curved,
    # station-dependent map displacement (including variation of its normal).
    def curve(s,beta):
        B = np.diag([1.+.01*s,1.-.02*s])
        c = np.array([20.*math.sin(s/20.),20.*(1.-math.cos(s/20.))])+B@beta
        v = np.array([math.cos(s/20.),math.sin(s/20.)])+np.diag([.01,-.02])@beta
        n = np.array([-v[1],v[0]])/np.linalg.norm(v)
        return c,n,B
    s,l,beta = 6.,2.,np.array([.7,-.4])
    c,n,B = curve(s,beta)
    p = c+l*n
    def residual(z):
        c,n,_ = curve(z[5],z[2:4])
        return n@(z[:2]-c)-z[4]
    z = np.r_[p,beta,l,s]
    expected = np.r_[n,-n@B,-1.,0.]
    differences = np.eye(6)*1e-5
    computed = np.array([(residual(z+d)-residual(z-d))/(2e-5) for d in differences])
    assert np.allclose(expected,computed,atol=1e-8)
    result["interior_map_jacobian_max_abs_difference"] = float(np.max(np.abs(expected-computed)))
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output",type=Path,required=True)
    args = parser.parse_args()
    manifest_path = EVIDENCE/"manifest.json"
    manifest = json.loads(manifest_path.read_text())
    result = {"source_manifest_sha256":digest(manifest_path),
              "residual_analysis_sha256":digest(RESIDUALS/"analyze.py"),
              "analysis_sha256":digest(Path(__file__)),
              "numpy_version":np.__version__,"rank_tolerance_normalized_singular_value":RANK_TOLERANCE,
              "analytic_checks":analytic_checks(),"recordings":[]}
    pooled,pooled_lines,pool_count = [],[],0
    for case in manifest["cases"]:
        archive = EVIDENCE/f"{case['dataset']}.jsonl.gz"
        if digest(archive)!=case["rows_sha256"] or not case["complete"]:
            raise ValueError(f"Invalid source evidence: {archive}")
        with gzip.open(archive,"rt") as stream:
            rows=[json.loads(line) for line in stream]
        if len(rows)!=case["association_epochs"]:
            raise ValueError("Association count changed")
        record={"dataset":case["dataset"],"late_gnss_exclusions":len(case["excluded_late_gnss_s"]),
                "full":cohort(rows)}
        if case["excluded_late_gnss_s"]:
            cutoff=case["prefix_verification"]["last_publication_s"]
            record["unmodified_prefix"]=cohort([r for r in rows if r["published_s"]<=cutoff])
        else:
            pooled.extend(residual_analysis.runs(rows,"moving"))
            pooled_lines.extend(residual_analysis.runs(rows,"moving",True))
            pool_count+=len(rows)
        if case["dataset"].startswith("covered-parking"):
            record["natural_receiver_stale"]=cohort(rows,"moving_stale_gnss")
            record["natural_receiver_stale"]["association_epochs"] = sum(r["gnss_age_s"] is not None and r["gnss_age_s"]>2. for r in rows)
            # These are geometry on the actual unmasked baseline, not masked outage replays.
            record["outdoor_mask_time_windows_unmasked_baseline"]={
                f"{lo}-{hi}":cohort([r for r in rows if lo<=r["epoch_s"]<hi])
                for lo,hi in ((160,175),(180,210),(180,240),(700,820),(540,650),(1030,1070))
            }
        result["recordings"].append(record)
    result["pooled_four_unmodified"]=geometry(pooled,pooled_lines,pool_count)
    args.output.parent.mkdir(parents=True,exist_ok=True)
    args.output.write_text(json.dumps(result,indent=2,allow_nan=False)+"\n")
    print("Verified analytic ranks, translation gauges, chart invariance and map Jacobian on synthetic fixtures.")
    print("Measured normal excitation on five pinned recordings and the unmasked outdoor time windows.")


if __name__ == "__main__":
    main()
