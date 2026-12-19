"""Descriptive road residual, time-lag, transition and revisit statistics."""
from __future__ import annotations

import argparse
from bisect import bisect_left
from collections import Counter, defaultdict
import gzip
import hashlib
import json
import math
from pathlib import Path
import statistics as st

HERE = Path(__file__).resolve().parent
GRAPH = HERE.parents[3] / "maps/road-graph.json"
LAGS = (0.1, 0.2, 0.5, 1., 2., 5., 10., 20., 30.)
TOLERANCE_S = .06


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def quantile(values, q):
    x = sorted(values)
    i = (len(x)-1)*q
    lo, hi = math.floor(i), math.ceil(i)
    return x[lo] + (i-lo)*(x[hi]-x[lo])


def distribution(values):
    if not values:
        return {"count": 0}
    average = st.mean(values)
    std = st.pstdev(values)
    absolute = [abs(x) for x in values]
    return {"count": len(values), "mean": average, "std": std, "rms": math.sqrt(st.mean(x*x for x in values)),
            "p05": quantile(values,.05), "median": quantile(values,.5), "p95": quantile(values,.95),
            "abs_p95": quantile(absolute,.95), "abs_p99": quantile(absolute,.99), "abs_max": max(absolute),
            "abs_gt_1_fraction": sum(x > 1. for x in absolute)/len(values),
            "abs_gt_3_fraction": sum(x > 3. for x in absolute)/len(values),
            "excess_kurtosis": st.mean(((x-average)/std)**4 for x in values)-3 if std else None}


def eligible(row, population):
    if not row["admitted"]:
        return False
    if population == "all":
        return True
    if row["speed_mps"] < 2.:
        return False
    if population == "moving_recent_gnss":
        return row["gnss_age_s"] is not None and row["gnss_age_s"] <= 2.
    if population == "moving_stale_gnss":
        return row["gnss_age_s"] is not None and row["gnss_age_s"] > 2.
    return population == "moving"


def directed_way(row):
    return row["way_id"], row["direction"]


def adjacent(a, b):
    return 0. < b["epoch_s"]-a["epoch_s"] <= .25


def continuous(a, b, same_leg):
    dt = b["epoch_s"] - a["epoch_s"]
    return (adjacent(a, b) and directed_way(a) == directed_way(b)
            and (not same_leg or a["segment_en_m"] == b["segment_en_m"])
            and math.dist(a["projection_en_m"], b["projection_en_m"]) <= max(a["speed_mps"], b["speed_mps"])*dt+5.)


def runs(rows, population, same_leg=False):
    result = []
    run = []
    for row in rows:
        if not eligible(row, population):
            if run:
                result.append(run)
            run = []
            continue
        if run and not continuous(run[-1], row, same_leg):
            result.append(run)
            run = []
        run.append(row)
    if run:
        result.append(run)
    return result


def pearson(x, y):
    if len(x) < 2:
        return None
    mx, my = st.mean(x), st.mean(y)
    dx, dy = [v-mx for v in x], [v-my for v in y]
    denom = math.sqrt(sum(v*v for v in dx)*sum(v*v for v in dy))
    return sum(a*b for a,b in zip(dx,dy))/denom if denom else None


def correlation(groups):
    prepared = [([r["epoch_s"] for r in g], [r["residual_m"] for r in g]) for g in groups if len(g)>1]
    result = []
    for lag in LAGS:
        x, y, centered_x, centered_y, elapsed = [], [], [], [], []
        run_count = 0
        for times, values in prepared:
            if times[-1]-times[0] < lag-TOLERANCE_S:
                continue
            average = st.mean(values)
            count = 0
            for i, first in enumerate(times[:-1]):
                desired = first+lag
                j = bisect_left(times, desired, i+1)
                choices = [k for k in (j-1,j) if i < k < len(times)]
                if not choices:
                    continue
                k = min(choices, key=lambda k: abs(times[k]-desired))
                if abs(times[k]-desired) > TOLERANCE_S:
                    continue
                x.append(values[i])
                y.append(values[k])
                centered_x.append(values[i]-average)
                centered_y.append(values[k]-average)
                elapsed.append(times[k]-first)
                count += 1
            run_count += count > 0
        difference = [b-a for a,b in zip(x,y)]
        result.append({"lag_s": lag, "pairs": len(x), "runs": run_count,
                       "actual_mean_lag_s": st.mean(elapsed) if elapsed else None,
                       "raw_pearson": pearson(x,y), "run_centered_pearson": pearson(centered_x,centered_y),
                       "semivariance_m2": .5*st.mean(d*d for d in difference) if difference else None,
                       "increment_abs_p95_m": quantile([abs(d) for d in difference],.95) if difference else None})
    return result


def lateral_at(row, position):
    a = row["segment_en_m"][0]
    t = row["tangent_en"]
    return -(position[0]-a[0])*t[1]+(position[1]-a[1])*t[0]


def transition_events(rows, edges):
    events = []
    for prior, row in zip(rows, rows[1:]):
        if not (prior["admitted"] and row["admitted"] and adjacent(prior,row)):
            continue
        same_edge = prior["raw_edge_id"] == row["raw_edge_id"]
        if same_edge and prior["segment_en_m"] == row["segment_en_m"]:
            kind = "same_leg"
        elif directed_way(prior) == directed_way(row):
            kind = "same_way_new_leg"
        elif prior["way_id"] == row["way_id"]:
            kind = "same_way_reversal"
        elif row["raw_edge_id"] in edges[prior["raw_edge_id"]]["successors"]:
            kind = "connected_way_switch"
        else:
            kind = "other_way_switch"
        pos = row["position_en_m"]
        motion = lateral_at(prior,pos)-prior["residual_m"]
        geometry = row["residual_m"]-lateral_at(prior,pos)
        delta = row["residual_m"]-prior["residual_m"]
        if not math.isclose(motion+geometry, delta, abs_tol=1e-9):
            raise ValueError("Residual difference decomposition failed")
        angle = math.degrees(math.acos(max(-1.,min(1.,sum(a*b for a,b in zip(row["tangent_en"],prior["tangent_en"]))))))
        events.append({"epoch_s": row["epoch_s"], "kind": kind, "moving": min(row["speed_mps"],prior["speed_mps"]) >= 2.,
                       "delta_m": delta, "geometry_m": geometry, "motion_m": motion,
                       "angle_deg": angle, "prior_edge": prior["raw_edge_id"], "edge": row["raw_edge_id"],
                       "projection_jump_m": math.dist(row["projection_en_m"],prior["projection_en_m"])})
    return events


def transition_summary(events):
    grouped = defaultdict(list)
    for e in events:
        grouped[e["kind"]].append(e)
    return {kind: {"delta_m": distribution([e["delta_m"] for e in group]),
                   "geometry_m": distribution([e["geometry_m"] for e in group]),
                   "motion_m": distribution([e["motion_m"] for e in group]),
                   "angle_deg": distribution([e["angle_deg"] for e in group])}
            for kind, group in grouped.items()}


def cohort(rows):
    raw = [r for r in rows if r["raw_edge_id"] is not None]
    admitted = [r for r in rows if r["admitted"]]
    moving = [r for r in rows if eligible(r,"moving")]
    return {"epochs": len(rows), "raw_selected": len(raw), "admitted": len(admitted),
            "abstained_empty": len(rows)-len(raw), "geometry_rejected": len(raw)-len(admitted),
            "admission_fraction": len(admitted)/len(rows) if rows else None,
            "nearest_distance_m": distribution([r["nearest_road_m"] for r in rows]),
            "raw_selected_distance_m": distribution([r["selected_distance_m"] for r in raw]),
            "admitted_signed_residual_m": distribution([r["residual_m"] for r in admitted]),
            "moving_signed_residual_m": distribution([r["residual_m"] for r in moving]),
            "stopped_signed_residual_m": distribution([r["residual_m"] for r in admitted if r["speed_mps"] < 2.]),
            "admitted_excess_nearest_m": distribution([r["selected_distance_m"]-r["nearest_road_m"] for r in admitted])}


def rejected_geometry(rows, map_sigma):
    counts = Counter()
    for row in rows:
        if row["raw_edge_id"] is None or row["admitted"]:
            continue
        counts["rejected_picks"] += 1
        if not row["finite_support"]:
            counts["finite_support_failed"] += 1
        if row["heading_difference_rad"] is not None and row["heading_difference_rad"] > math.pi/3:
            counts["heading_failed"] += 1
        sigma = math.hypot(map_sigma,row["nav_lateral_sigma_m"])
        if row["selected_distance_m"] > row["half_width_m"]+3*sigma:
            counts["lateral_gate_failed"] += 1
    return dict(counts)


def revisit_cells(groups):
    visits = defaultdict(list)
    for run in groups:
        cells = defaultdict(list)
        for r in run:
            a,b = r["segment_en_m"]
            if r["direction"] < 0:
                a,b = b,a
            station = math.dist(a,r["projection_en_m"])
            key = (r["way_id"], tuple(a), tuple(b), math.floor(station/10.))
            cells[key].append(r)
        for key, items in cells.items():
            visits[key].append((items[0]["epoch_s"],items[-1]["epoch_s"],items[0]["direction"],
                                st.mean(r["residual_m"]*r["direction"] for r in items)))
    pairs = defaultdict(list)
    for group in visits.values():
        for later in group[1:]:
            first = group[0]
            if later[0]-first[1] >= 30.:
                relation = "same_direction" if later[2] == first[2] else "opposite_direction"
                pairs[relation].append((first[3],later[3]))
    return {key: {"cells_with_visits": len(visits), "pairs": len(pairs[key]),
                  "canonical_difference_m": distribution([b-a for a,b in pairs[key]]),
                  "pearson": pearson([a for a,b in pairs[key]],[b for a,b in pairs[key]])}
            for key in ("same_direction","opposite_direction")}


def stale_windows(rows):
    windows = []
    group = []
    for row in rows:
        if row["gnss_age_s"] is not None and row["gnss_age_s"] > 2. and (not group or adjacent(group[-1], row)):
            group.append(row)
        else:
            if group and group[-1]["epoch_s"]-group[0]["epoch_s"] >=5.:
                windows.append({"start_s":group[0]["epoch_s"], "end_s":group[-1]["epoch_s"], **cohort(group)})
            group = []
            if row["gnss_age_s"] is not None and row["gnss_age_s"] > 2.:
                group.append(row)
    if group and group[-1]["epoch_s"]-group[0]["epoch_s"] >=5.:
        windows.append({"start_s":group[0]["epoch_s"], "end_s":group[-1]["epoch_s"], **cohort(group)})
    return windows


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run",type=Path,required=True)
    args = parser.parse_args()
    directory = args.run.resolve()
    manifest = json.loads((directory/"manifest.json").read_text())
    if digest(GRAPH) != manifest["graph_sha256"]:
        raise ValueError("Frozen graph changed")
    graph = json.loads(GRAPH.read_text())
    edges = {e["id"]: e for e in graph["edges"]}
    summary = {"manifest_sha256":digest(directory/"manifest.json"), "analysis_sha256":digest(Path(__file__)),
               "lag_tolerance_s":TOLERANCE_S, "cases":[]}
    pooled_groups = defaultdict(list)
    pooled_events = []
    for case in manifest["cases"]:
        name = case["dataset"]
        if not case["complete"]:
            raise ValueError(f"Missing completed recording: {name}")
        archive = directory/f"{name}.jsonl.gz"
        if digest(archive) != case["rows_sha256"]:
            raise ValueError("Residual rows hash differs")
        with gzip.open(archive,"rt") as stream:
            rows = [json.loads(line) for line in stream]
        assert len(rows)==case["association_epochs"]
        assert all(a["epoch_s"]<b["epoch_s"] for a,b in zip(rows,rows[1:]))
        assert all(r["selected_distance_m"]+1e-6>=r["nearest_road_m"] for r in rows if r["raw_edge_id"])
        record = {"dataset":name,"excluded_late_gnss_s":case["excluded_late_gnss_s"],
                  "first_s":rows[0]["epoch_s"],"last_s":rows[-1]["epoch_s"],
                  "sampling_dt_s":distribution([b["epoch_s"]-a["epoch_s"] for a,b in zip(rows,rows[1:])]),
                  "full":cohort(rows),"rejected_geometry":rejected_geometry(rows, graph["map_horizontal_sigma_m"]),"recent_gnss":cohort([r for r in rows if r["gnss_age_s"] is not None and r["gnss_age_s"]<=2.]),
                  "stale_gnss":cohort([r for r in rows if r["gnss_age_s"] is not None and r["gnss_age_s"]>2.]),
                  "stale_windows":stale_windows(rows),
                  "correlation":{}}
        for population,same_leg in (("all",False),("moving",False),("moving",True),("moving_recent_gnss",False),("moving_stale_gnss",False)):
            key = "moving_same_leg" if same_leg else population
            groups = runs(rows,population,same_leg)
            durations = [g[-1]["epoch_s"]-g[0]["epoch_s"] for g in groups]
            record["correlation"][key] = {"runs":len(groups),"duration_s":distribution(durations),"lags":correlation(groups)}
            if population=="moving" and not same_leg:
                record["revisits"] = revisit_cells(groups)
            if not case["excluded_late_gnss_s"]:
                pooled_groups[key].extend(groups)
        if case["excluded_late_gnss_s"]:
            cutoff = case["prefix_verification"]["last_publication_s"]
            prefix = [r for r in rows if r["published_s"]<=cutoff]
            tail = [r for r in rows if r["published_s"]>cutoff]
            record["unmodified_prefix"] = {"last_publication_s":cutoff, "metrics":cohort(prefix),
                                             "moving_lags":correlation(runs(prefix,"moving"))}
            record["late_packet_exclusion_tail"] = cohort(tail)
        events = transition_events(rows,edges)
        moving_events = [e for e in events if e["moving"]]
        record["transition_moving"] = transition_summary(moving_events)
        record["transition_all"] = transition_summary(events)
        record["largest_geometry_changes"] = sorted((e for e in moving_events if e["kind"]!="same_leg"),
                                                      key=lambda r:abs(r["geometry_m"]),reverse=True)[:10]
        if not case["excluded_late_gnss_s"]:
            pooled_events.extend(moving_events)
        if name.startswith("covered-parking"):
            record["selected_windows"] = {f"{lo}-{hi}":cohort([r for r in rows if lo<=r["epoch_s"]<hi])
                                          for lo,hi in ((540,650),(1030,1070),(1122.5,1250),(1447,1506))}
            record["trafalgar"] = {f"{lo}-{hi}":cohort([r for r in rows if lo<=r["epoch_s"]<hi and r.get("road_name")=="Trafalgar Road"])
                                   for lo,hi in ((540,650),(1030,1070))}
        summary["cases"].append(record)
        print(name, record["full"]["admitted"], "/",len(rows),flush=True)
    summary["pooled_unmodified"] = {"correlation":{key:{"runs":len(groups),"lags":correlation(groups)} for key,groups in pooled_groups.items()},
                                     "transition_moving":transition_summary(pooled_events)}
    (directory/"summary.json").write_text(json.dumps(summary,indent=2,allow_nan=False)+"\n")


if __name__ == "__main__":
    main()
