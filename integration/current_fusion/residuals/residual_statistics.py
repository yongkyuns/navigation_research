"""Conditional road residuals, reduced to physical cells and observed visits."""
from __future__ import annotations

from collections import Counter, defaultdict
import math
import numpy as np

CELL_M = 10.0
MAX_GAP_S = 0.5
REVERSE_TOLERANCE_M = 1.0
PROJECTION_JUMP_ALLOWANCE_M = 5.0
REVISIT_SEPARATION_S = 30.0
LAG_BOUNDS_M = (0.0, 10.0, 20.0, 40.0, 80.0, 160.0, 320.0, 640.0)


def distribution(values):
    """Descriptive values; no standard error or Gaussian noise estimate."""
    a = np.asarray(list(values), dtype=float)
    if a.ndim != 1 or not np.isfinite(a).all():
        raise ValueError("Residuals must be finite scalars")
    if not len(a):
        return {"count": 0}
    return {"count": int(len(a)), "mean_m": float(a.mean()),
            "median_m": float(np.median(a)), "mae_m": float(np.mean(abs(a))),
            "rmse_m": float(np.sqrt(np.mean(a*a))),
            "abs_p90_m": float(np.quantile(abs(a), .90)),
            "abs_p95_m": float(np.quantile(abs(a), .95)),
            "min_m": float(a.min()), "max_m": float(a.max())}


def cell_visits(rows, dataset):
    """Mean per physical cell/visit, with an arithmetic mean normal.

    Do not renormalize normals: mean(r)=mean(n) dot b must remain exact on curves.
    Rejecting a row ends a visit; no interpolation bridges gaps or exclusions.
    """
    visits, breaks, current = [], Counter(), []
    previous_time, traversal_count, furthest_progress = -math.inf, 0, -math.inf

    def finish():
        nonlocal traversal_count, furthest_progress
        if not current:
            return
        traversal_count += 1
        groups = defaultdict(list)
        for row in current:
            groups[math.floor(row["station_m"] / CELL_M)].append(row)
        first, last = current[0], current[-1]
        length = first["road_length_m"]
        tolerance = min(CELL_M, .1 * length)
        complete = (len(current) >= 2 and
                    ((first["direction"] == 1 and first["station_m"] <= tolerance
                      and last["station_m"] >= length - tolerance) or
                     (first["direction"] == -1 and first["station_m"] >= length - tolerance
                      and last["station_m"] <= tolerance)))
        for cell, points in sorted(groups.items()):
            mean = lambda key: float(np.mean([p[key] for p in points]))
            visits.append({"dataset": dataset, "road_id": str(first["road_id"]),
                           "direction": first["direction"],
                           "traversal_id": f"{dataset}:{traversal_count:05d}",
                           "traversal_complete": complete, "cell_id": cell,
                           "station_m": mean("station_m"),
                           "station_min_m": min(p["station_m"] for p in points),
                           "station_max_m": max(p["station_m"] for p in points),
                           "road_length_m": length, "residual_m": mean("residual_m"),
                           "normal_e": mean("normal_e"), "normal_n": mean("normal_n"),
                           "reference_e": mean("reference_e"), "reference_n": mean("reference_n"),
                           "t_start_s": min(p["t_s"] for p in points),
                           "t_end_s": max(p["t_s"] for p in points),
                           "sample_count": len(points)})
        current.clear()
        furthest_progress = -math.inf

    for row in rows:
        time = row["t_s"]
        if not math.isfinite(time) or time <= previous_time:
            raise ValueError("Reference rows must be finite and strictly ordered")
        previous_time = time
        if not row["eligible"]:
            finish()
            breaks["association_" + row["reason"]] += 1
            continue
        required = ("station_m", "road_length_m", "residual_m", "normal_e", "normal_n",
                    "reference_e", "reference_n", "speed_mps")
        if (any(not math.isfinite(row[k]) for k in required) or row["direction"] not in (-1, 1)
                or row["road_length_m"] <= 0
                or not 0 <= row["station_m"] <= row["road_length_m"] + 1e-6):
            raise ValueError("Eligible association has invalid geometry")
        reason = None
        if current:
            previous = current[-1]
            dt, ds = time - previous["t_s"], row["station_m"] - previous["station_m"]
            if row["road_id"] != previous["road_id"]:
                reason = "road_change"
            elif row["direction"] != previous["direction"]:
                reason = "direction_change"
            elif dt > MAX_GAP_S:
                reason = "reference_gap"
            elif row["direction"] * row["station_m"] < furthest_progress - REVERSE_TOLERANCE_M:
                reason = "station_reversal"
            elif abs(ds) > max(row["speed_mps"], previous["speed_mps"]) * dt + PROJECTION_JUMP_ALLOWANCE_M:
                reason = "station_jump"
        if reason:
            finish()
            breaks[reason] += 1
        current.append(row)
        furthest_progress = max(furthest_progress, row["direction"] * row["station_m"])
    finish()
    return visits, dict(sorted(breaks.items()))


def summarize_cells(cells):
    by_cell, by_road = defaultdict(list), defaultdict(list)
    for row in cells:
        by_cell[(row["road_id"], row["cell_id"])].append(row["residual_m"])
        by_road[row["road_id"]].append(row)
    roads = []
    for road, values in sorted(by_road.items()):
        roads.append({"road_id": road, "cell_visits": len(values),
                      "physical_cells": len({v["cell_id"] for v in values}),
                      "traversals": len({v["traversal_id"] for v in values}),
                      "datasets": sorted({v["dataset"] for v in values}),
                      "by_direction": {str(d): distribution(v["residual_m"] for v in values
                                                             if v["direction"] == d)
                                       for d in (-1, 1)},
                      "residual": distribution(v["residual_m"] for v in values)})
    # Weight visits before taking magnitudes/squares: signed averaging first
    # would erase opposing lane/reference residuals in the same physical cell.
    values = np.asarray([value for group in by_cell.values() for value in group])
    weights = np.asarray([1.0 / len(group) for group in by_cell.values() for _ in group])
    equal_cell = {"count": len(values), "physical_cells": len(by_cell)}
    if len(values):
        def quantile(a, q):
            order = np.argsort(a, kind="stable")
            index = np.searchsorted(np.cumsum(weights[order]), q*weights.sum(), side="left")
            return float(a[order[min(index, len(order)-1)]])
        equal_cell.update(mean_m=float(np.average(values, weights=weights)),
                          median_m=quantile(values, .5),
                          mae_m=float(np.average(abs(values), weights=weights)),
                          rmse_m=float(np.sqrt(np.average(values*values, weights=weights))),
                          abs_p90_m=quantile(abs(values), .9), abs_p95_m=quantile(abs(values), .95),
                          min_m=float(values.min()), max_m=float(values.max()))
    return {"cell_visit_weighted": distribution(v["residual_m"] for v in cells),
            "equal_physical_cell_weighted": equal_cell,
            "signed_cell_mean_distribution": distribution(np.mean(v) for v in by_cell.values()),
            "physical_cells": len(by_cell), "traversals": len({v["traversal_id"] for v in cells}),
            "complete_traversals": len({v["traversal_id"] for v in cells if v["traversal_complete"]}),
            "roads": roads}


def spatial_structure(cells):
    """Within-visit semivariograms and descriptively centered correlations.

    Each contributing traversal receives equal weight in a distance bin. Its
    mean used for correlation never feeds fitting or holdout scoring. These
    descriptive moments do not establish a stationary covariance model.
    """
    traversals = defaultdict(list)
    for row in cells:
        traversals[(row["dataset"], row["traversal_id"], row["road_id"])].append(row)
    buckets = [[] for _ in LAG_BOUNDS_M[:-1]]
    for key, rows in traversals.items():
        if len(rows) < 3:
            continue
        rows = sorted(rows, key=lambda r: r["station_m"])
        station = np.asarray([r["station_m"] for r in rows])
        residual = np.asarray([r["residual_m"] for r in rows])
        centered = residual - residual.mean()
        left, right = np.triu_indices(len(rows), 1)
        lag = station[right] - station[left]
        for i, (lower, upper) in enumerate(zip(LAG_BOUNDS_M, LAG_BOUNDS_M[1:])):
            selected = (lag > lower) & (lag <= upper)
            if not selected.any():
                continue
            a, b = left[selected], right[selected]
            x, y = centered[a], centered[b]
            buckets[i].append({"key": key, "count": int(len(a)),
                               "distance": float(lag[selected].mean()),
                               "gamma": float(np.mean((residual[a]-residual[b])**2) / 2),
                               "moments": [float(z) for z in
                                           (x.mean(), y.mean(), (x*x).mean(), (y*y).mean(), (x*y).mean())]})
    result = []
    for (lower, upper), values in zip(zip(LAG_BOUNDS_M, LAG_BOUNDS_M[1:]), buckets):
        entry = {"lower_exclusive_m": lower, "upper_inclusive_m": upper,
                 "pairs": sum(v["count"] for v in values), "traversals": len(values),
                 "roads": len({v["key"][2] for v in values})}
        if values:
            ex, ey, ex2, ey2, exy = np.mean([v["moments"] for v in values], axis=0)
            denominator = max(0., ex2-ex*ex) * max(0., ey2-ey*ey)
            entry.update(mean_distance_m=float(np.mean([v["distance"] for v in values])),
                         equal_traversal_semivariance_m2=float(np.mean([v["gamma"] for v in values])),
                         pair_weighted_semivariance_m2=float(np.average([v["gamma"] for v in values],
                                                                 weights=[v["count"] for v in values])),
                         centered_correlation=float(np.clip((exy-ex*ey)/math.sqrt(denominator), -1., 1.))
                         if denominator > 1e-20 else None)
        result.append(entry)
    return {"bins": result, "minimum_cells_per_traversal": 3,
            "centering": "within each observed traversal; descriptive only",
            "inference": "conditional spatial structure; no stationary noise or independence qualification"}


def revisit_differences(cells):
    """Observed same-cell visits >=30 s apart, separate from complete-pass prediction."""
    groups = defaultdict(list)
    for row in cells:
        groups[(row["dataset"], row["road_id"], row["cell_id"])].append(row)
    pairs = []
    for key, values in sorted(groups.items()):
        values.sort(key=lambda r: (r["t_start_s"], r["traversal_id"]))
        first = values[0]
        for later in values[1:]:
            separation = later["t_start_s"] - first["t_end_s"]
            if separation < REVISIT_SEPARATION_S:
                continue
            pairs.append({"dataset": key[0], "road_id": key[1], "cell_id": key[2],
                          "first_traversal": first["traversal_id"],
                          "later_traversal": later["traversal_id"],
                          "same_direction": first["direction"] == later["direction"],
                          "separation_s": separation,
                          "station_difference_m": later["station_m"] - first["station_m"],
                          "first_residual_m": first["residual_m"],
                          "later_residual_m": later["residual_m"],
                          "difference_m": later["residual_m"] - first["residual_m"]})
    by_direction = {}
    for name, same in (("same_direction", True), ("opposite_direction", False)):
        chosen = [p for p in pairs if p["same_direction"] == same]
        by_direction[name] = {"pairs": len(chosen),
                              "physical_cells": len({(p["road_id"], p["cell_id"]) for p in chosen}),
                              "differences": distribution(p["difference_m"] for p in chosen),
                              "station_differences": distribution(p["station_difference_m"] for p in chosen)}
    return {"minimum_separation_s": REVISIT_SEPARATION_S,
            "interpretation": "observed revisits; lane, reference and station changes remain confounded",
            "by_direction": by_direction, "pairs": pairs}
