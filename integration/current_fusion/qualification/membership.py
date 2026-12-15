"""Summarize retained PR22 geometry for review; never assign membership truth."""
from collections import Counter
import math


DISTANCE_LIMITS_M = (6, 20, 50, 100)
DISTANCE_BANDS = ("[0,6]", "(6,20]", "(20,50]", "(50,100]")
REVIEW_REASONS = ("eligible_nearest_distance_disagreement", "nearest_heading_mismatch",
                  "nearest_distance_over_20m", "secondary_distance_over_50m")


def _region_counts():
    return {"rows": 0, "nearest_missing_censored": 0, "nearest_heading_unavailable": 0,
            "nearest_distance_bands_m": dict.fromkeys(DISTANCE_BANDS, 0),
            "nearest_distance_at_most_m": {str(x): 0 for x in DISTANCE_LIMITS_M},
            "broad_eligible": 0, "secondary_eligible": 0,
            "diagnostic_rows": dict.fromkeys(REVIEW_REASONS, 0),
            "secondary_distance_over_50m_way_counts": Counter(), "primary_reasons": Counter()}


def membership_diagnostics(dataset, rows, graph, windows):
    """Use every retained row; windows are [lo,hi), run bounds observed/inclusive.

    Each diagnostic has separate intervals, so intervals may overlap. A run
    ends at a false predicate or a source time gap over 0.5 s. Distances are
    reference/map agreement, not evidence of actual on-road/off-map membership.
    All limits reproduce the PR22 sensitivity/association declarations.
    """
    way_ids = {edge["source_way_id"] for edge in graph["edges"]}
    previous_end = -math.inf
    for lo, hi in windows:
        if not (math.isfinite(lo) and math.isfinite(hi) and previous_end <= lo < hi):
            raise ValueError("Require ordered, finite, non-overlapping [lo,hi) windows")
        previous_end = hi
    regions = {"all": _region_counts()}
    if windows:
        regions.update(outside_windows=_region_counts())
        regions.update({f"window_{k+1}": _region_counts() for k in range(len(windows))})
    intervals, active = [], dict.fromkeys(REVIEW_REASONS)
    previous_time = -math.inf
    gap_count = 0

    def finish(reason):
        interval = active[reason]
        if interval is not None:
            interval["interval_id"] = (f"{dataset}/{reason}/"
                                       f"{interval['first_row']}:{interval['last_row']}")
            intervals.append(interval)
            active[reason] = None

    for index, row in enumerate(rows):
        time = row["t_s"]
        if not math.isfinite(time) or time <= previous_time:
            raise ValueError("Require finite strictly increasing reference timestamps")
        gap = previous_time != -math.inf and time - previous_time > 0.5
        gap_count += gap
        previous_time = time
        if row["search_radius_m"] != 100.0:
            raise ValueError("Expected the fixed PR22 100 m candidate search")
        nearest = row["physical_nearest"]
        distance = nearest["distance_m"] if nearest else None
        heading = nearest["heading_deg"] if nearest else None
        selected = row["distance_m"]
        if distance is not None and (not math.isfinite(distance) or not 0 <= distance <= 100):
            raise ValueError("Physical-nearest distance must lie within the audited radius")
        if heading is not None and (not math.isfinite(heading) or not 0 <= heading <= 180):
            raise ValueError("Require finite physical-nearest heading when available")
        if selected is not None and (not math.isfinite(selected) or not 0 <= selected <= 100):
            raise ValueError("Selected candidate must lie within the audited radius")
        if row["eligible"] and (selected is None or nearest is None):
            raise ValueError("Eligible sample is missing its candidate")
        for candidate in (nearest, row):
            if candidate and candidate["road_id"] is not None and candidate["road_id"] not in way_ids:
                raise ValueError("Candidate way does not exist in the pinned map")
        agrees = distance is not None and selected is not None and selected <= distance + 1e-7
        secondary = row["eligible"] and agrees
        flags = {
            "eligible_nearest_distance_disagreement": bool(row["eligible"] and not agrees),
            "nearest_heading_mismatch": heading is not None and heading > 30.0 + 1e-12,
            "nearest_distance_over_20m": distance is not None and distance > 20.0,
            "secondary_distance_over_50m": bool(secondary and distance > 50.0),
        }
        region_keys = ["all"]
        if windows:
            region_keys.append(next((f"window_{k+1}" for k, (lo, hi) in enumerate(windows)
                                     if lo <= time < hi), "outside_windows"))
        for key in region_keys:
            count = regions[key]
            count["rows"] += 1
            count["primary_reasons"][row["reason"]] += 1
            count["nearest_missing_censored"] += distance is None
            count["nearest_heading_unavailable"] += heading is None
            if distance is not None:
                band = next(k for k, limit in enumerate(DISTANCE_LIMITS_M) if distance <= limit)
                count["nearest_distance_bands_m"][DISTANCE_BANDS[band]] += 1
                for limit in DISTANCE_LIMITS_M:
                    count["nearest_distance_at_most_m"][str(limit)] += distance <= limit
            count["broad_eligible"] += row["eligible"]
            count["secondary_eligible"] += secondary
            for reason, enabled in flags.items():
                count["diagnostic_rows"][reason] += enabled
            if flags["secondary_distance_over_50m"]:
                count["secondary_distance_over_50m_way_counts"][str(row["road_id"])] += 1
        for reason, enabled in flags.items():
            if not enabled or gap:
                finish(reason)
            if not enabled:
                continue
            if active[reason] is None:
                active[reason] = {"dataset": dataset, "reason_flags": [reason],
                                  "true_membership": "unknown", "first_row": index,
                                  "first_t_s": time, "sample_count": 0,
                                  "nearest_distance_min_m": distance,
                                  "nearest_distance_max_m": distance,
                                  "physical_nearest_way_counts": Counter(),
                                  "selected_candidate_way_counts": Counter()}
            interval = active[reason]
            interval.update(last_row=index, last_t_s=time)
            interval["sample_count"] += 1
            interval["nearest_distance_min_m"] = min(interval["nearest_distance_min_m"], distance)
            interval["nearest_distance_max_m"] = max(interval["nearest_distance_max_m"], distance)
            interval["physical_nearest_way_counts"][str(nearest["road_id"])] += 1
            if row["road_id"] is not None:
                interval["selected_candidate_way_counts"][str(row["road_id"])] += 1
    for reason in REVIEW_REASONS:
        finish(reason)
    intervals.sort(key=lambda item: (item["first_row"], item["reason_flags"], item["last_row"]))
    return {"dataset": dataset, "true_membership": "unknown",
            "interpretation": "Diagnostic review only; no independent membership labels are produced",
            "outage_windows_s": windows, "source_gaps_over_0_5s": gap_count,
            "regions": regions, "review_intervals": intervals}


def map_source_support(graph, source):
    """Count stated source attributes; missing tags do not imply physical absence."""
    ways = {edge["source_way_id"]: edge for edge in graph["edges"]}
    source_ways = {element["id"]: element for element in source["elements"]
                   if element["type"] == "way" and element["id"] in ways}
    if set(source_ways) != set(ways):
        raise ValueError("Every compiled way must exist in the pinned source")
    keys = ("width", "est_width", "ele", "layer", "level", "indoor", "covered",
            "bridge", "tunnel", "survey:date", "check_date", "source")
    return {"accepted_source_ways": len(ways),
            "width_sources": dict(Counter(w["width_source"] for w in ways.values())),
            "null_layer_ways": sum(w["layer"] is None for w in ways.values()),
            "tag_value_counts": {key: dict(Counter(w.get("tags", {})[key] for w in source_ways.values()
                                                   if key in w.get("tags", {}))) for key in keys},
            "ways_with_feature_timestamp": sum("timestamp" in w for w in source_ways.values()),
            "ways_with_feature_version": sum("version" in w for w in source_ways.values())}
