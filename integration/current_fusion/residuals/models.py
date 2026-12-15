"""Blocked prediction diagnostics for reference-to-map lateral residuals.

Each input row represents one physical 10 m cell during one traversal. Residual
and normal components use the same canonical road orientation, while direction
is +1/-1 along that orientation. Arithmetic cell means must use arithmetic mean
normals without renormalizing them: mean(r) = mean(n) dot translation.

These are explanatory mean models of conditionally associated reference data.
A fitted relative translation is not an identified map error or a calibrated
navigation correction. No variance, road width or filter parameter is fitted.
"""

from __future__ import annotations

from collections import defaultdict
import math

import numpy as np


CELL_M = 10.0
BLOCK_M = 100.0
GUARD_BLOCKS = 1
MIN_TRAIN_ROWS = 6
MIN_TRAIN_BLOCKS = 2
RANK_RTOL = 1e-10
MIN_SHARED_CELLS = 3
MODELS = ("zero", "translation", "translation_direction")
COLUMNS = ("relative_translation_e_m", "relative_translation_n_m", "direction_offset_m")


def _rows(cell_visits):
    """Validate physical identities and sort once for order-independent fitting."""
    rows, seen, traversal_metadata = [], set(), {}
    for source in cell_visits:
        row = dict(source)
        for name in ("dataset", "road_id", "traversal_id"):
            if not isinstance(row.get(name), str) or not row[name]:
                raise ValueError(f"Nonempty string required: {name}")
        for name in ("cell_id", "sample_count", "direction"):
            if isinstance(row.get(name), bool) or not isinstance(row.get(name), int):
                raise ValueError(f"Integer required: {name}")
        if row["cell_id"] < 0 or row["sample_count"] < 1 or row["direction"] not in (-1, 1):
            raise ValueError("Require nonnegative cell, positive count and direction +/-1")
        for name in ("station_m", "residual_m", "normal_e", "normal_n", "t_start_s", "t_end_s"):
            value = row.get(name)
            if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
                raise ValueError(f"Finite number required: {name}")
            row[name] = float(value)
        if math.floor(row["station_m"] / CELL_M) != row["cell_id"]:
            raise ValueError("Cell identity must equal floor(canonical station / 10 m)")
        if row["t_end_s"] < row["t_start_s"]:
            raise ValueError("Traversal sample times must be ordered")
        if math.hypot(row["normal_e"], row["normal_n"]) > 1.0 + 1e-6:
            raise ValueError("Cell mean normal cannot exceed unit length")
        complete = row.get("traversal_complete")
        if complete is not None and not isinstance(complete, bool):
            raise ValueError("Optional traversal_complete must be boolean")
        key = (row["dataset"], row["road_id"], row["traversal_id"])
        metadata = (row["direction"], complete)
        if key in traversal_metadata and traversal_metadata[key] != metadata:
            raise ValueError("Direction and completeness must be constant within a traversal")
        traversal_metadata[key] = metadata
        identity = (*key, row["cell_id"])
        if identity in seen:
            raise ValueError("Duplicate physical cell within a traversal")
        seen.add(identity)
        rows.append(row)
    if not rows:
        raise ValueError("At least one cell visit is required")
    return sorted(rows, key=lambda r: (r["road_id"], r["cell_id"], r["dataset"], r["traversal_id"]))


def _block(row):
    return row["road_id"], math.floor(row["station_m"] / BLOCK_M)


def _features(rows, dimensions):
    return np.asarray([[r["normal_e"], r["normal_n"], r["direction"]][:dimensions]
                       for r in rows], dtype=float).reshape((-1, dimensions))


def _metrics(errors):
    if not errors:
        return {"count": 0, "mean_error_m": None, "mae_m": None, "rmse_m": None}
    values = np.asarray(errors, dtype=float)
    result = {"count": len(values), "mean_error_m": float(np.mean(values)),
              "mae_m": float(np.mean(np.abs(values))), "rmse_m": float(np.sqrt(np.mean(values**2)))}
    if not all(math.isfinite(result[k]) for k in ("mean_error_m", "mae_m", "rmse_m")):
        raise ArithmeticError("Residual metrics are not finite")
    return result


def _fit(rows, model):
    if model == "zero":
        return {"status": "fixed_zero", "parameters": {}}, np.empty(0)
    dimensions = 2 if model == "translation" else 3
    x = _features(rows, dimensions)
    y = np.asarray([r["residual_m"] for r in rows])
    coefficients, _, rank, singular = np.linalg.lstsq(x, y, rcond=RANK_RTOL)
    note = {"status": "fitted", "rank": int(rank), "required_rank": dimensions,
            "singular_values": singular.tolist(), "parameters": None,
            "condition_number": float(singular[0] / singular[-1]) if rank == dimensions else None}
    if len(rows) < MIN_TRAIN_ROWS or len({_block(r) for r in rows}) < MIN_TRAIN_BLOCKS:
        note["status"] = "insufficient_training_support"
    elif rank < dimensions:
        note["status"] = "rank_deficient"
    if note["status"] != "fitted":
        return note, None
    if not np.isfinite(coefficients).all():
        raise ArithmeticError("Fitted mean coefficients are not finite")
    note["parameters"] = dict(zip(COLUMNS[:dimensions], coefficients.tolist()))
    note["training_error"] = _metrics((y - x @ coefficients).tolist())
    return note, coefficients


def _blocked_comparison(rows):
    folds, common_errors = [], {name: [] for name in MODELS}
    available_errors = {name: [] for name in MODELS}
    fitted_folds = dict.fromkeys(MODELS, 0)
    for block in sorted({_block(r) for r in rows}):
        held = [r for r in rows if _block(r) == block]
        train = [r for r in rows if r["road_id"] != block[0]
                 or abs(_block(r)[1] - block[1]) > GUARD_BLOCKS]
        fold = {"held_out_block": {"road_id": block[0], "block_index": block[1]},
                "held_out_rows": len(held), "training_rows": len(train),
                "guarded_rows": len(rows) - len(train) - len(held),
                "training_blocks": len({_block(r) for r in train}), "models": {}}
        predictions = {}
        for model in MODELS:
            fit, coefficients = _fit(train, model)
            fold["models"][model] = fit
            if coefficients is None:
                continue
            predicted = np.zeros(len(held)) if model == "zero" else _features(held, len(coefficients)) @ coefficients
            errors = (np.asarray([r["residual_m"] for r in held]) - predicted).tolist()
            fit["held_out_error"] = _metrics(errors)
            predictions[model] = errors
            available_errors[model].extend(errors)
            fitted_folds[model] += 1
        fold["common_support"] = len(predictions) == len(MODELS)
        if fold["common_support"]:
            for model in MODELS:
                common_errors[model].extend(predictions[model])
        folds.append(fold)
    common_count = len(common_errors["zero"])
    return {"planned_rows": len(rows), "planned_folds": len(folds),
            "common_supported_rows": common_count, "common_support_fraction": common_count / len(rows),
            "common_supported_folds": sum(f["common_support"] for f in folds),
            "status": ("complete_common_support" if common_count == len(rows) else
                       "partial_common_support" if common_count else "no_common_support"),
            "models": {name: {"supported_folds": fitted_folds[name],
                              "available_support": _metrics(available_errors[name]),
                              "common_support": _metrics(common_errors[name])} for name in MODELS},
            "folds": folds}


def _revisits(rows):
    traversals = defaultdict(list)
    for row in rows:
        traversals[(row["dataset"], row["road_id"], row["traversal_id"])].append(row)
    by_road = defaultdict(list)
    for key, cells in sorted(traversals.items()):
        by_road[key[:2]].append((min(r["t_start_s"] for r in cells), key[2], cells))
    names = ("zero", "first_pass_mean", "first_pass_cell")
    errors = {direction: {name: [] for name in names} for direction in ("same", "opposite")}
    pairs = []
    for (dataset, road), passes in sorted(by_road.items()):
        complete = sorted(p for p in passes if p[2][0].get("traversal_complete") is True)
        if not complete:
            continue
        _, first_id, first = complete[0]
        training_end = max(r["t_end_s"] for r in first)
        training_cells = {r["cell_id"]: r for r in first}
        training_mean = float(np.mean([r["residual_m"] for r in first]))
        for start, later_id, later in complete[1:]:
            shared = [r for r in later if r["cell_id"] in training_cells]
            direction = "same" if first[0]["direction"] == later[0]["direction"] else "opposite"
            pair = {"dataset": dataset, "road_id": road, "training_traversal": first_id,
                    "test_traversal": later_id, "direction": direction,
                    "training_end_s": training_end, "test_start_s": start,
                    "training_cells": len(first), "test_cells": len(later),
                    "shared_cells": len(shared), "shared_fraction": len(shared) / len(later),
                    "status": "scored", "models": {}}
            if start <= training_end:
                pair["status"] = "overlapping_or_not_later"
            elif len(shared) < MIN_SHARED_CELLS:
                pair["status"] = "insufficient_shared_cells"
            else:
                pair["max_shared_station_separation_m"] = max(abs(r["station_m"] - training_cells[r["cell_id"]]["station_m"]) for r in shared)
                for name in names:
                    predicted = [0.0 if name == "zero" else training_mean if name == "first_pass_mean"
                                 else training_cells[r["cell_id"]]["residual_m"] for r in shared]
                    values = [r["residual_m"] - p for r, p in zip(shared, predicted)]
                    pair["models"][name] = _metrics(values)
                    errors[direction][name].extend(values)
            pairs.append(pair)
    return {"observed_traversals": len(traversals),
            "complete_traversals": sum(v[0].get("traversal_complete") is True for v in traversals.values()),
            "unknown_completeness_traversals": sum(v[0].get("traversal_complete") is None for v in traversals.values()),
            "status": "scored_conditional_revisits" if any(p["status"] == "scored" for p in pairs) else "no_qualified_complete_revisit",
            "pairs": pairs,
            "models_by_direction": {d: {name: _metrics(v) for name, v in models.items()} for d, models in errors.items()}}


def analyze_models(cell_visits):
    """Return JSON-safe explanatory diagnostics; no model is selected or deployed."""
    rows = _rows(cell_visits)
    return {"schema": "road-residual-mean-models-v1",
            "method": {"cell_m": CELL_M, "block_m": BLOCK_M, "guard_blocks_each_side_same_road": GUARD_BLOCKS,
                       "folds": "Leave one (canonical road_id, floor(station/100 m)) block out, across all recordings and visits",
                       "weight": "One equal weight per physical cell per traversal; sample_count is not a fit weight",
                       "minimum_training_rows": MIN_TRAIN_ROWS, "minimum_training_blocks": MIN_TRAIN_BLOCKS,
                       "relative_singular_value_rank_threshold": RANK_RTOL, "minimum_shared_revisit_cells": MIN_SHARED_CELLS,
                       "error_sign": "observed minus predicted canonical signed residual",
                       "revisit_scope": "First complete traversal predicts strictly later complete traversals within the same recording and road",
                       "interpretation": "Conditional explanatory mean prediction; map and reference offsets remain unidentifiable",
                       "limitations": ["Association uses the reference, not independent road truth",
                                       "Same-road spatial guards do not remove cross-road or whole-recording dependence",
                                       "The fixed 100 m blocks and guards are not measured decorrelation distances",
                                       "No noise scale, covariance, confidence interval or navigation correction is inferred"]},
            "spatial_holdout": _blocked_comparison(rows), "revisit": _revisits(rows)}
