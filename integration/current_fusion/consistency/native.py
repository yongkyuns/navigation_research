"""Check actual native road-update exports against independent model references."""

import csv
import io
import math

from .lab import Cell, JointMoments, condition, joseph_reference


def read_state(row, prefix):
    def value(name):
        result = float(row[prefix + "_" + name])
        if not math.isfinite(result):
            raise ValueError("Native probe contains nonfinite values")
        return result
    pee, pen, pnn = (value("p_" + suffix) for suffix in ("ee", "en", "nn"))
    cee, cen, cne, cnn = (value("c_" + suffix) for suffix in ("ee", "en", "ne", "nn"))
    uee, uen, unn = (value("u_" + suffix) for suffix in ("ee", "en", "nn"))
    return JointMoments([value("mean_e"), value("mean_n"), 0.0, 0.0],
                        [[pee, pen, cee, cen], [pen, pnn, cne, cnn],
                         [cee, cne, uee, uen], [cen, cnn, uen, unn]])


def check_native_trace(text):
    """Every named fixture must be present; no empty/subset success is possible."""
    expected_counts = {"single_offset_interval": 1, "shared_translation_straight": 16,
                       "shared_translation_turn": 16, "persistent_cell_revisit": 16,
                       "rejected_far": 1, "uninformative_wide": 1}
    rows = list(csv.DictReader(io.StringIO(text)))
    counts, statuses, used = {}, {}, {}
    maximum_mean, maximum_covariance = 0.0, 0.0
    for row in rows:
        name = row["scenario"]
        if name not in expected_counts:
            raise ValueError(f"Unknown native fixture: {name}")
        counts[name] = counts.get(name, 0) + 1
        if int(row["step"]) != counts[name]:
            raise ValueError(f"Noncontiguous native fixture: {name}")
        history = used.setdefault(name, set())
        cell_id = int(row["cell_id"])
        cell = Cell(str(cell_id), (float(row["normal_e"]), float(row["normal_n"])),
                    float(row["offset_m"]), float(row["half_width_m"]),
                    float(row["local_variance_m2"]))
        before, after = read_state(row, "prior"), read_state(row, "post")
        if cell_id in history:
            status, reference = "DuplicateCell", before
        else:
            _, note = condition(before, cell)
            status = note["status"]
            reference = joseph_reference(before, cell)
            if status == "Applied":
                history.add(cell_id)
        if row["status"] != status or int(row["used_cells"]) != len(history):
            raise ValueError(f"Native event/reuse mismatch: {name} step {row['step']}")
        statuses[status] = statuses.get(status, 0) + 1
        for actual, expected in zip(after.mean, reference.mean):
            difference = abs(actual - expected)
            maximum_mean = max(maximum_mean, difference)
            if difference > 1e-5 + 2e-6 * abs(expected):
                raise ValueError(f"Native position moment mismatch: {name} step {row['step']}")
        for actual_row, expected_row in zip(after.covariance, reference.covariance):
            for actual, expected in zip(actual_row, expected_row):
                difference = abs(actual - expected)
                maximum_covariance = max(maximum_covariance, difference)
                if difference > 1e-5 + 2e-6 * abs(expected):
                    raise ValueError(f"Native covariance/cross mismatch: {name} step {row['step']}")
        for i in range(2, 4):
            if after.covariance[i][2:] != before.covariance[i][2:]:
                raise ValueError("Native Schmidt map marginal changed")
    if counts != expected_counts:
        raise ValueError(f"Incomplete native probe: expected {expected_counts}, got {counts}")
    return {"passed": True, "rows": len(rows), "scenario_rows": counts, "statuses": statuses,
            "maximum_mean_difference_m": maximum_mean,
            "maximum_covariance_difference_m2": maximum_covariance,
            "tolerance": {"absolute": 1e-5, "relative": 2e-6},
            "reference": "Independent physical-unit Simpson integration and zero-map-gain Joseph form",
            "scope": "Actual public-API position/map subblocks, not full navigation coverage"}
