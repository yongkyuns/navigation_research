"""Independent geometry/selection fixtures for the residual mean diagnostics."""

import copy
import json
import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from residuals.models import analyze_models


def row(road, cell, direction, *, dataset="drive", traversal=None, residual=0.0,
        normal=(0.0, 1.0), start=None, complete=True):
    start = float(cell if start is None else start)
    return {"dataset": dataset, "road_id": road, "direction": direction,
            "traversal_id": traversal or f"pass-{direction}", "cell_id": cell,
            "station_m": cell * 10.0 + 5.0, "residual_m": residual,
            "normal_e": normal[0], "normal_n": normal[1],
            "t_start_s": start, "t_end_s": start + .1, "sample_count": 10,
            "traversal_complete": complete}


def translated_roads(reference_bias=(2.0, -3.0), map_bias=(0.0, 0.0), lane=1.25):
    normals = ((1.0, 0.0), (0.0, 1.0), (math.sqrt(.5), math.sqrt(.5)),
               (-math.sqrt(.5), math.sqrt(.5)))
    rows = []
    for road_index, normal in enumerate(normals):
        for direction in (-1, 1):
            for cell in range(30):
                residual = sum(n * (b - m) for n, b, m in zip(normal, reference_bias, map_bias)) + direction * lane
                rows.append(row(f"way-{road_index}", cell, direction, normal=normal,
                                residual=residual, start=cell if direction == 1 else 1000 + 29 - cell))
    return rows


def fold_for(report, road, block):
    return next(f for f in report["spatial_holdout"]["folds"]
                if f["held_out_block"] == {"road_id": road, "block_index": block})


class BlockedModelsTests(unittest.TestCase):
    def test_known_relative_translation_and_lane_term_predict_held_out_roads(self):
        report = analyze_models(translated_roads())
        cv = report["spatial_holdout"]
        self.assertEqual(cv["status"], "complete_common_support")
        self.assertEqual(cv["common_supported_rows"], 240)
        self.assertEqual(cv["common_supported_folds"], 12)
        self.assertLess(cv["models"]["translation_direction"]["common_support"]["rmse_m"], 1e-12)
        self.assertAlmostEqual(cv["models"]["translation"]["common_support"]["rmse_m"], 1.25)
        for fold in cv["folds"]:
            values = fold["models"]["translation_direction"]["parameters"]
            self.assertAlmostEqual(values["relative_translation_e_m"], 2.0)
            self.assertAlmostEqual(values["relative_translation_n_m"], -3.0)
            self.assertAlmostEqual(values["direction_offset_m"], 1.25)
        json.dumps(report, allow_nan=False)

    def test_reference_bias_and_opposite_map_shift_are_observationally_identical(self):
        reference_shift = translated_roads(reference_bias=(2.0, -3.0))
        map_shift = translated_roads(reference_bias=(0.0, 0.0), map_bias=(-2.0, 3.0))
        self.assertEqual(reference_shift, map_shift)
        self.assertEqual(analyze_models(reference_shift), analyze_models(map_shift))

    def test_common_bias_added_to_reference_and_map_is_unidentifiable(self):
        ordinary = translated_roads(reference_bias=(2.0, -3.0))
        common_shift = translated_roads(reference_bias=(12.0, -13.0), map_bias=(10.0, -10.0))
        self.assertEqual(ordinary, common_shift)

    def test_input_permutation_and_sample_count_cannot_change_cell_weighting(self):
        rows = translated_roads()
        expected = analyze_models(rows)
        changed = list(reversed(copy.deepcopy(rows)))
        for i, cell in enumerate(changed):
            cell["sample_count"] = 1 if i % 2 else 100000
        self.assertEqual(expected, analyze_models(changed))

    def test_changing_held_out_targets_cannot_change_that_folds_fit(self):
        rows = translated_roads()
        before = fold_for(analyze_models(rows), "way-0", 1)
        for cell in rows:
            if cell["road_id"] == "way-0" and 10 <= cell["cell_id"] < 20:
                cell["residual_m"] += 1000
        after = fold_for(analyze_models(rows), "way-0", 1)
        for model in ("translation", "translation_direction"):
            for key in ("parameters", "training_error", "rank", "singular_values"):
                self.assertEqual(before["models"][model][key], after["models"][model][key])
        self.assertGreater(after["models"]["translation_direction"]["held_out_error"]["rmse_m"], 999)

    def test_guard_and_all_recordings_of_a_physical_block_are_withheld(self):
        rows = translated_roads()
        repeated = copy.deepcopy(rows)
        for cell in repeated:
            cell["dataset"] = "another-drive"
        rows += repeated
        before = fold_for(analyze_models(rows), "way-0", 1)
        self.assertEqual(before["held_out_rows"], 40)
        self.assertEqual(before["guarded_rows"], 80)
        for cell in rows:
            if cell["road_id"] == "way-0":
                cell["residual_m"] += 1000
        after = fold_for(analyze_models(rows), "way-0", 1)
        self.assertEqual(before["models"]["translation_direction"]["parameters"],
                         after["models"]["translation_direction"]["parameters"])

    def test_rank_failure_remains_explicit_in_common_support(self):
        rows = [row(f"road-{r}", c, 1, normal=((1.0, 0.0) if r % 2 else (0.0, 1.0)),
                    residual=2.0 if r % 2 else 3.0) for r in range(4) for c in range(10)]
        result = analyze_models(rows)["spatial_holdout"]
        self.assertEqual(result["status"], "no_common_support")
        self.assertEqual(result["common_supported_rows"], 0)
        self.assertEqual(result["models"]["translation"]["available_support"]["count"], 40)
        for fold in result["folds"]:
            self.assertEqual(fold["models"]["translation_direction"]["status"], "rank_deficient")
            self.assertIsNone(fold["models"]["translation_direction"]["parameters"])
        self.assertIsNone(result["models"]["zero"]["common_support"]["rmse_m"])

    def test_straight_normals_cannot_identify_two_dimensional_translation(self):
        rows = [row(f"road-{r}", c, 1, residual=2.0) for r in range(4) for c in range(10)]
        cv = analyze_models(rows)["spatial_holdout"]
        for fold in cv["folds"]:
            self.assertEqual(fold["models"]["translation"]["rank"], 1)
            self.assertEqual(fold["models"]["translation"]["status"], "rank_deficient")

    def test_empty_training_after_guard_cannot_count_as_fitted(self):
        result = analyze_models([row("road", cell, 1) for cell in range(30)])["spatial_holdout"]
        middle = next(f for f in result["folds"] if f["held_out_block"]["block_index"] == 1)
        self.assertEqual(middle["training_rows"], 0)
        self.assertEqual(middle["models"]["translation"]["status"], "insufficient_training_support")
        self.assertEqual(result["common_supported_rows"], 0)

    def test_arithmetic_mean_normals_preserve_curved_cell_translation(self):
        rows = translated_roads(lane=0.0)
        for cell in rows:
            cell["normal_e"] *= .8
            cell["normal_n"] *= .8
            cell["residual_m"] *= .8
        result = analyze_models(rows)["spatial_holdout"]
        for fold in result["folds"]:
            p = fold["models"]["translation"]["parameters"]
            self.assertAlmostEqual(p["relative_translation_e_m"], 2.0)
            self.assertAlmostEqual(p["relative_translation_n_m"], -3.0)

    def test_bad_identities_and_nonfinite_input_fail_explicitly(self):
        base = translated_roads()
        with self.assertRaisesRegex(ValueError, "Duplicate"):
            analyze_models(base + [copy.deepcopy(base[0])])
        for field, value in (("residual_m", math.nan), ("normal_e", math.inf),
                             ("station_m", -1.0), ("cell_id", True), ("sample_count", 0),
                             ("normal_e", 2.0), ("traversal_complete", "yes")):
            changed = copy.deepcopy(base)
            changed[0][field] = value
            with self.subTest(field=field, value=value), self.assertRaises(ValueError):
                analyze_models(changed)
        changed = copy.deepcopy(base)
        changed[0]["direction"] *= -1
        with self.assertRaisesRegex(ValueError, "constant within"):
            analyze_models(changed)
        with self.assertRaisesRegex(ValueError, "At least one"):
            analyze_models([])


class RevisitTests(unittest.TestCase):
    def passes(self):
        rows = []
        for traversal, direction, start, delta in (("first", 1, 0, 0),
                                                   ("later", 1, 100, 1),
                                                   ("return", -1, 200, -1)):
            rows.extend(row("road", cell, direction, traversal=traversal,
                            start=start + cell, residual=value + delta)
                        for cell, value in enumerate((1.0, 2.0, 4.0, 8.0)))
        return rows

    def test_first_complete_pass_predicts_later_same_and_opposite_passes(self):
        result = analyze_models(self.passes())["revisit"]
        self.assertEqual(result["status"], "scored_conditional_revisits")
        self.assertEqual(len(result["pairs"]), 2)
        for direction in ("same", "opposite"):
            scores = result["models_by_direction"][direction]
            self.assertEqual(scores["first_pass_cell"]["count"], 4)
            self.assertAlmostEqual(scores["first_pass_cell"]["rmse_m"], 1.0)
            self.assertGreater(scores["first_pass_mean"]["rmse_m"], 1.0)

    def test_unknown_completeness_is_not_silently_promoted_to_a_complete_pass(self):
        rows = self.passes()
        for cell in rows:
            del cell["traversal_complete"]
        result = analyze_models(rows)["revisit"]
        self.assertEqual(result["unknown_completeness_traversals"], 3)
        self.assertEqual(result["status"], "no_qualified_complete_revisit")
        self.assertEqual(result["pairs"], [])

    def test_testing_a_revisit_cannot_update_the_first_pass_predictor(self):
        rows = self.passes()
        before = analyze_models(rows)["revisit"]
        for cell in rows:
            if cell["traversal_id"] == "later":
                cell["residual_m"] += 1000
        after = analyze_models(rows)["revisit"]
        before_return = next(p for p in before["pairs"] if p["test_traversal"] == "return")
        after_return = next(p for p in after["pairs"] if p["test_traversal"] == "return")
        self.assertEqual(before_return, after_return)

    def test_overlapping_passes_do_not_use_future_training_cells(self):
        rows = self.passes()
        for cell in rows:
            if cell["traversal_id"] == "later":
                cell["t_start_s"] -= 99
                cell["t_end_s"] -= 99
        result = analyze_models(rows)["revisit"]
        later = next(p for p in result["pairs"] if p["test_traversal"] == "later")
        self.assertEqual(later["status"], "overlapping_or_not_later")
        self.assertEqual(later["models"], {})

    def test_shared_cell_coverage_is_explicit_and_datasets_are_not_time_ordered(self):
        rows = self.passes()
        rows.append(row("road", 10, 1, traversal="later", start=110, residual=99))
        other = [row("road", cell, 1, dataset="unknown-date", traversal="other",
                     residual=999, start=-100 + cell) for cell in range(4)]
        result = analyze_models(rows + other)["revisit"]
        later = next(p for p in result["pairs"] if p["test_traversal"] == "later")
        self.assertEqual(later["shared_fraction"], .8)
        self.assertEqual(later["models"]["first_pass_cell"]["count"], 4)
        self.assertTrue(all(p["training_traversal"] == "first" for p in result["pairs"]))

    def test_complete_flag_cannot_vary_across_cells_of_one_traversal(self):
        rows = self.passes()
        rows[0]["traversal_complete"] = False
        with self.assertRaisesRegex(ValueError, "constant within"):
            analyze_models(rows)


if __name__ == "__main__":
    unittest.main()
