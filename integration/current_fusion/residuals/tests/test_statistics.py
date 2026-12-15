"""Independent aggregation, spatial-lag and revisit counterexamples."""

import copy
import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from residuals.residual_statistics import (cell_visits, distribution,
                                           revisit_differences, spatial_structure,
                                           summarize_cells)


def observation(time, station, *, road="road", direction=1, length=100.0,
                residual=0.0, normal=(0.0, 1.0), eligible=True, reason="supported"):
    return {"t_s": float(time), "station_m": float(station), "road_id": road,
            "direction": direction, "road_length_m": length, "residual_m": residual,
            "normal_e": normal[0], "normal_n": normal[1], "reference_e": station,
            "reference_n": residual, "speed_mps": 40.0,
            "eligible": eligible, "reason": reason}


def profile(values, *, start=0.0, road="road", direction=1, dataset="drive"):
    cells = list(range(len(values)))
    if direction == -1:
        cells.reverse()
    rows = [observation(start + .25 * index, 10 * cell + 5, residual=values[cell],
                        road=road, direction=direction, length=10.0 * len(values))
            for index, cell in enumerate(cells)]
    return cell_visits(rows, dataset)[0]


def bin_ending(report, distance):
    return next(b for b in report["bins"] if b["upper_inclusive_m"] == distance)


class CellAggregationTests(unittest.TestCase):
    def test_rejected_row_ends_a_traversal_even_when_both_sides_share_a_cell(self):
        rows = [observation(0, 5), observation(.1, 6),
                observation(.2, 7, eligible=False, reason="ambiguous"),
                observation(.3, 8), observation(.4, 9)]
        cells, breaks = cell_visits(rows, "drive")
        self.assertEqual(len(cells), 2)
        self.assertEqual({r["cell_id"] for r in cells}, {0})
        self.assertEqual([r["sample_count"] for r in cells], [2, 2])
        self.assertEqual(len({r["traversal_id"] for r in cells}), 2)
        self.assertEqual(breaks, {"association_ambiguous": 1})

    def test_gaps_direction_roads_station_jumps_and_reversals_cannot_bridge(self):
        fixtures = {
            "reference_gap": [observation(.8, 7), observation(.9, 8)],
            "direction_change": [observation(.2, 7, direction=-1), observation(.3, 6, direction=-1)],
            "road_change": [observation(.2, 7, road="other"), observation(.3, 8, road="other")],
            "station_jump": [observation(.2, 40), observation(.3, 41)],
            "station_reversal": [observation(.2, 4), observation(.3, 3)],
        }
        for cause, suffix in fixtures.items():
            with self.subTest(cause=cause):
                cells, breaks = cell_visits([observation(0, 5), observation(.1, 6)] + suffix, "drive")
                self.assertEqual(len({r["traversal_id"] for r in cells}), 2)
                self.assertEqual(breaks, {cause: 1})

    def test_small_reversals_cannot_accumulate_past_the_traversal_tolerance(self):
        for direction, stations in ((1, (10.0, 9.5, 9.0, 8.5)),
                                    (-1, (10.0, 10.5, 11.0, 11.5))):
            with self.subTest(direction=direction):
                cells, breaks = cell_visits([observation(i * .1, station, direction=direction)
                                            for i, station in enumerate(stations)], "drive")
                ids = sorted({r["traversal_id"] for r in cells})
                self.assertEqual(len(ids), 2)
                self.assertEqual(breaks, {"station_reversal": 1})
                first = [r for r in cells if r["traversal_id"] == ids[0]]
                last = [r for r in cells if r["traversal_id"] == ids[1]]
                # Exactly 1 m backward remains within tolerance; the fourth
                # sample is 1.5 m behind peak progress and starts a new visit.
                self.assertEqual(sum(r["sample_count"] for r in first), 3)
                self.assertEqual(sum(r["sample_count"] for r in last), 1)
                self.assertAlmostEqual(max(r["t_end_s"] for r in first), .2)
                self.assertAlmostEqual(min(r["t_start_s"] for r in last), .3)

    def test_short_way_middle_fragment_is_not_a_complete_traversal(self):
        cells, _ = cell_visits([observation(0, 3, length=8), observation(.25, 5, length=8)], "drive")
        self.assertFalse(any(c["traversal_complete"] for c in cells))
        for direction, stations in ((1, (.2, 7.8)), (-1, (7.8, .2))):
            cells, _ = cell_visits([observation(i * .25, s, length=8, direction=direction)
                                   for i, s in enumerate(stations)], "drive")
            self.assertTrue(all(c["traversal_complete"] for c in cells))

    def test_full_long_pass_requires_both_ends_and_an_unbroken_visit(self):
        rows = [observation(i * .25, 5 + 10 * i) for i in range(10)]
        cells, _ = cell_visits(rows, "drive")
        self.assertTrue(all(c["traversal_complete"] for c in cells))
        cells, _ = cell_visits(rows[1:], "drive")
        self.assertFalse(any(c["traversal_complete"] for c in cells))
        interrupted = copy.deepcopy(rows)
        interrupted[4].update(eligible=False, reason="missing")
        cells, _ = cell_visits(interrupted, "drive")
        self.assertFalse(any(c["traversal_complete"] for c in cells))
        backward = [observation(i * .25, 95 - 10 * i, direction=-1) for i in range(10)]
        cells, _ = cell_visits(backward, "drive")
        self.assertTrue(all(c["traversal_complete"] for c in cells))

    def test_cell_mean_normal_preserves_translation_on_a_curve(self):
        translation = (2.0, -4.0)
        normals = ((1.0, 0.0), (0.0, 1.0))
        cells, _ = cell_visits([observation(i * .1, 5 + i, normal=normal,
                                          residual=sum(n * b for n, b in zip(normal, translation)))
                               for i, normal in enumerate(normals)], "drive")
        self.assertEqual(len(cells), 1)
        self.assertEqual((cells[0]["normal_e"], cells[0]["normal_n"]), (.5, .5))
        self.assertEqual(cells[0]["residual_m"], -1.0)
        self.assertEqual(cells[0]["residual_m"], sum(cells[0][key] * b
                                                   for key, b in zip(("normal_e", "normal_n"), translation)))

    def test_dwell_samples_do_not_become_extra_cells(self):
        rows = [observation(i * .1, 5 + i, residual=2.0) for i in range(4)]
        rows.append(observation(.4, 15, residual=10.0))
        cells, _ = cell_visits(rows, "drive")
        self.assertEqual([c["sample_count"] for c in cells], [4, 1])
        self.assertAlmostEqual(distribution(r["residual_m"] for r in rows)["mean_m"], 3.6)
        self.assertEqual(summarize_cells(cells)["cell_visit_weighted"]["mean_m"], 6.0)

    def test_equal_cell_weighting_preserves_opposite_direction_variation(self):
        cells = profile((4.0, 10.0), dataset="drive")
        second = profile((-4.0,), start=100, direction=-1, dataset="return")
        cells += second
        summary = summarize_cells(cells)
        self.assertEqual(summary["physical_cells"], 2)
        # Cell 0 has residuals +4/-4; cell 1 has +10. Equal physical-cell
        # weights give E|r|=(4+10)/2 and E[r^2]=(16+100)/2, not a zero
        # residual for the first cell after its opposing visits cancel.
        weighted = summary["equal_physical_cell_weighted"]
        self.assertAlmostEqual(weighted["mean_m"], 5.0)
        self.assertAlmostEqual(weighted["mae_m"], 7.0)
        self.assertAlmostEqual(weighted["rmse_m"], math.sqrt(58.0))

    def test_bad_times_and_nonfinite_eligible_geometry_fail(self):
        for time in (0.0, -.1, math.nan):
            with self.subTest(time=time), self.assertRaises(ValueError):
                cell_visits([observation(0, 5), observation(time, 6)], "drive")
        with self.assertRaises(ValueError):
            cell_visits([observation(0, 5, residual=math.inf)], "drive")


class SpatialStructureTests(unittest.TestCase):
    def test_linear_profile_has_analytic_semivariogram_and_constant_offset_invariance(self):
        cells = profile((1.0, 3.0, 5.0, 7.0))
        result = spatial_structure(cells)
        for distance, pairs, gamma in ((10, 3, 2.0), (20, 2, 8.0), (40, 1, 18.0)):
            entry = bin_ending(result, distance)
            self.assertEqual(entry["pairs"], pairs)
            self.assertEqual(entry["equal_traversal_semivariance_m2"], gamma)
        self.assertAlmostEqual(bin_ending(result, 10)["centered_correlation"], 1.0)
        self.assertIsNone(bin_ending(result, 40)["centered_correlation"])
        shifted = copy.deepcopy(cells)
        for cell in shifted:
            cell["residual_m"] += 1000
        self.assertEqual(result, spatial_structure(shifted))

    def test_no_pairs_connect_different_traversals_roads_or_recordings(self):
        baseline = profile((1.0, 3.0, 5.0, 7.0))
        later = profile((1001.0, 1003.0, 1005.0, 1007.0), dataset="other")
        other_road = profile((-999.0, -997.0, -995.0, -993.0), road="other")
        another_pass = copy.deepcopy(baseline)
        for cell in another_pass:
            cell["traversal_id"] = "later-observed-pass"
            cell["residual_m"] += 2000
        result = spatial_structure(baseline + later + other_road + another_pass)
        near = bin_ending(result, 10)
        self.assertEqual(near["pairs"], 12)
        self.assertEqual(near["traversals"], 4)
        self.assertEqual(near["roads"], 2)
        self.assertEqual(near["equal_traversal_semivariance_m2"], 2.0)

    def test_rotating_normals_create_a_variogram_with_only_one_shared_translation(self):
        translation = (10.0, 0.0)
        normals = ((1.0, 0.0), (.8, .6), (.6, .8), (0.0, 1.0))
        rows = [observation(i * .25, 10 * i + 5, normal=normal,
                            residual=sum(n * b for n, b in zip(normal, translation)))
                for i, normal in enumerate(normals)]
        cells, _ = cell_visits(rows, "curve")
        raw = spatial_structure(cells)
        # There is zero local noise: r_i=n_i dot b for one constant b. Along
        # this curve r=[10,8,6,0], giving increasing raw semivariance entirely
        # through (n_i-n_j) dot b. A descriptive raw variogram therefore cannot
        # identify a stationary local-noise covariance or its correlation scale.
        self.assertAlmostEqual(bin_ending(raw, 10)["equal_traversal_semivariance_m2"], 22.0 / 3.0)
        self.assertAlmostEqual(bin_ending(raw, 20)["equal_traversal_semivariance_m2"], 20.0)
        self.assertAlmostEqual(bin_ending(raw, 40)["equal_traversal_semivariance_m2"], 50.0)
        removed_known_component = copy.deepcopy(cells)
        for cell in removed_known_component:
            cell["residual_m"] -= cell["normal_e"] * translation[0] + cell["normal_n"] * translation[1]
        for entry in spatial_structure(removed_known_component)["bins"]:
            if entry["pairs"]:
                self.assertEqual(entry["equal_traversal_semivariance_m2"], 0.0)
                self.assertIsNone(entry["centered_correlation"])

    def test_longer_traversal_does_not_dominate_equal_traversal_semivariance(self):
        short = profile((0.0, 0.0, 0.0), dataset="short")
        long = profile((0.0, 3.0, 6.0, 9.0, 12.0), dataset="long")
        near = bin_ending(spatial_structure(short + long), 10)
        self.assertEqual(near["pairs"], 6)
        self.assertEqual(near["equal_traversal_semivariance_m2"], 2.25)
        self.assertEqual(near["pair_weighted_semivariance_m2"], 3.0)

    def test_constant_residual_has_zero_semivariance_and_no_correlation_claim(self):
        near = bin_ending(spatial_structure(profile((5.0, 5.0, 5.0, 5.0))), 10)
        self.assertEqual(near["equal_traversal_semivariance_m2"], 0.0)
        self.assertIsNone(near["centered_correlation"])


class RevisitDifferencesTests(unittest.TestCase):
    def test_same_and_opposite_direction_revisits_remain_separate(self):
        first = profile((1.0, 2.0, 3.0))
        too_soon = profile((50.0, 60.0, 70.0), start=10)
        later = profile((3.0, 4.0, 5.0), start=100)
        opposite = profile((-2.0, -1.0, 0.0), start=200, direction=-1)
        for label, cells in (("early", too_soon), ("later", later), ("opposite", opposite)):
            for cell in cells:
                cell["traversal_id"] = label
        result = revisit_differences(first + too_soon + later + opposite)
        self.assertEqual(len(result["pairs"]), 6)
        same = result["by_direction"]["same_direction"]
        reverse = result["by_direction"]["opposite_direction"]
        self.assertEqual(same["pairs"], 3)
        self.assertEqual(reverse["pairs"], 3)
        self.assertEqual(same["differences"]["mean_m"], 2.0)
        self.assertEqual(reverse["differences"]["mean_m"], -3.0)
        self.assertTrue(all(p["separation_s"] >= 30 for p in result["pairs"]))

    def test_relative_times_from_another_recording_do_not_create_revisit_pairs(self):
        first = profile((1.0, 2.0, 3.0), dataset="drive")
        unrelated = profile((100.0, 200.0, 300.0), start=-100, dataset="unknown-date")
        self.assertEqual(revisit_differences(first + unrelated)["pairs"], [])
        later = profile((3.0, 4.0, 5.0), start=100, dataset="drive")
        for cell in later:
            cell["traversal_id"] = "later"
        result = revisit_differences(list(reversed(first + unrelated + later)))
        self.assertEqual(len(result["pairs"]), 3)
        self.assertEqual(result["by_direction"]["same_direction"]["differences"]["mean_m"], 2.0)


if __name__ == "__main__":
    unittest.main()
