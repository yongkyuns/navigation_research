"""Review diagnostics retain counts and unknown truth at selection boundaries."""
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from membership import membership_diagnostics, map_source_support


GRAPH = {"edges": [{"source_way_id": 1}, {"source_way_id": 2}]}


def row(time, distance, heading, selected, eligible=True):
    return {"t_s": time, "search_radius_m": 100.0,
            "physical_nearest": None if distance is None else
            {"distance_m": distance, "heading_deg": heading, "road_id": 1},
            "distance_m": selected, "road_id": None if selected is None else 2,
            "eligible": eligible, "reason": "eligible" if eligible else "withheld"}


class MembershipDiagnosticTests(unittest.TestCase):
    def test_hand_computed_ties_gaps_windows_and_overlapping_review_intervals(self):
        rows = [row(0, 20, 30, 20), row(0.5, 20.1, 30, 20.1),
                row(1, 20.1, 31, 20.1), row(1.501, 51, 31, 51),
                row(2.001, 10, 0, 10 + 5e-8), row(2.501, 10, 0, 15),
                row(3.001, None, None, None, False)]
        result = membership_diagnostics("fixture", rows, GRAPH, [(0.5, 1.501), (2.001, 2.501)])
        self.assertEqual(result["true_membership"], "unknown")
        self.assertEqual(result["source_gaps_over_0_5s"], 1)
        self.assertEqual({key: value["rows"] for key, value in result["regions"].items()},
                         {"all": 7, "outside_windows": 4, "window_1": 2, "window_2": 1})
        counts = result["regions"]["all"]
        self.assertEqual(counts["nearest_missing_censored"], 1)
        # Tied nearest distances remain eligible even when the chosen way ID differs.
        self.assertEqual(counts["secondary_eligible"], 5)
        self.assertEqual(counts["diagnostic_rows"],
                         {"eligible_nearest_distance_disagreement": 1, "nearest_heading_mismatch": 2,
                          "nearest_distance_over_20m": 3, "secondary_distance_over_50m": 1})
        expected = {"eligible_nearest_distance_disagreement": [(5, 5, 1)],
                    "nearest_heading_mismatch": [(2, 2, 1), (3, 3, 1)],
                    "nearest_distance_over_20m": [(1, 2, 2), (3, 3, 1)],
                    "secondary_distance_over_50m": [(3, 3, 1)]}
        for reason, wanted in expected.items():
            intervals = [x for x in result["review_intervals"] if x["reason_flags"] == [reason]]
            self.assertEqual([(x["first_row"], x["last_row"], x["sample_count"]) for x in intervals], wanted)
            self.assertEqual(sum(x["sample_count"] for x in intervals), counts["diagnostic_rows"][reason])
            for interval in intervals:
                self.assertEqual(interval["true_membership"], "unknown")
                self.assertEqual(interval["sample_count"], interval["last_row"] - interval["first_row"] + 1)
                self.assertEqual(interval["first_t_s"], rows[interval["first_row"]]["t_s"])
                self.assertEqual(interval["last_t_s"], rows[interval["last_row"]]["t_s"])

    def test_distance_band_endpoints_and_censoring_preserve_the_denominator(self):
        rows = [row(index * 0.1, distance, None, distance, False)
                for index, distance in enumerate((6, 20, 50, 100, None))]
        result = membership_diagnostics("fixture", rows, GRAPH, [])
        counts = result["regions"]["all"]
        self.assertEqual(counts["rows"], 5)
        self.assertEqual(counts["nearest_distance_bands_m"],
                         {"[0,6]": 1, "(6,20]": 1, "(20,50]": 1, "(50,100]": 1})
        self.assertEqual(counts["nearest_distance_at_most_m"], {"6": 1, "20": 2, "50": 3, "100": 4})
        self.assertEqual(counts["nearest_missing_censored"], 1)
        self.assertEqual(counts["nearest_heading_unavailable"], 5)
        self.assertEqual(counts["secondary_eligible"], 0)
        self.assertEqual(result["true_membership"], "unknown")

    def test_overlapping_windows_and_nonmonotonic_or_invalid_geometry_fail(self):
        valid = [row(0, 2, 0, 2), row(0.1, 2, 0, 2)]
        for windows in ([(0, 1), (0.5, 2)], [(1, 0)], [(0, float("inf"))]):
            with self.subTest(windows=windows):
                with self.assertRaises(ValueError):
                    membership_diagnostics("fixture", valid, GRAPH, windows)
        invalid_rows = [valid[::-1], [valid[0], dict(valid[1], t_s=0)],
                        [dict(valid[0], search_radius_m=50)], [row(0, -1, 0, 2)]]
        for rows in invalid_rows:
            with self.subTest(rows=rows):
                with self.assertRaises(ValueError):
                    membership_diagnostics("fixture", rows, GRAPH, [])

    def test_map_tags_are_counted_per_source_way_without_imputing_missing_values(self):
        first = {"source_way_id": 1, "width_source": "assumed", "layer": None}
        graph = {"edges": [first, dict(first),
                           {"source_way_id": 2, "width_source": "tag", "layer": 1}]}
        source = {"elements": [{"type": "way", "id": 1, "tags": {"covered": "yes"}},
                               {"type": "way", "id": 2, "tags": {"width": "8", "layer": "1"},
                                "version": 3, "timestamp": "2026-01-01T00:00:00Z"}]}
        result = map_source_support(graph, source)
        self.assertEqual(result["accepted_source_ways"], 2)
        self.assertEqual(result["width_sources"], {"assumed": 1, "tag": 1})
        self.assertEqual(result["null_layer_ways"], 1)
        self.assertEqual(result["tag_value_counts"]["level"], {})
        self.assertEqual(result["tag_value_counts"]["covered"], {"yes": 1})
        self.assertEqual(result["ways_with_feature_timestamp"], 1)
        with self.assertRaises(ValueError):
            map_source_support(graph, {"elements": source["elements"][:1]})


if __name__ == "__main__":
    unittest.main()
