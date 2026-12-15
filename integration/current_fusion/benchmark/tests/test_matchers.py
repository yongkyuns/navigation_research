"""Behavioral checks against the installed, pinned Leuven engine."""

import copy
import json
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from matchers import MatcherConfig, _build_map, match_trace, vertex_density_diagnostic


def edge(identity, points, start=None, end=None, successors=()):
    return {"id": identity, "points_enu_m": points, "successors": list(successors),
            "start_node_id": start if start is not None else identity+"-start",
            "end_node_id": end if end is not None else identity+"-end"}


def observations(points):
    return [{"epoch_s": float(i), "available_s": i+0.25, "position_en_m": p}
            for i, p in enumerate(points)]


class LeuvenComparisonTests(unittest.TestCase):
    def setUp(self):
        self.parallel = {"edges": [edge("lower", [[0, 0], [100, 0]]),
                                   edge("upper", [[0, 10], [100, 10]])]}
        self.trace = observations([[10, 5], [20, 5], [30, 0], [40, 0], [50, 0]])

    def test_causal_prefixes_and_changed_suffixes_preserve_published_rows(self):
        full = match_trace(self.parallel, self.trace)
        self.assertEqual(full["version"], "1.1.4")
        for stop in range(1, len(self.trace)+1):
            prefix = match_trace(self.parallel, self.trace[:stop])
            self.assertEqual(full["rows"][:stop], prefix["rows"])
        changed = copy.deepcopy(self.trace)
        for point in changed[2:]:
            point["position_en_m"][1] = 10
        other = match_trace(self.parallel, changed)
        self.assertEqual(full["rows"][:2], other["rows"][:2])
        self.assertEqual(full["rows"][-1]["road_edge_id"], "lower")
        self.assertEqual(other["rows"][-1]["road_edge_id"], "upper")
        self.assertTrue(all(r["published_s"] == r["available_s"] for r in full["rows"]))

    def test_batch_uses_future_evidence_and_reports_the_delay(self):
        causal = match_trace(self.parallel, self.trace)
        batch = match_trace(self.parallel, self.trace, mode="leuven_offline")
        self.assertEqual(causal["rows"][0]["status"], "ambiguous")
        self.assertEqual({r["road_edge_id"] for r in batch["rows"]}, {"lower"})
        self.assertTrue(all(r["published_s"] == self.trace[-1]["available_s"] for r in batch["rows"]))
        self.assertTrue(all(r["log_score_gap"] is None for r in batch["rows"]))
        changed = copy.deepcopy(self.trace)
        for point in changed[2:]:
            point["position_en_m"][1] = 10
        other = match_trace(self.parallel, changed, mode="leuven_offline")
        self.assertEqual(other["rows"][0]["road_edge_id"], "upper")

    def test_long_segment_is_found_with_both_endpoints_outside_query(self):
        graph = {"edges": [edge("long", [[0, 0], [1000, 0]])]}
        result = match_trace(graph, observations([[250, 1]]), config=MatcherConfig(max_dist_m=5))
        self.assertEqual(result["rows"][0]["road_edge_id"], "long")

    def test_parallel_arcs_are_not_overwritten_and_ties_are_visible(self):
        graph = {"edges": [edge("a", [[0, 0], [100, 0]], 1, 2),
                           edge("b", [[0, 0], [100, 0]], 1, 2)]}
        result = match_trace(graph, observations([[25, 0]]), config=MatcherConfig(max_lattice_width=1))
        row = result["rows"][0]
        self.assertEqual({c["road_edge_id"] for c in row["candidates"]}, {"a", "b"})
        self.assertIsNone(row["road_edge_id"])
        self.assertEqual(row["status"], "ambiguous")
        self.assertGreater(row["frontier_states"], 1)
        self.assertNotIn("probability", row["candidates"][0])
        self.assertEqual(result["graph"]["inserted_midpoints"], 2)

    def test_only_duplicate_directed_arcs_receive_midpoints(self):
        graph = {"edges": [edge("forward", [[0, 0], [100, 0]], 1, 2),
                           edge("reverse", [[100, 0], [0, 0]], 2, 1)]}
        mapped = _build_map(graph)
        self.assertEqual(mapped.inserted_midpoints, 0)
        self.assertEqual(len(mapped.owners), 2)
        for pair in mapped.owners:
            self.assertEqual(mapped.edges_nbrto(pair), [])
        graph["edges"].append(edge("duplicate_forward", [[0, 0], [100, 0]], 1, 2))
        mapped = _build_map(graph)
        self.assertEqual(mapped.inserted_midpoints, 2)
        self.assertEqual(len(mapped.owners), 5)
        for pair, identity in mapped.owners.items():
            self.assertTrue(all(mapped.owners[n[0], n[2]] == identity for n in mapped.edges_nbrto(pair)))

    def test_vertex_density_counterexample_remains_visible(self):
        diagnostic = vertex_density_diagnostic()
        self.assertEqual(diagnostic["engine_version"], "1.1.4")
        sparse, dense = diagnostic["cases"]
        for mode in ("leuven_causal", "leuven_offline"):
            self.assertEqual(sparse["runs"][mode]["rows"][-1]["road_edge_id"], "lower")
            self.assertEqual(dense["runs"][mode]["rows"][-1]["road_edge_id"], "upper")
            self.assertEqual(sparse["runs"][mode]["settings"], dense["runs"][mode]["settings"])
            self.assertEqual(sparse["runs"][mode]["graph"]["inserted_midpoints"], 0)
            self.assertEqual(dense["runs"][mode]["graph"]["inserted_midpoints"], 0)

    def test_successors_are_enforced_even_at_a_shared_junction(self):
        graph = {"edges": [edge("a", [[0, 0], [20, 0]], 1, 2),
                           edge("b", [[20, 0], [40, 0]], 2, 3)]}
        config = MatcherConfig(max_dist_m=3)
        trace = observations([[2, 0], [10, 0], [19, 0], [25, 0]])
        disconnected = match_trace(graph, trace, config=config)
        self.assertEqual(disconnected["rows"][-1]["status"], "unsupported")
        graph["edges"][0]["successors"] = ["b"]
        connected = match_trace(graph, trace, config=config)
        self.assertEqual(connected["rows"][-1]["road_edge_id"], "b")

    def test_geometry_crossing_does_not_create_a_junction(self):
        graph = {"edges": [edge("bridge", [[-20, 0], [20, 0]], 1, 2),
                           edge("under", [[0, -20], [0, 20]], 3, 4)]}
        mapped = _build_map(graph)
        for pair, identity in mapped.owners.items():
            neighbors = mapped.edges_nbrto(pair)
            self.assertTrue(all(mapped.owners[n[0], n[2]] == identity for n in neighbors))

    def test_unsupported_epochs_are_retained_before_causal_recovery(self):
        graph = {"edges": [edge("road", [[0, 0], [100, 0]])]}
        result = match_trace(graph, observations([[10, 0], [1000, 1000], [30, 0]]))
        self.assertEqual([r["status"] for r in result["rows"]], ["matched", "unsupported", "matched"])
        self.assertEqual(result["resets"], [{"index": 2, "reason": "unsupported"}])

    def test_storage_limit_is_visible_and_preserves_every_epoch(self):
        result = match_trace(self.parallel, self.trace, config=MatcherConfig(max_retained_states=1))
        self.assertEqual(len(result["rows"]), len(self.trace))
        self.assertTrue(all(r["status"] == "resource_limit" for r in result["rows"]))
        self.assertTrue(all(r["road_edge_id"] is None for r in result["rows"]))
        self.assertGreater(result["peak_retained_states"], 1)

    def test_causal_history_resets_are_explicit_and_prefix_invariant(self):
        config = MatcherConfig(max_history=2)
        result = match_trace(self.parallel, self.trace, config=config)
        self.assertEqual([r["index"] for r in result["resets"] if r["reason"] == "causal_history_limit"], [2, 4])
        prefix = match_trace(self.parallel, self.trace[:3], config=config)
        self.assertEqual(result["rows"][:3], prefix["rows"])

    def test_invalid_times_and_coordinates_are_rejected(self):
        for key, value in [("epoch_s", float("nan")), ("available_s", -1),
                           ("position_en_m", [float("inf"), 0])]:
            bad = copy.deepcopy(self.trace)
            bad[0][key] = value
            with self.subTest(key=key), self.assertRaises(ValueError):
                match_trace(self.parallel, bad)
        for field in ["epoch_s", "available_s"]:
            bad = copy.deepcopy(self.trace)
            bad[2][field] = bad[0][field]
            with self.subTest(field=field), self.assertRaises(ValueError):
                match_trace(self.parallel, bad)

    def test_bad_successor_and_graph_identity_are_rejected(self):
        graph = copy.deepcopy(self.parallel)
        graph["edges"][0]["successors"] = ["missing"]
        with self.assertRaises(ValueError):
            match_trace(graph, self.trace)
        graph["edges"][1]["id"] = graph["edges"][0]["id"]
        with self.assertRaises(ValueError):
            match_trace(graph, self.trace)

    def test_source_inputs_are_unchanged_and_result_is_finite_json(self):
        before = json.dumps([self.parallel, self.trace], sort_keys=True)
        for mode in ["leuven_causal", "leuven_offline"]:
            result = match_trace(self.parallel, self.trace, mode=mode)
            json.dumps(result, allow_nan=False)
        self.assertEqual(before, json.dumps([self.parallel, self.trace], sort_keys=True))


if __name__ == "__main__":
    unittest.main()
