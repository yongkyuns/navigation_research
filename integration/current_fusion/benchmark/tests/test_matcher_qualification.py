"""Matcher failure evidence must survive failed benchmark qualification."""

import copy
import json
import math
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
import run as benchmark
from leuvenmapmatching.matcher.distance import DistanceMatcher
from matchers import match_trace


def result_for(observations, status="matched", engine="injected-test-engine"):
    return {"engine": engine, "rows": [
        {"epoch_s": row["epoch_s"], "available_s": row["available_s"],
         "published_s": row["available_s"], "status": status,
         "road_edge_id": "road" if status == "matched" else None,
         "reason": "injected deterministic exception" if status == "engine_failure" else None}
        for row in observations
    ]}


class MatcherQualificationTests(unittest.TestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory(prefix="road-matcher-qualification-")
        self.addCleanup(temporary.cleanup)
        self.home = Path(temporary.name)
        self.graph = {"edges": [{"id": "road", "start_node_id": 1, "end_node_id": 2,
                                  "points_enu_m": [[0, 0], [100, 0]], "successors": []}]}
        self.observations = [
            {"epoch_s": float(i), "available_s": i + 0.25, "position_en_m": [10 * (i + 1), 0]}
            for i in range(4)
        ]
        self.fixture = {"graph": self.graph, "observations": self.observations,
                        "label_kind": "exact_authored_simulation",
                        "labels": [{"epoch_s": row["epoch_s"], "road_edge_id": "road"}
                                   for row in self.observations]}

    def assert_retained(self, directory, result):
        retained = [json.loads(path.read_text()) for path in directory.rglob("*.json")]
        self.assertIn(result, retained, "The complete failed result must be written before rejection")

    def test_deterministic_actual_engine_exceptions_cannot_qualify(self):
        with patch.object(DistanceMatcher, "match", side_effect=RuntimeError("injected engine failure")):
            for mode in ("leuven_causal", "leuven_offline"):
                with self.subTest(mode=mode):
                    result = match_trace(self.graph, self.observations, mode=mode)
                    self.assertTrue(all(row["status"] == "engine_failure" for row in result["rows"]))
                    self.assertTrue(all("injected engine failure" in row["reason"] for row in result["rows"]))
                    if mode == "leuven_causal":
                        prefix = match_trace(self.graph, self.observations[:2], mode=mode)
                        # Identical failure rows are prefix-invariant but do not qualify.
                        self.assertEqual(result["rows"][:2], prefix["rows"])
                    path = self.home / f"{mode}.json"
                    with self.assertRaises(ValueError):
                        benchmark.retain_matcher_result(result, path, self.observations)
                    self.assertEqual(json.loads(path.read_text()), result)

    def test_legitimate_withholding_and_resource_limits_remain_measured(self):
        result = result_for(self.observations)
        for row, status in zip(result["rows"], ("unsupported", "ambiguous", "resource_limit", "matched")):
            row["status"] = status
            if status != "matched":
                row["road_edge_id"] = None
        path = self.home / "measured-outcomes.json"
        benchmark.retain_matcher_result(result, path, self.observations)
        self.assertEqual(json.loads(path.read_text()), result)
        scores = benchmark.association_score(result["rows"], self.fixture["labels"])
        self.assertEqual(scores["rows"], 4)
        self.assertEqual(scores["withheld"], 3)
        self.assertEqual(scores["correct"], 1)

    def test_missing_duplicate_or_out_of_order_rows_are_retained_and_rejected(self):
        original = result_for(self.observations)
        for name, indices in (("missing", [0, 2, 3]), ("duplicate", [0, 0, 2, 3]),
                              ("reordered", [1, 0, 2, 3]), ("extra", [0, 1, 2, 3, 3])):
            with self.subTest(failure=name):
                result = {**original, "rows": [copy.deepcopy(original["rows"][i]) for i in indices]}
                path = self.home / f"{name}.json"
                with self.assertRaises(ValueError):
                    benchmark.retain_matcher_result(result, path, self.observations)
                self.assertEqual(json.loads(path.read_text()), result)

    def test_native_json_epoch_round_trip_accepts_at_most_two_ulps(self):
        epoch = 122.51538953852653
        decoded = 122.51538953852652
        self.assertEqual(epoch - decoded, math.ulp(epoch))
        observations = [{**self.observations[0], "epoch_s": epoch, "available_s": epoch + 0.25}]
        original = copy.deepcopy(observations)
        two_ulps_lower = math.nextafter(decoded, -math.inf)
        for index, output_epoch in enumerate((decoded, two_ulps_lower)):
            with self.subTest(output_epoch=output_epoch):
                result = result_for(observations)
                result["rows"][0]["epoch_s"] = output_epoch
                path = self.home / f"native-round-trip-{index}.json"
                benchmark.retain_matcher_result(result, path, observations)
                # Validation must preserve both representations, not normalize them.
                self.assertEqual(json.loads(path.read_text()), result)
                self.assertEqual(result["rows"][0]["epoch_s"], output_epoch)
                self.assertEqual(observations, original)

    def test_epoch_shifts_beyond_representation_tolerance_are_retained_and_rejected(self):
        epoch = 122.51538953852653
        observations = [{**self.observations[0], "epoch_s": epoch, "available_s": epoch + 0.25}]
        three_ulps_lower = epoch
        for _ in range(3):
            three_ulps_lower = math.nextafter(three_ulps_lower, -math.inf)
        for index, output_epoch in enumerate((epoch + 1e-6, three_ulps_lower)):
            with self.subTest(output_epoch=output_epoch):
                result = result_for(observations)
                result["rows"][0]["epoch_s"] = output_epoch
                path = self.home / f"changed-epoch-{index}.json"
                with self.assertRaises(ValueError):
                    benchmark.retain_matcher_result(result, path, observations)
                self.assertEqual(json.loads(path.read_text()), result)

    def test_nonfinite_input_and_output_epochs_are_rejected(self):
        for location in ("input", "output"):
            for index, value in enumerate((math.nan, math.inf, -math.inf)):
                with self.subTest(location=location, value=value):
                    observations = copy.deepcopy(self.observations)
                    result = result_for(observations)
                    rows = observations if location == "input" else result["rows"]
                    rows[1]["epoch_s"] = value
                    path = self.home / f"nonfinite-{location}-{index}.json"
                    with self.assertRaises(ValueError):
                        benchmark.retain_matcher_result(result, path, observations)
                    if location == "input":
                        self.assertEqual(json.loads(path.read_text()), result)

    def test_every_association_execution_rejects_and_retains_engine_failure(self):
        stages = [(engine, stage) for engine in ("current_native", "leuven_causal")
                  for stage in ("full", "prefix", "changed")]
        stages.append(("leuven_offline", "full"))
        for index, target in enumerate(stages):
            with self.subTest(engine=target[0], stage=target[1]):
                failed = []

                def emit(engine, observations):
                    stage = ("prefix" if len(observations) < len(self.observations) else
                             "changed" if any(row["position_en_m"] == [5000.0, -5000.0]
                                              for row in observations) else "full")
                    result = result_for(observations, "engine_failure" if (engine, stage) == target
                                        else "matched", engine=f"injected-test/{engine}")
                    if (engine, stage) == target:
                        failed.append(result)
                    return result

                def native(binary, graph, observations, path):
                    return emit("current_native", observations)

                def leuven(graph, observations, mode="leuven_causal"):
                    return emit(mode, observations)

                output = self.home / f"association-{index}"
                with patch.object(benchmark, "worlds", return_value=["test-case"]), \
                        patch.object(benchmark, "make_fixture", return_value=self.fixture), \
                        patch.object(benchmark, "native_matcher", side_effect=native), \
                        patch.object(benchmark, "match_trace", side_effect=leuven):
                    with self.assertRaises(ValueError):
                        benchmark.run_associations(Path("unused-native-probe"), output)
                self.assertEqual(len(failed), 1)
                self.assert_retained(output, failed[0])

    def test_recorded_comparisons_reject_and_retain_engine_failure(self):
        for target in ("current_native", "leuven_causal", "leuven_offline"):
            with self.subTest(engine=target):
                failed = result_for(self.observations, "engine_failure", engine=f"injected-test/{target}")

                def emit(engine):
                    return failed if engine == target else result_for(self.observations)

                output = self.home / f"recorded-{target}"
                output.mkdir()
                with patch.object(benchmark, "trace_observations", return_value=self.observations), \
                        patch.object(benchmark, "native_matcher", side_effect=lambda *args: emit("current_native")), \
                        patch.object(benchmark, "match_trace", side_effect=lambda graph, observations, mode: emit(mode)):
                    with self.assertRaises(ValueError):
                        benchmark.compare_recorded_matchers(Path("unused-native-probe"), {}, self.graph, output)
                self.assert_retained(output, failed)


if __name__ == "__main__":
    unittest.main()
