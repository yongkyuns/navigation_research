"""Failure injection for benchmark qualification, without native builds.

Only the native replay boundary is substituted. The recorded-case, prefix,
provenance, and coverage control flows run against small temporary artifacts.
"""

from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
import run as benchmark


def replay_fixture(times=(1.0, 2.0, 3.0, 4.0, 5.0)):
    state = [6378137.0] + [0.0] * 22
    epochs, associations = [], []
    for epoch in times:
        published = epoch + 0.1
        epochs.append({
            "epoch_s": epoch, "published_at_s": published,
            "baseline_state": state[:], "assisted_state": state[:],
            "assisted_published_at_s": published,
            "baseline_reference_error_m": 0.0, "assisted_reference_error_m": 0.0,
        })
        associations.append({
            "epoch_s": epoch, "published_at_s": published,
            "requested_at_s": published, "assisted_published_at_s": published,
            "baseline_position_enu_m": [0.0, 0.0],
            "baseline_position_covariance_enu_m2": [[1.0, 0.0], [0.0, 1.0]],
            "assisted_position_enu_m": [0.0, 0.0],
            "assisted_position_covariance_enu_m2": [[1.0, 0.0], [0.0, 1.0]],
            "assisted_covariance_error": None, "update": None,
        })
    return {"epochs": epochs, "associations": associations, "benchmark": {},
            "association_failure": None, "assisted_failure": None}


def inject_failure(result, kind, index=1):
    if kind == "association_failure":
        result[kind] = "injected shadow failure"
    elif kind == "assisted_failure":
        result[kind] = {"stage": "input", "reason": "injected navigation failure"}
    elif kind == "covariance_error":
        result["associations"][index]["assisted_covariance_error"] = "injected covariance failure"
        result["associations"][index]["assisted_position_covariance_enu_m2"] = None
    elif kind in ("assisted_position_enu_m", "assisted_position_covariance_enu_m2"):
        result["associations"][index][kind] = None
    elif kind == "assisted_state":
        result["epochs"][index][kind] = None
    else:
        raise AssertionError(f"Unknown fixture failure: {kind}")


class QualificationTests(unittest.TestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory(prefix="road-qualification-")
        self.addCleanup(temporary.cleanup)
        self.home = Path(temporary.name)
        self.inputs = self.home / "inputs"
        self.inputs.mkdir()
        self.graph = {"origin_lla_deg_m": [0.0, 0.0, 0.0]}
        self.graph_path = self.home / "graph.json"
        benchmark.write_json(self.graph_path, self.graph)
        (self.inputs / "gnss.csv").write_text("t_s,lat_deg\n1,0\n2,0\n3,0\n4,0\n5,0\n")
        reference = self.inputs / "reference_position.csv"
        reference.write_text("t_s,lat_deg,lon_deg,height_m,vn_mps,ve_mps,vd_mps\n"
                             + "".join(f"{t},0,0,0,0,0,0\n" for t in (1, 2, 3, 4, 5)))
        benchmark.write_json(self.home / "labels.json", {
            "sources": {"graph_sha256": benchmark.digest(self.graph_path),
                        "reference_sha256": benchmark.digest(reference)},
            "known_roads": [],
        })
        self.case = {"name": "failure-injection", "labels": "labels.json",
                     "mask_s": [2.0, 5.0], "until_s": 6.0,
                     "max_navigation_gap_s": 1.01}
        self.output_index = 0

    def output(self):
        self.output_index += 1
        return self.home / f"run-{self.output_index}"

    def stub_replay(self, mutate=None, target=None, command_failure=False):
        def replay(binary, inputs, graph, sidecar, mode, prefix):
            result = replay_fixture()
            until = sidecar["until_s"]
            result["epochs"] = [e for e in result["epochs"] if e["published_at_s"] <= until]
            result["associations"] = [a for a in result["associations"] if a["published_at_s"] <= until]
            if mode == "none":
                result["associations"] = []
                for epoch in result["epochs"]:
                    epoch["assisted_state"] = None
                    epoch["assisted_published_at_s"] = None
                    epoch["assisted_reference_error_m"] = None
            if target is None or prefix.name == target:
                if command_failure:
                    return None, {"returncode": 1, "failure": "injected command failure"}
                if mutate is not None:
                    mutate(result)
            export = prefix.with_suffix(".json")
            benchmark.write_json(export, result)
            return result, {"returncode": 0, "exports": {".json": benchmark.archive_export(export)}}
        return replay

    def recorded(self, stub):
        with patch.object(benchmark, "ROOT", self.home), patch.object(benchmark, "replay", side_effect=stub):
            return benchmark.recorded_case(Path("unused"), self.graph_path, self.graph,
                                           self.inputs, self.case, self.output())

    def prefixes(self, stub):
        with patch.object(benchmark, "replay", side_effect=stub):
            return benchmark.check_replay_prefixes(Path("unused"), self.inputs,
                                                   self.graph_path, self.case, self.output())

    def test_complete_recorded_and_published_evidence_qualifies(self):
        record = self.recorded(self.stub_replay())
        self.assertTrue(record["qualification_passed"])
        self.assertTrue(all(row["success"] for row in record["arms"].values()))
        self.assertTrue(all(row["window"]["eligibility"]["eligible"] for row in record["arms"].values()))
        for arm in ("current_all", "known_all"):
            coverage = record["arms"][arm]["window"]["horizontal_coverage_diagnostic"]["assisted"]
            self.assertEqual(coverage["samples"], 3)
            self.assertEqual(coverage["missing"], 0)
        prefix = self.prefixes(self.stub_replay())
        self.assertEqual(len(prefix["checks"]), 2)
        self.assertEqual([c["published_assisted_epochs"] for c in prefix["checks"]], [1, 3])

    def test_recorded_native_failures_do_not_qualify_or_abort_following_arms(self):
        failures = ("association_failure", "assisted_failure", "covariance_error",
                    "assisted_position_enu_m", "assisted_position_covariance_enu_m2", "assisted_state")
        for kind in failures:
            with self.subTest(failure=kind):
                record = self.recorded(self.stub_replay(lambda result: inject_failure(result, kind),
                                                        target="current_all"))
                self.assertFalse(record["qualification_passed"])
                self.assertFalse(record["arms"]["current_all"]["success"])
                self.assertTrue(record["arms"]["known_outage"]["success"])
                if kind != "assisted_state":
                    self.assertTrue(record["arms"]["current_all"]["failure_reasons"])

    def test_recorded_command_failure_is_retained(self):
        record = self.recorded(self.stub_replay(target="known_all", command_failure=True))
        self.assertFalse(record["qualification_passed"])
        self.assertFalse(record["arms"]["known_all"]["success"])
        self.assertEqual(record["arms"]["known_all"]["command"]["returncode"], 1)
        self.assertTrue(record["arms"]["known_outage"]["success"])

    def test_covariance_failure_outside_scoring_window_still_disqualifies(self):
        record = self.recorded(self.stub_replay(lambda result: inject_failure(result, "covariance_error", 0),
                                                target="known_all"))
        row = record["arms"]["known_all"]
        self.assertEqual(row["window"]["horizontal_coverage_diagnostic"]["assisted"]["missing"], 0)
        self.assertFalse(record["qualification_passed"])
        self.assertFalse(row["success"])
        self.assertTrue(any("covariance" in reason for reason in row["failure_reasons"]))

    def test_empty_scoring_window_or_reference_does_not_qualify(self):
        def empty_window(result):
            result["epochs"] = [result["epochs"][0]]
            result["associations"] = result["associations"][:1]

        def missing_reference(result):
            for epoch in result["epochs"]:
                epoch["baseline_reference_error_m"] = None
                epoch["assisted_reference_error_m"] = None

        for mutate in (empty_window, missing_reference):
            with self.subTest(failure=mutate.__name__):
                record = self.recorded(self.stub_replay(mutate))
                self.assertFalse(record["qualification_passed"])
                self.assertFalse(any(row["success"] for row in record["arms"].values()))

    def test_initialization_at_or_after_outage_start_does_not_qualify(self):
        for first_epoch in (2.0, 3.0):
            def late_initialization(result):
                for key in ("epochs", "associations"):
                    result[key] = [row for row in result[key] if row["epoch_s"] >= first_epoch]

            with self.subTest(first_epoch=first_epoch):
                record = self.recorded(self.stub_replay(late_initialization))
                self.assertFalse(record["qualification_passed"])
                self.assertFalse(any(row["success"] for row in record["arms"].values()))
                self.assertGreater(record["arms"]["current_all"]["window"]["navigation_epochs"], 0)
                eligibility = record["arms"]["current_all"]["window"]["eligibility"]
                self.assertFalse(eligibility["eligible"])
                self.assertEqual(eligibility["initialization_epoch_s"], first_epoch)
                self.assertIn("navigation did not initialize before the outage", eligibility["failure_reasons"])

    def test_initialization_published_at_or_after_outage_start_does_not_qualify(self):
        for publication in (2.0, 2.1):
            def delayed_publication(result):
                first = result["epochs"][0]
                first["published_at_s"] = publication
                if first["assisted_published_at_s"] is not None:
                    first["assisted_published_at_s"] = publication
                if result["associations"]:
                    for key in ("published_at_s", "requested_at_s", "assisted_published_at_s"):
                        result["associations"][0][key] = publication

            with self.subTest(first_publication=publication):
                record = self.recorded(self.stub_replay(delayed_publication))
                self.assertFalse(record["qualification_passed"])
                self.assertFalse(any(row["success"] for row in record["arms"].values()))
                eligibility = record["arms"]["current_all"]["window"]["eligibility"]
                self.assertFalse(eligibility["eligible"])
                self.assertLess(eligibility["initialization_epoch_s"], self.case["mask_s"][0])
                self.assertEqual(eligibility["initialization_published_at_s"], publication)
                self.assertTrue(any("publish" in reason for reason in eligibility["failure_reasons"]))

    def test_truncated_outage_end_does_not_qualify(self):
        def truncated_end(result):
            for key in ("epochs", "associations"):
                result[key] = [row for row in result[key] if row["epoch_s"] < 4.0]

        record = self.recorded(self.stub_replay(truncated_end))
        self.assertFalse(record["qualification_passed"])
        self.assertFalse(any(row["success"] for row in record["arms"].values()))
        self.assertEqual(record["arms"]["current_all"]["window"]["navigation_epochs"], 2)
        eligibility = record["arms"]["current_all"]["window"]["eligibility"]
        self.assertEqual(eligibility["last_scored_epoch_s"], 3.0)
        self.assertIn("navigation does not cover both outage boundaries", eligibility["failure_reasons"])

    def test_missing_start_of_outage_does_not_qualify(self):
        def missing_start(result):
            for key in ("epochs", "associations"):
                result[key] = [row for row in result[key] if row["epoch_s"] not in (2.0, 3.0)]

        record = self.recorded(self.stub_replay(missing_start))
        self.assertFalse(record["qualification_passed"])
        self.assertFalse(any(row["success"] for row in record["arms"].values()))
        self.assertEqual(record["arms"]["current_all"]["window"]["navigation_epochs"], 1)
        eligibility = record["arms"]["current_all"]["window"]["eligibility"]
        self.assertEqual(eligibility["first_scored_epoch_s"], 4.0)
        self.assertIn("navigation does not cover both outage boundaries", eligibility["failure_reasons"])

    def test_internal_navigation_gap_does_not_qualify(self):
        def internal_gap(result):
            for key in ("epochs", "associations"):
                result[key] = [row for row in result[key] if row["epoch_s"] != 3.0]

        record = self.recorded(self.stub_replay(internal_gap))
        self.assertFalse(record["qualification_passed"])
        self.assertFalse(any(row["success"] for row in record["arms"].values()))
        # Both window boundaries remain covered; only the interior is missing.
        self.assertEqual(record["arms"]["current_all"]["window"]["navigation_epochs"], 2)
        eligibility = record["arms"]["current_all"]["window"]["eligibility"]
        self.assertAlmostEqual(eligibility["maximum_internal_gap_s"], 2.0)
        self.assertEqual(eligibility["failure_reasons"],
                         ["navigation has a nonmonotonic or excessive internal outage gap"])

    def test_partial_baseline_reference_coverage_does_not_qualify(self):
        def partial_reference(result):
            result["epochs"][2]["baseline_reference_error_m"] = None

        record = self.recorded(self.stub_replay(partial_reference))
        self.assertFalse(record["qualification_passed"])
        self.assertFalse(any(row["success"] for row in record["arms"].values()))
        window = record["arms"]["current_all"]["window"]
        self.assertEqual((window["baseline_reference_epochs"], window["navigation_epochs"]), (2, 3))
        self.assertAlmostEqual(window["eligibility"]["baseline_reference_fraction"], 2/3)
        self.assertIn("reference unavailable for some baseline outage epochs", window["eligibility"]["failure_reasons"])

    def test_partial_paired_reference_coverage_disqualifies_aided_arms(self):
        def partial_reference(result):
            result["epochs"][2]["assisted_reference_error_m"] = None

        record = self.recorded(self.stub_replay(partial_reference))
        self.assertFalse(record["qualification_passed"])
        self.assertTrue(record["arms"]["none"]["success"])
        self.assertFalse(any(row["success"] for name, row in record["arms"].items() if name != "none"))
        window = record["arms"]["current_all"]["window"]
        self.assertEqual((window["baseline_reference_epochs"], window["paired_reference_epochs"],
                          window["navigation_epochs"]), (3, 2, 3))
        self.assertEqual(window["eligibility"]["baseline_reference_fraction"], 1.0)
        self.assertAlmostEqual(window["eligibility"]["paired_reference_fraction"], 2/3)
        self.assertEqual(window["eligibility"]["failure_reasons"],
                         ["paired reference unavailable for some aided outage epochs"])

    def test_epoch_inside_outage_published_at_or_after_end_is_excluded(self):
        reference = benchmark.reference_series(
            benchmark.load_reference(self.inputs / "reference_position.csv"), self.graph)
        for publication in (5.0, 5.1):
            with self.subTest(publication=publication):
                result = replay_fixture()
                epoch, association = result["epochs"][3], result["associations"][3]
                for arm in ("baseline", "assisted"):
                    epoch[f"{arm}_state"][1] = 9.0
                    epoch[f"{arm}_reference_error_m"] = 9.0
                    association[f"{arm}_position_enu_m"] = [9.0, 0.0]
                epoch["published_at_s"] = epoch["assisted_published_at_s"] = publication
                for key in ("published_at_s", "requested_at_s", "assisted_published_at_s"):
                    association[key] = publication
                association["update"] = {"status": "Applied"}
                metrics = benchmark.window_metrics(result, self.case["mask_s"], self.graph, reference)
                self.assertEqual(metrics["navigation_epochs"], 2)
                self.assertEqual(metrics["paired_reference_epochs"], 2)
                self.assertEqual(metrics["request_epochs"], 2)
                self.assertEqual(metrics["actual_applied_factors"], 0)
                self.assertEqual(metrics["paired_endpoint_time"]["epoch_s"], 3.0)
                self.assertEqual(metrics["paired_endpoint_time"]["baseline_published_at_s"], 3.1)
                for arm in ("baseline", "assisted"):
                    self.assertEqual(metrics["reference_errors_m"][arm]["rmse"], 0.0)
                    self.assertEqual(metrics["reference_errors_m"][f"paired_endpoint_{arm}_m"], 0.0)
                    coverage = metrics["horizontal_coverage_diagnostic"][arm]
                    self.assertEqual(coverage["samples"], 2)
                    self.assertEqual(coverage["fraction_in_gaussian_95pct_ellipse"], 1.0)

    def test_epoch_before_outage_published_inside_is_scored_at_physical_epoch(self):
        reference = benchmark.reference_series(
            benchmark.load_reference(self.inputs / "reference_position.csv"), self.graph)
        for publication in (2.0, 2.05):
            with self.subTest(publication=publication):
                result = replay_fixture()
                epoch, association = result["epochs"][0], result["associations"][0]
                for arm in ("baseline", "assisted"):
                    epoch[f"{arm}_state"][1] = 9.0
                    epoch[f"{arm}_reference_error_m"] = 9.0
                    association[f"{arm}_position_enu_m"] = [9.0, 0.0]
                epoch["published_at_s"] = epoch["assisted_published_at_s"] = publication
                for key in ("published_at_s", "requested_at_s", "assisted_published_at_s"):
                    association[key] = publication
                metrics = benchmark.window_metrics(result, self.case["mask_s"], self.graph, reference)
                self.assertEqual(metrics["navigation_epochs"], 4)
                self.assertEqual(metrics["paired_reference_epochs"], 4)
                self.assertEqual(metrics["request_epochs"], 4)
                self.assertAlmostEqual(metrics["published_state_age_s"]["maximum"], publication - 1.0)
                for arm in ("baseline", "assisted"):
                    self.assertEqual(metrics["reference_errors_m"][arm]["rmse"], 4.5)
                    coverage = metrics["horizontal_coverage_diagnostic"][arm]
                    self.assertEqual(coverage["samples"], 4)
                    self.assertEqual(coverage["missing_reference"], 0)
                    self.assertEqual(coverage["fraction_in_gaussian_95pct_ellipse"], 0.75)

    def test_aided_value_not_published_inside_window_does_not_qualify(self):
        for publication in (None, 5.0, 5.1):
            def delayed_aided_value(result):
                result["epochs"][2]["assisted_published_at_s"] = publication
                result["associations"][2]["assisted_published_at_s"] = publication
                result["associations"][2]["update"] = {"status": "Applied"}

            with self.subTest(aided_publication=publication):
                record = self.recorded(self.stub_replay(delayed_aided_value, target="current_all"))
                self.assertFalse(record["qualification_passed"])
                self.assertFalse(record["arms"]["current_all"]["success"])
                self.assertTrue(record["arms"]["known_outage"]["success"])
                window = record["arms"]["current_all"]["window"]
                self.assertEqual((window["navigation_epochs"], window["paired_reference_epochs"]), (3, 2))
                self.assertEqual(window["request_epochs"], 3)
                self.assertEqual(window["actual_applied_factors"], 0)
                self.assertEqual(window["horizontal_coverage_diagnostic"]["assisted"]["samples"], 2)
                self.assertEqual(window["horizontal_coverage_diagnostic"]["assisted"]["unpublished_estimator"], 1)
                self.assertFalse(window["eligibility"]["eligible"])

    def test_prefix_rejects_native_failure_at_every_comparison_stage(self):
        stages = ("full", "capped-0", "truncated-0", "changed-0",
                  "capped-1", "truncated-1", "changed-1")
        for stage in stages:
            for kind in ("association_failure", "assisted_failure", "command_failure"):
                with self.subTest(stage=stage, failure=kind):
                    stub = self.stub_replay(lambda result: inject_failure(result, kind), target=stage,
                                            command_failure=kind == "command_failure")
                    with self.assertRaises(ValueError):
                        self.prefixes(stub)

    def test_identically_failed_covariance_prefixes_cannot_qualify(self):
        # Mutate every replay identically: prefix equality alone must not pass.
        for kind in ("covariance_error", "assisted_position_enu_m", "assisted_position_covariance_enu_m2"):
            with self.subTest(failure=kind):
                with self.assertRaises(ValueError):
                    self.prefixes(self.stub_replay(lambda result: inject_failure(result, kind, 0)))

    def test_prefix_requires_nonempty_baseline_aided_and_association_evidence(self):
        def no_epochs(result):
            result["epochs"] = []

        def no_associations(result):
            result["associations"] = []

        def no_aided_publication(result):
            for epoch in result["epochs"]:
                epoch["assisted_state"] = None
                epoch["assisted_published_at_s"] = None

        for mutate in (no_epochs, no_associations, no_aided_publication):
            with self.subTest(failure=mutate.__name__):
                with self.assertRaises(ValueError):
                    self.prefixes(self.stub_replay(mutate))

    def test_identically_missing_published_states_cannot_qualify(self):
        def missing_state(result):
            for epoch in result["epochs"]:
                epoch["assisted_state"] = None

        # Publication metadata and valid covariance do not replace a state.
        with self.assertRaises(ValueError):
            self.prefixes(self.stub_replay(missing_state))

    def test_coverage_separates_reference_gaps_from_estimator_failures(self):
        result = replay_fixture((1.0, 2.0, 3.0, 4.0))
        absent = result["associations"][2]
        absent["assisted_published_at_s"] = None
        absent["assisted_position_enu_m"] = None
        absent["assisted_position_covariance_enu_m2"] = None
        inject_failure(result, "covariance_error", 3)
        reference = ([1.0, 3.0], [[0.0, 0.0], [0.0, 0.0]], [[0.0, 0.0], [0.0, 0.0]])
        metrics = benchmark.window_metrics(result, [0.0, 6.0], self.graph, reference)
        baseline = metrics["horizontal_coverage_diagnostic"]["baseline"]
        aided = metrics["horizontal_coverage_diagnostic"]["assisted"]
        self.assertEqual((baseline["samples"], baseline["missing_reference"],
                          baseline["missing_estimator_covariance"]), (2, 2, 0))
        self.assertEqual((aided["samples"], aided["missing"]), (1, 3))
        self.assertEqual(aided["missing_reference"], 2)
        self.assertEqual(aided["unpublished_estimator"], 1)
        self.assertEqual(aided["missing_estimator_covariance"], 1)
        self.assertEqual(aided["explicit_covariance_errors"], 1)
        self.assertEqual(aided["fraction_in_gaussian_95pct_ellipse"], 1.0)
        healthy = replay_fixture()
        reference_gaps = benchmark.window_metrics(healthy, [0.0, 6.0], self.graph, reference)
        self.assertGreater(reference_gaps["horizontal_coverage_diagnostic"]["assisted"]["missing_reference"], 0)
        self.assertEqual(benchmark.replay_failures(healthy), [])


if __name__ == "__main__":
    unittest.main()
