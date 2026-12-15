"""Independent source-integrity and failure-path checks for the study runner."""
from contextlib import ExitStack, redirect_stdout
import copy
import csv
import gzip
import hashlib
import io
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from residuals import run as study


def archive(rows=None, fields=None):
    fields = list(study.REFERENCE_COLUMNS if fields is None else fields)
    rows = [[t, 0., t * .0001, 0., 0., 10., 0.] for t in (0., .1, .2)] if rows is None else rows
    text = io.StringIO(newline="")
    writer = csv.writer(text)
    writer.writerow(fields)
    writer.writerows(rows)
    return gzip.compress(text.getvalue().encode(), mtime=0)


def record(path):
    data = path.read_bytes()
    return {"sha256": hashlib.sha256(data).hexdigest(), "bytes": len(data),
            "git_blob_sha": hashlib.sha1(b"blob " + str(len(data)).encode() + b"\0" + data).hexdigest()}


class ReferenceInputTests(unittest.TestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.path = Path(temporary.name) / "reference.csv.gz"

    def load(self, data):
        self.path.write_bytes(data)
        return study.load_reference(self.path, hashlib.sha256(data).hexdigest())

    def test_full_reference_rows_and_order_are_preserved(self):
        rows = self.load(archive())
        self.assertEqual([r["t_s"] for r in rows], [0., .1, .2])
        self.assertTrue(all(set(r) == set(study.REFERENCE_COLUMNS) for r in rows))

    def test_hash_is_checked_before_archive_decoding(self):
        self.path.write_bytes(b"not a gzip archive")
        with self.assertRaisesRegex(ValueError, "hash mismatch"):
            study.load_reference(self.path, "0" * 64)

    def test_decoding_uses_the_same_immutable_bytes_that_were_verified(self):
        original, changed = archive(), archive([[99., 1., 1., 0., 0., 10., 0.]])
        self.path.write_bytes(original)
        read_bytes, reads = Path.read_bytes, []
        def replace_after_read(path):
            data = read_bytes(path)
            if path == self.path:
                reads.append(path)
                path.write_bytes(changed)
            return data
        with patch.object(Path, "read_bytes", replace_after_read):
            rows = study.load_reference(self.path, hashlib.sha256(original).hexdigest())
        self.assertEqual(reads, [self.path])
        self.assertEqual([r["t_s"] for r in rows], [0., .1, .2])
        self.assertEqual(self.path.read_bytes(), changed)

    def test_empty_missing_duplicate_and_malformed_columns_fail(self):
        fields, ordinary = list(study.REFERENCE_COLUMNS), [0., 0., 0., 0., 0., 10., 0.]
        invalid = [archive([]), archive(fields=fields[:-1]), archive(fields=fields + [fields[0]]),
                   archive([ordinary[:-1]]), archive([ordinary + ["unlabeled extra value"]])]
        for data in invalid:
            with self.subTest(size=len(data)), self.assertRaises((TypeError, ValueError)):
                self.load(data)

    def test_duplicate_reversed_and_nonfinite_reference_values_fail(self):
        invalid = [[[t, 0., 0., 0., 0., 10., 0.] for t in times]
                   for times in ((0., 0.), (.1, 0.), (0., "nan"), (0., "inf"))]
        for index in range(1, 7):
            row = [0., 0., 0., 0., 0., 10., 0.]
            row[index] = "nan"
            invalid.append([row])
        for rows in invalid:
            with self.subTest(rows=rows), self.assertRaises(ValueError):
                self.load(archive(rows))

    def test_geodetic_ranges_are_validated(self):
        for lat, lon in ((90.1, 0), (-90.1, 0), (0, 180.1), (0, -180.1)):
            with self.subTest(lat=lat, lon=lon), self.assertRaisesRegex(ValueError, "geodetic"):
                self.load(archive([[0, lat, lon, 0, 0, 10, 0]]))


class OutputAndSelectionTests(unittest.TestCase):
    def test_trace_compression_is_lossless_and_deterministic(self):
        rows = [{"t_s": 0., "eligible": False, "reason": "low_speed", "residual_m": None},
                {"t_s": .1, "eligible": True, "reason": "eligible", "residual_m": 3.5}]
        with tempfile.TemporaryDirectory() as name:
            a, b = Path(name) / "a.gz", Path(name) / "another-name.gz"
            study.write_rows(a, rows)
            study.write_rows(b, rows)
            self.assertEqual(a.read_bytes(), b.read_bytes())
            decoded = [json.loads(line) for line in gzip.decompress(a.read_bytes()).splitlines()]
            self.assertEqual(decoded, rows)

    def test_sensitivity_changes_only_final_distance_limit_not_competition(self):
        rows = []
        for index, (distance, eligible, reason) in enumerate(((5., False, "ambiguous_geometry"),
                                                             (5., True, "eligible"),
                                                             (19., False, "ambiguous_geometry"),
                                                             (25., True, "eligible"),
                                                             (75., True, "eligible"))):
            rows.append({"t_s": float(index), "distance_m": distance, "residual_m": -distance,
                         "eligible": eligible, "reason": reason, "ambiguity_same_way": False,
                         "physical_nearest_disagreement": False,
                         "physical_nearest": {"distance_m": distance}})
        rows.append({"t_s": 5., "eligible": False, "reason": "low_speed",
                     "residual_m": None, "distance_m": None, "physical_nearest": None})
        summary = study.selection_summary(rows)
        self.assertEqual(summary["rows"], 6)
        self.assertEqual(sum(summary["reasons"].values()), 6)
        self.assertEqual(summary["eligible"], 3)
        self.assertEqual(summary["sample_weighted"]["count"], 3)
        self.assertEqual(summary["nearest_physical_distance"]["count"], 5)
        self.assertEqual([summary["distance_limit_sensitivity_m"][str(r)]["count"]
                          for r in (6, 20, 50, 100)], [1, 1, 2, 3])

    def test_secondary_agreement_preserves_ties_and_all_original_exclusions(self):
        def row(time, road, selected, nearest, eligible=True):
            return {"t_s": time, "road_id": road, "distance_m": selected,
                    "eligible": eligible, "reason": "eligible" if eligible else "ambiguous_geometry",
                    "physical_nearest": {"road_id": "nearest", "distance_m": nearest} if nearest is not None else None}
        rows = [row(0., "another tied road", 3., 3.),
                row(.1, "nearest", 30., 3.),
                row(.2, "nearest", 3., 3., False),
                row(.3, None, None, None, False),
                row(.4, "roundoff tie", 3. + study.EQUIVALENT_PROJECTION_M/2, 3.),
                row(.5, "beyond tie", 3. + 2*study.EQUIVALENT_PROJECTION_M, 3.)]
        original = copy.deepcopy(rows)
        selected = study.nearest_agreement_rows(rows)
        self.assertEqual(rows, original)
        self.assertEqual([r["t_s"] for r in selected], [r["t_s"] for r in rows])
        self.assertEqual([r["eligible"] for r in selected], [True, False, False, False, True, False])
        self.assertEqual(selected[1]["reason"], "physical_nearest_disagreement")
        self.assertEqual(selected[2]["reason"], "ambiguous_geometry")


class StudyExecutionTests(unittest.TestCase):
    """Tiny actual-geometry study; injected faults exercise runner boundaries."""

    def setUp(self):
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.base = Path(temporary.name)
        self.config = self.base / "study"
        self.config.mkdir()
        self.datasets, self.output = self.base / "datasets", self.base / "result"
        self.graph_path = self.base / "graph.json"
        self.graph = {"schema": "road-graph-enu-v1", "schema_version": 1,
                      "origin_lla_deg_m": [0., 0., 0.],
                      "bbox_south_west_north_east": [-1., -1., 1., 1.],
                      "audit_marker": "verified graph bytes",
                      "edges": [{"id": "1:0:1:1", "source_way_id": 1, "direction": 1,
                                 "oneway": "yes", "highway": "residential", "layer": 0,
                                 "points_enu_m": [[-100., 0.], [100., 0.]]}]}
        self.graph_path.write_text(json.dumps(self.graph))
        self.inputs = json.loads((study.HERE / "inputs.json").read_text())
        self.inputs["graph_sha256"] = record(self.graph_path)["sha256"]
        for case in self.inputs["datasets"]:
            folder = self.datasets / case["dataset"]
            folder.mkdir(parents=True)
            reference, manifest = folder / "reference_position.csv.gz", folder / "manifest.json"
            reference.write_bytes(archive())
            manifest.write_text(json.dumps({"id": case["dataset"], "source": {"format": "test fixture"}}))
            case["reference"].update(record(reference))
            case["manifest"].update(record(manifest))
        (self.config / "inputs.json").write_text(json.dumps(self.inputs))
        self.patches = ExitStack()
        self.addCleanup(self.patches.close)
        self.patches.enter_context(patch.object(study, "HERE", self.config))
        self.sources = self.patches.enter_context(patch.object(study, "source_hashes",
                                                              return_value={"study.py": "stable test source"}))
        self.patches.enter_context(redirect_stdout(io.StringIO()))

    def execute(self):
        return study.execute(self.datasets, self.output, self.graph_path)

    def assert_failed_artifacts(self):
        failure = json.loads((self.output / "failure.json").read_text())
        self.assertFalse(failure["complete"])
        self.assertFalse(failure["qualification_passed"])
        summary = self.output / "summary.json"
        if summary.exists():
            self.assertFalse(json.loads(summary.read_text())["qualification_passed"])

    def test_complete_execution_accounts_for_all_recordings_and_rows(self):
        result = self.execute()
        self.assertTrue(result["complete"])
        self.assertTrue(result["qualification_passed"])
        self.assertEqual(len(result["cases"]), 4)
        self.assertEqual(sum(c["reference"]["rows"] for c in result["cases"]), 12)
        for case in result["cases"]:
            self.assertEqual(case["selection"]["rows"], 3)
            path = self.output / (case["dataset"] + ".jsonl.gz")
            rows = [json.loads(line) for line in gzip.decompress(path.read_bytes()).splitlines()]
            self.assertEqual([r["t_s"] for r in rows], [0., .1, .2])
        manifest = json.loads((self.output / "manifest.json").read_text())
        for name, info in manifest["files"].items():
            data = (self.output / name).read_bytes()
            self.assertEqual(len(data), info["bytes"])
            self.assertEqual(hashlib.sha256(data).hexdigest(), info["sha256"])

    def test_existing_output_is_refused_without_touching_it(self):
        self.output.mkdir()
        sentinel = self.output / "keep.txt"
        sentinel.write_text("existing evidence")
        with self.assertRaises(FileExistsError):
            self.execute()
        self.assertEqual(sentinel.read_text(), "existing evidence")
        self.assertEqual(list(self.output.iterdir()), [sentinel])

    def test_pinned_input_mismatch_stops_before_association_or_output(self):
        first = self.inputs["datasets"][0]["dataset"]
        (self.datasets / first / "reference_position.csv.gz").write_bytes(b"changed")
        with patch.object(study, "associate_reference") as associate:
            with self.assertRaisesRegex(ValueError, "hash mismatch"):
                self.execute()
            associate.assert_not_called()
        self.assertFalse(self.output.exists())

    def test_dropped_duplicate_and_reordered_adapter_rows_cannot_qualify(self):
        original = study.associate_reference
        changes = (lambda rows: rows[:-1], lambda rows: list(reversed(rows)),
                   lambda rows: [rows[0], rows[0], rows[2]])
        for index, change in enumerate(changes):
            self.output = self.base / f"fault-{index}"
            with self.subTest(index=index), patch.object(study, "associate_reference",
                                                         side_effect=lambda graph, rows: change(original(graph, rows))):
                with self.assertRaisesRegex(ValueError, "preserve every input row"):
                    self.execute()
                self.assert_failed_artifacts()

    def test_study_source_change_during_execution_cannot_qualify(self):
        call = 0
        def changing_sources():
            nonlocal call
            call += 1
            return {"study.py": "before" if call == 1 else "after"}
        self.sources.side_effect = changing_sources
        with self.assertRaisesRegex(ValueError, "source changed"):
            self.execute()
        self.assert_failed_artifacts()

    def test_input_change_after_decode_is_detected_at_completion(self):
        original = study.associate_reference
        manifest = self.datasets / self.inputs["datasets"][0]["dataset"] / "manifest.json"
        changed = False
        def change_input_after_read(graph, rows):
            nonlocal changed
            result = original(graph, rows)
            if not changed:
                manifest.write_text("changed after preflight")
                changed = True
            return result
        with patch.object(study, "associate_reference", side_effect=change_input_after_read):
            with self.assertRaisesRegex(ValueError, "hash mismatch"):
                self.execute()
        self.assert_failed_artifacts()

    def test_graph_decoding_uses_verified_immutable_bytes(self):
        read_text, associate = Path.read_text, study.associate_reference
        received = []
        def different_text_on_second_read(path, *args, **kwargs):
            if path == self.graph_path:
                altered = copy.deepcopy(self.graph)
                altered["audit_marker"] = "unverified second read"
                return json.dumps(altered)
            return read_text(path, *args, **kwargs)
        def inspect_graph(graph, rows):
            received.append(graph["audit_marker"])
            return associate(graph, rows)
        with patch.object(Path, "read_text", different_text_on_second_read), \
                patch.object(study, "associate_reference", side_effect=inspect_graph):
            self.execute()
        self.assertEqual(received, ["verified graph bytes"] * 4)

    def test_late_artifact_write_failure_cannot_leave_a_success_summary(self):
        write_json = study.write_json
        def fail_manifest(path, value):
            if Path(path).name == "manifest.json":
                raise OSError("simulated artifact write failure")
            return write_json(path, value)
        with patch.object(study, "write_json", side_effect=fail_manifest):
            with self.assertRaisesRegex(OSError, "artifact write failure"):
                self.execute()
        self.assert_failed_artifacts()


if __name__ == "__main__":
    unittest.main()
