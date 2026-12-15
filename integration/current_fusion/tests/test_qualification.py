"""Checks that prevent partial or mismatched evidence from being certified."""

from copy import deepcopy
import csv
import gzip
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import evaluate
import prepare
import prepare_map


class QualificationTests(unittest.TestCase):
    def test_input_tampering_fails_before_replay(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            source = root / "source"
            source.mkdir()
            raw = gzip.compress(b"t_s,x\n0,1\n", mtime=0)
            (source / "imu.csv.gz").write_bytes(raw)
            manifest = {"files": {"imu": {"path": "imu.csv.gz", "bytes": len(raw),
                         "sha256": hashlib.sha256(raw).hexdigest(), "rows": 1}}}
            (source / "manifest.json").write_text(json.dumps(manifest))
            evaluate.materialize_dataset(source, root / "valid")
            self.assertEqual((root / "valid/imu.csv").read_bytes(), b"t_s,x\n0,1\n")
            trusted = root / "pinned-manifest.json"
            trusted.write_text(json.dumps(manifest))
            (source / "manifest.json").write_text(json.dumps({**manifest, "changed": True}))
            with self.assertRaisesRegex(ValueError, "differs from pinned"):
                evaluate.materialize_dataset(source, root / "changed-manifest", trusted)
            (source / "manifest.json").write_text(json.dumps(manifest))
            (source / "imu.csv.gz").write_bytes(raw + b"tampered")
            with self.assertRaisesRegex(ValueError, "does not match"):
                evaluate.materialize_dataset(source, root / "invalid")

    def test_arms_require_exact_baseline_and_nonempty_epochs(self):
        arms = {mode: {"schema": "road-replay-v1", "mode": mode,
                       "display_reduced": False, "metrics": {"navigation_epochs": 1},
                       "epochs": [{"epoch_s": 1., "baseline_state": [0., 2.],
                                   "assisted_state": None}]}
                for mode in ("none", "observe", "assist")}
        self.assertTrue(evaluate.validate_arms(arms)["independent_baseline_identical"])
        self.assertFalse(evaluate.validate_arms(arms)["assisted_availability_complete"])
        arms["assist"]["assisted_failure"] = {"epoch_s": 1., "reason": "fixture failure"}
        self.assertEqual(evaluate.validate_arms(arms)["assisted_failure"]["reason"], "fixture failure")
        changed = deepcopy(arms)
        changed["assist"]["epochs"][0]["baseline_state"][0] = -0.0
        with self.assertRaisesRegex(ValueError, "baseline changed"):
            evaluate.validate_arms(changed)
        changed = deepcopy(arms)
        changed["observe"]["epochs"][0]["assisted_state"] = [-0.0, 2.]
        with self.assertRaisesRegex(ValueError, "Association-only"):
            evaluate.validate_arms(changed)
        changed = deepcopy(arms)
        changed["observe"]["association_failure"] = "observation fixture failure"
        self.assertEqual(evaluate.validate_arms(changed)["arm_failures"]["observe"],
                         {"association_failure": "observation fixture failure"})
        for reduced, count in ((True, 1), (False, 2)):
            changed = deepcopy(arms)
            changed["assist"]["display_reduced"] = reduced
            changed["assist"]["metrics"]["navigation_epochs"] = count
            with self.assertRaisesRegex(ValueError, "full-resolution"):
                evaluate.validate_arms(changed)
        for arm in arms.values():
            arm["epochs"] = []
        with self.assertRaisesRegex(ValueError, "No initialized"):
            evaluate.validate_arms(arms)

    def test_window_reports_missing_reference_without_dropping_denominator(self):
        epochs = [
            {"epoch_s": 1., "baseline_reference_error_m": 3., "assisted_reference_error_m": 4.},
            {"epoch_s": 2., "baseline_reference_error_m": 5., "assisted_reference_error_m": None},
            {"epoch_s": 3., "baseline_reference_error_m": None, "assisted_reference_error_m": None},
        ]
        result = evaluate.paired_window(epochs, 1., 3.)
        self.assertEqual(result["navigation_epochs"], 3)
        self.assertEqual(result["baseline_reference_epochs"], 2)
        self.assertEqual(result["paired_reference_epochs"], 1)
        self.assertEqual(result["missing_assisted_reference_epochs"], 1)
        self.assertEqual(result["baseline_all_reference_epochs"]["count"], 2)
        self.assertAlmostEqual(result["baseline_all_reference_epochs"]["rmse_m"], 17 ** .5)
        self.assertEqual(result["baseline"]["rmse_m"], 3.)
        self.assertEqual(result["assisted"]["rmse_m"], 4.)

    def test_csv_statuses_match_exact_events_and_preserve_empty_intermediate_rows(self):
        result = {"epochs": [{"epoch_s": t} for t in (1., 1.01, 1.02, 1.1, 1.11, 1.2)],
                  "associations": [
                      {"epoch_s": 1., "update": {"status": "Applied"}},
                      {"epoch_s": 1.1, "update": {"status": "DuplicateCell"}},
                      {"epoch_s": 1.2, "update": None},
                  ]}
        valid = [[1., "Applied"], [1.01, ""], [1.02, ""],
                 [1.1, "DuplicateCell"], [1.11, ""], [1.2, ""]]
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "assist.csv"
            def write_rows(rows):
                with path.open("w", newline="") as stream:
                    writer = csv.writer(stream)
                    writer.writerow(["epoch_s", "corridor_status"])
                    writer.writerows(rows)
            write_rows(valid)
            evaluate.validate_csv_export(path, result)
            changes = [(1, 1, "Applied"), (4, 1, "DuplicateCell"),
                       (5, 1, "Applied"), (3, 1, ""), (2, 0, 1.021)]
            for row, column, value in changes:
                with self.subTest(row=row, column=column, value=value):
                    changed = deepcopy(valid)
                    changed[row][column] = value
                    write_rows(changed)
                    with self.assertRaisesRegex(ValueError, "CSV export consistency error"):
                        evaluate.validate_csv_export(path, result)
            for changed in (valid[:-1], valid + [[1.2, ""]]):
                write_rows(changed)
                with self.assertRaisesRegex(ValueError, "rows than JSON epochs"):
                    evaluate.validate_csv_export(path, result)

    def test_prepare_uses_committed_sources_and_refuses_existing_output(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            source = root / "source"
            source.mkdir()
            def git(*args):
                return subprocess.check_output(["git", *args], cwd=source, text=True).strip()
            git("init", "-q")
            git("config", "user.name", "Qualification")
            git("config", "user.email", "qualification@example.invalid")
            (source / "Cargo.lock").write_text("committed dependency lock\n")
            git("add", "Cargo.lock")
            git("commit", "-qm", "fixture")
            revision = git("rev-parse", "HEAD")
            (source / "Cargo.lock").write_text("uncommitted user change\n")
            pin_root = root / "pin"
            pin_root.mkdir()
            pin = {
                "repository": str(source), "revision": revision,
                "patch": "unused.patch", "rust_toolchain": "fixture",
            }
            (pin_root / "upstream.json").write_text(json.dumps(pin))
            with patch.object(prepare, "ROOT", pin_root):
                result = prepare.prepare(source, root / "control", baseline=True)
                self.assertTrue(result["baseline"])
                self.assertEqual((root / "control/Cargo.lock").read_text(), "committed dependency lock\n")
                self.assertEqual((source / "Cargo.lock").read_text(), "uncommitted user change\n")
                evaluate.verify_build_source(root / "control", pin, baseline=True)
                record = root / "control/research-build.json"
                for field in ("cargo_lock_sha256", "prepared_tree", "rust_toolchain"):
                    record.write_text(json.dumps({**result, field: "stale record"}))
                    with self.assertRaisesRegex(ValueError, "Preparation record differs"):
                        evaluate.verify_build_source(root / "control", pin, baseline=True)
                record.write_text(json.dumps(result))
                (root / "control/Cargo.lock").write_text("changed after preparation\n")
                with self.assertRaises(subprocess.CalledProcessError):
                    evaluate.verify_build_source(root / "control", pin, baseline=True)
                with self.assertRaisesRegex(ValueError, "already exists"):
                    prepare.prepare(source, root / "control", baseline=True)

    def test_graph_must_reproduce_from_retained_snapshot(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            maps = root / "maps"
            maps.mkdir()
            document = {"elements": [
                {"type": "node", "id": 1, "lat": 43.47, "lon": -79.70},
                {"type": "node", "id": 2, "lat": 43.471, "lon": -79.70},
                {"type": "way", "id": 3, "nodes": [1, 2], "tags": {"highway": "residential"}},
            ]}
            raw = json.dumps(document).encode()
            source = maps / "osm-roads.json.gz"
            source.write_bytes(gzip.compress(raw, mtime=0))
            provenance = maps / "provenance.json"
            provenance.write_text(json.dumps({
                "response_sha256": hashlib.sha256(raw).hexdigest(),
                "bbox_south_west_north_east": [43.46, -79.72, 43.49, -79.68],
            }))
            graph = prepare_map.read_graph(source, provenance)
            graph_path = maps / "road-graph.json"
            def write_graph():
                graph_path.write_text(json.dumps(graph, sort_keys=True, separators=(",", ":"),
                                                 ensure_ascii=False, allow_nan=False) + "\n")
            write_graph()
            with patch.object(evaluate, "ROOT", root):
                self.assertEqual(evaluate.verify_graph(), graph_path)
                graph["map_horizontal_sigma_m"] = 99.0
                write_graph()
                with self.assertRaisesRegex(ValueError, "differs from the retained source"):
                    evaluate.verify_graph()

    def test_dataset_members_cannot_overwrite_each_other_after_decompression(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            source = root / "source"
            source.mkdir()
            csv = b"t_s,x\n0,1\n"
            members = {"imu.csv": csv, "imu.csv.gz": gzip.compress(csv, mtime=0)}
            files = {}
            for name, payload in members.items():
                (source / name).write_bytes(payload)
                files[name] = {"path": name, "sha256": hashlib.sha256(payload).hexdigest(),
                               "bytes": len(payload), "rows": 1}
            (source / "manifest.json").write_text(json.dumps({"files": files}))
            with self.assertRaises(FileExistsError):
                evaluate.materialize_dataset(source, root / "input")
            self.assertEqual((root / "input/imu.csv").read_bytes(), csv)

    def test_replay_rejections_are_retained_but_parity_errors_stay_fatal(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            runner, build, control = (root / name for name in ("runner", "research", "control"))
            runner.mkdir()
            for name in ("prepare.py", "evaluate.py", "baseline_probe.rs", "prepare_map.py"):
                (runner / name).write_text("subprocess control-flow fixture\n")
            (runner / "upstream.json").write_text(json.dumps({"revision": "fixture", "rust_toolchain": "fixture"}))
            cases = [{"dataset": name, "reference_windows_s": []}
                     for name in ("rejected", "arm-failure", "following")]
            (runner / "cases.json").write_text(json.dumps({"cases": cases}))
            graph, profile = runner / "graph.json", runner / "profile.json"
            graph.write_text("{}")
            profile.write_text('{"bufferLatencyS": 0.2}\n')
            payload = b"t_s,x\n0,1\n"
            manifest = {"files": {"imu": {"path": "imu.csv", "bytes": len(payload),
                         "sha256": hashlib.sha256(payload).hexdigest(), "rows": 1}}}
            for checkout in (build, control):
                (checkout / "tools").mkdir(parents=True)
                (checkout / "target/release").mkdir(parents=True)
                (checkout / "target/release/visualizer").write_bytes(b"stub binary")
                (checkout / "research-build.json").write_text("{}")
                for case in cases:
                    source = checkout / "web/datasets" / case["dataset"]
                    source.mkdir(parents=True)
                    (source / "imu.csv").write_bytes(payload)
                    (source / "manifest.json").write_text(json.dumps(manifest))
            mismatch, bad_csv, profiles_seen = False, False, []

            def subprocess_stub(args, **kwargs):
                executable = Path(args[0])
                if executable.name == "baseline_probe":
                    profiles_seen.append(Path(args[3]) if len(args) == 4 else None)
                    dataset = Path(args[1]).parent.name
                    if dataset == "rejected":
                        kwargs["stdout"].write(b"Error: navigation rejected GNSS fix: ObservationTooLate\n")
                        raise subprocess.CalledProcessError(1, args)
                    bits = b"different" if mismatch and build in executable.parents else b"identical"
                    Path(args[2]).write_bytes(bits)
                elif executable.name == "visualizer":
                    profile_path = Path(args[args.index("--navigation-profile") + 1]) if "--navigation-profile" in args else None
                    profiles_seen.append(profile_path)
                    prefix = Path(args[args.index("--export-run") + 1])
                    if prefix.parent.name == "arm-failure" and prefix.name == "observe":
                        kwargs["stdout"].write(b"Error: observation replay fixture failure\n")
                        raise subprocess.CalledProcessError(2, args)
                    epoch = {"epoch_s": 1., "baseline_state": [0., 2.],
                             "assisted_state": [0., 2.] if prefix.name == "assist" else None}
                    result = {"schema": "road-replay-v1", "mode": prefix.name, "display_reduced": False,
                              "metrics": {"navigation_epochs": 1}, "epochs": [epoch], "associations": [],
                              "settings": {"navigation": json.loads(profile_path.read_text()) if profile_path else {}}}
                    prefix.with_suffix(".json").write_text(json.dumps(result))
                    with prefix.with_suffix(".csv").open("w", newline="") as stream:
                        writer = csv.writer(stream)
                        writer.writerow(["epoch_s", "corridor_status"])
                        writer.writerow([1., "Applied" if bad_csv else ""])
                return subprocess.CompletedProcess(args, 0)

            with patch.object(evaluate, "ROOT", runner), \
                 patch.object(evaluate, "verify_build_source", return_value="verified fixture"), \
                 patch.object(evaluate, "verify_graph", return_value=graph), \
                 patch.object(subprocess, "check_output", return_value="fixture rustc"), \
                 patch.object(subprocess, "run", side_effect=subprocess_stub):
                output = root / "run"
                summary = evaluate.qualify(build, control, output, [], profile)
                rejected, arm_failure, following = summary["cases"]
                self.assertTrue(summary["complete"])
                self.assertFalse(summary["qualification_passed"])
                self.assertFalse(rejected["qualification_passed"])
                self.assertIsNone(rejected["checks"]["upstream_output_bits_identical"])
                self.assertIsNone(rejected["metrics"])
                self.assertIsNone(rejected["reference_windows"])
                self.assertEqual([c["stage"] for c in rejected["commands"]],
                                 ["control-baseline", "research-baseline"])
                for outcome in rejected["commands"]:
                    self.assertEqual(outcome["returncode"], 1)
                    self.assertIn("ObservationTooLate", outcome["log_tail"])
                    self.assertTrue((output / outcome["log"]).is_file())
                self.assertFalse(arm_failure["qualification_passed"])
                self.assertEqual(set(arm_failure["metrics"]), {"none", "assist"})
                self.assertEqual(arm_failure["commands"][-2]["returncode"], 2)
                self.assertTrue(following["qualification_passed"])
                self.assertEqual(len(following["commands"]), 5)
                self.assertEqual(set(profiles_seen), {output / "navigation-profile.json"})
                self.assertEqual(summary["navigation_profile_override"]["sha256"], evaluate.sha256(profile))
                self.assertEqual(following["settings"]["navigation"], {"bufferLatencyS": .2})
                self.assertTrue((output / "SHA256SUMS.json").is_file())
                mismatch = True
                with self.assertRaisesRegex(ValueError, "Map-disabled outputs differ"):
                    evaluate.qualify(build, control, root / "mismatch", ["following"])
                partial = json.loads((root / "mismatch/summary.json").read_text())
                self.assertFalse(partial["complete"])
                self.assertFalse(partial["qualification_passed"])
                self.assertIsNone(partial["navigation_profile_override"])
                mismatch, bad_csv = False, True
                with self.assertRaisesRegex(ValueError, "CSV export consistency error"):
                    evaluate.qualify(build, control, root / "bad-export", ["following"])
                partial = json.loads((root / "bad-export/summary.json").read_text())
                self.assertFalse(partial["complete"])
                self.assertFalse(partial["qualification_passed"])


if __name__ == "__main__":
    unittest.main()
