"""Plot inputs must be the exact artifact bytes covered by their manifest."""
import gzip
import hashlib
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from residuals import plot


class VerifiedPlotInputTests(unittest.TestCase):
    def fixture(self, representations=("summary.json.gz",)):
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        root = Path(temporary.name)
        summary = {"complete": True, "qualification_passed": True,
                   "marker": "verified",
                   "pooled": {"nearest_agreement": {"cells": {"cell_visit_weighted": {"count": 1}}}}}
        raw = json.dumps(summary).encode()
        data = {name: raw if name.endswith(".json") else gzip.compress(raw, mtime=0)
                for name in representations}
        cells = [{"residual_m": 1.25}]
        data["cell-visits-nearest-agreement.jsonl.gz"] = gzip.compress(
            (json.dumps(cells[0])+"\n").encode(), mtime=0)
        manifest = {"files": {}}
        for name, value in data.items():
            (root/name).write_bytes(value)
            manifest["files"][name] = {"bytes": len(value), "sha256": hashlib.sha256(value).hexdigest()}
        (root/"manifest.json").write_text(json.dumps(manifest))
        return root, manifest, summary, cells

    def test_unmanifested_plain_summary_cannot_shadow_verified_gzip(self):
        root, _, expected, cells = self.fixture()
        shadow = dict(expected, marker="unverified shadow")
        (root/"summary.json").write_text(json.dumps(shadow))
        _, actual, actual_cells = plot.load_verified_evidence(root)
        self.assertEqual(actual, expected)
        self.assertEqual(actual_cells, cells)

    def test_declared_plain_gzip_or_identical_both_are_supported(self):
        for names in (("summary.json",), ("summary.json.gz",), ("summary.json", "summary.json.gz")):
            with self.subTest(representations=names):
                root, _, expected, cells = self.fixture(names)
                _, actual, actual_cells = plot.load_verified_evidence(root)
                self.assertEqual((actual, actual_cells), (expected, cells))
        root, manifest, expected, _ = self.fixture(("summary.json", "summary.json.gz"))
        changed = json.dumps(dict(expected, marker="different declared summary")).encode()
        (root/"summary.json").write_bytes(changed)
        manifest["files"]["summary.json"] = {
            "bytes": len(changed), "sha256": hashlib.sha256(changed).hexdigest()}
        (root/"manifest.json").write_text(json.dumps(manifest))
        with self.assertRaisesRegex(ValueError, "representations disagree"):
            plot.load_verified_evidence(root)

    def test_required_inputs_must_be_declared_even_when_present(self):
        for name in ("summary.json.gz", "cell-visits-nearest-agreement.jsonl.gz"):
            with self.subTest(undeclared=name):
                root, manifest, _, _ = self.fixture()
                del manifest["files"][name]
                (root/"manifest.json").write_text(json.dumps(manifest))
                with self.assertRaisesRegex(ValueError, "Manifest must name"):
                    plot.load_verified_evidence(root)

    def test_changed_required_bytes_are_rejected_before_parsing(self):
        for name in ("summary.json", "summary.json.gz", "cell-visits-nearest-agreement.jsonl.gz"):
            with self.subTest(changed=name):
                names = ("summary.json",) if name == "summary.json" else ("summary.json.gz",)
                root, _, _, _ = self.fixture(names)
                path = root/name
                value = path.read_bytes()
                path.write_bytes(bytes([value[0] ^ 1])+value[1:])
                with self.assertRaisesRegex(ValueError, "Changed retained artifact"):
                    plot.load_verified_evidence(root)

    def test_parsing_uses_verified_buffers_if_paths_change_after_read(self):
        root, _, expected, cells = self.fixture()
        paths = {root/"summary.json.gz", root/"cell-visits-nearest-agreement.jsonl.gz"}
        original_read, reads = Path.read_bytes, []
        def replace_after_read(path):
            data = original_read(path)
            if path in paths:
                reads.append(path)
                path.write_bytes(b"unverified replacement")
            return data
        with patch.object(Path, "read_bytes", replace_after_read):
            _, actual, actual_cells = plot.load_verified_evidence(root)
        self.assertCountEqual(reads, paths)
        self.assertEqual((actual, actual_cells), (expected, cells))


if __name__ == "__main__":
    unittest.main()
