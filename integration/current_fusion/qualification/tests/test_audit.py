"""Byte identity and all-row accounting must hold before source qualification."""
import gzip
import hashlib
import io
import json
from pathlib import Path
import sys
import tarfile
import tempfile
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import audit


MEMBER = "data/ubx_raw_fixture.bin"
PAYLOAD = b"fixed raw input"


def record(**changes):
    return dict({"member": MEMBER, "bytes": len(PAYLOAD),
                 "sha256": hashlib.sha256(PAYLOAD).hexdigest()}, **changes)


def archive(entries):
    buffer = io.BytesIO()
    with tarfile.open(fileobj=buffer, mode="w:gz") as bundle:
        for name, data, kind in entries:
            info = tarfile.TarInfo(name)
            info.type = kind
            if kind == tarfile.REGTYPE:
                info.size = len(data)
                bundle.addfile(info, io.BytesIO(data))
            else:
                info.linkname = "../unrelated.bin"
                bundle.addfile(info)
    return buffer.getvalue()


class AuditIntegrityTests(unittest.TestCase):
    def test_verified_archive_reads_only_requested_member_into_memory(self):
        raw = archive([(MEMBER, PAYLOAD, tarfile.REGTYPE),
                       ("data/ubx_raw_other.bin", b"other", tarfile.REGTYPE),
                       ("README.txt", b"metadata", tarfile.REGTYPE)])
        with patch.object(tarfile.TarFile, "extract", side_effect=AssertionError("filesystem extraction")), \
             patch.object(tarfile.TarFile, "extractall", side_effect=AssertionError("filesystem extraction")):
            found, inventory = audit.extract_sources(raw, [record()], 2)
        self.assertEqual(found, {MEMBER: PAYLOAD})
        self.assertEqual(inventory, [{"member": MEMBER, "bytes": len(PAYLOAD)},
                                     {"member": "data/ubx_raw_other.bin", "bytes": 5}])

    def test_duplicate_missing_or_link_substitutes_cannot_satisfy_source_identity(self):
        entries = [(MEMBER, PAYLOAD, tarfile.REGTYPE)]
        invalid_archives = [archive(entries * 2),
                            archive([("../ubx_raw_fixture.bin", PAYLOAD, tarfile.REGTYPE)]),
                            archive([(MEMBER, b"", tarfile.SYMTYPE)]),
                            archive([(MEMBER, b"", tarfile.LNKTYPE)])]
        for raw in invalid_archives:
            with self.subTest(length=len(raw)):
                with self.assertRaises(ValueError):
                    audit.extract_sources(raw, [record()], 1)
        with self.assertRaises(ValueError):
            audit.extract_sources(archive(entries), [record(), record()], 1)
        with self.assertRaises(ValueError):
            audit.extract_sources(archive(entries), [record()], 2)

    def test_raw_member_hash_and_size_are_both_verified(self):
        raw = archive([(MEMBER, PAYLOAD, tarfile.REGTYPE)])
        for expected in (record(sha256="0" * 64), record(bytes=len(PAYLOAD) + 1)):
            with self.subTest(expected=expected):
                with self.assertRaises(ValueError):
                    audit.extract_sources(raw, [expected], 1)

    def test_checked_bytes_retains_the_verified_buffer_and_rejects_changed_identity(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "input.bin"
            path.write_bytes(PAYLOAD)
            consumed = {}
            value = audit.checked_bytes(path, record(), consumed)
            path.write_bytes(b"replacement")
            self.assertEqual(value, PAYLOAD)
            self.assertEqual(consumed[path], hashlib.sha256(PAYLOAD).hexdigest())
            with self.assertRaises(ValueError):
                audit.checked_bytes(path, record(), {})
            path.write_bytes(PAYLOAD)
            with self.assertRaises(ValueError):
                audit.checked_bytes(path, record(bytes=len(PAYLOAD) - 1), {})

    def test_retained_rows_require_exact_count_and_epoch_order(self):
        reference = [{"t_s": 0.033}, {"t_s": 0.066}]
        rows = [{"t_s": 0.033, "marker": "first"}, {"t_s": 0.066, "marker": "second"}]
        def encode(values):
            return gzip.compress("".join(json.dumps(row) + "\n" for row in values).encode(), mtime=0)
        self.assertEqual(list(audit.retained_rows(encode(rows), reference)), rows)
        for invalid in (rows[:1], rows + rows[:1], rows[::-1],
                        [rows[0], dict(rows[1], t_s=0.067)]):
            with self.subTest(rows=invalid):
                with self.assertRaises(ValueError):
                    list(audit.retained_rows(encode(invalid), reference))

    def test_existing_output_is_refused_without_modification(self):
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory) / "existing"
            output.mkdir()
            sentinel = output / "retained.txt"
            sentinel.write_text("keep this evidence")
            with self.assertRaises(FileExistsError):
                audit.execute("missing-datasets", "missing-archive", output)
            self.assertEqual(sentinel.read_text(), "keep this evidence")
            self.assertEqual(list(output.iterdir()), [sentinel])


if __name__ == "__main__":
    unittest.main()
