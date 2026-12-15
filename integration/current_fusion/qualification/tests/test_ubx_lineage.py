"""Independent raw-packet fixtures for the fixed source-reconstruction audit."""
import csv
import gzip
import io
import math
from pathlib import Path
import struct
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import ubx_lineage as lineage


REF_FIELDS = ("t_s", "lat_deg", "lon_deg", "height_m", "vn_mps", "ve_mps", "vd_mps", "heading_rad")
GNSS_FIELDS = ("t_s", "lat_deg", "lon_deg", "height_m", "vn_mps", "ve_mps", "vd_mps",
               "pos_std_n_m", "pos_std_e_m", "pos_std_d_m", "vel_std_n_mps",
               "vel_std_e_mps", "vel_std_d_mps", "heading_rad")


def packet(cls, mid, payload):
    body = bytes((cls, mid)) + struct.pack("<H", len(payload)) + payload
    a = b = 0
    for value in body:
        a = (a + value) % 256
        b = (b + a) % 256
    return b"\xb5\x62" + body + bytes((a, b))


def pvt_payload(tow, flags=0x21, flags3=0, north_mmps=3000, east_mmps=-4000):
    payload = bytearray(92)
    struct.pack_into("<IHBBBBBBIi", payload, 0, tow, 2026, 3, 12, 17, 5, 48, 7, 25, -100)
    payload[20:24] = bytes((4, flags, 0, 17))
    # lon, lat, ellipsoid height, MSL height, hAcc, vAcc; integer wire units.
    struct.pack_into("<iiiiII", payload, 24, -790000000, 430000000, 123450, 100001, 2000, 3000)
    struct.pack_into("<iiiiiII", payload, 48, north_mmps, east_mmps, 500, 5000, 9000000, 200, 12345)
    struct.pack_into("<HH", payload, 76, 100, flags3)
    struct.pack_into("<i", payload, 84, 18000000)
    return bytes(payload)


def fixture():
    first_master = packet(1, 5, struct.pack("<I", 1000) + bytes(28))
    frames = [first_master, packet(0x29, 7, pvt_payload(1000)),
              packet(1, 7, pvt_payload(1010, flags=0)),
              packet(1, 7, pvt_payload(1020, flags3=1)),
              packet(1, 7, pvt_payload(1033)),
              packet(1, 7, pvt_payload(1066, flags=1)),
              packet(1, 7, pvt_payload(1099, flags=1, north_mmps=999, east_mmps=0)),
              packet(1, 7, pvt_payload(1132, flags=1, north_mmps=1000, east_mmps=0)),
              packet(0x29, 7, pvt_payload(1250, flags=0)),
              packet(0x29, 7, pvt_payload(1500))]
    base = {"lat_deg": 43.0, "lon_deg": -79.0, "height_m": 123.45,
            "vn_mps": 3.0, "ve_mps": -4.0, "vd_mps": 0.5}
    reference = [dict(base, t_s=0.033, heading_rad=math.pi),
                 dict(base, t_s=0.066, heading_rad=math.atan2(-4, 3)),
                 dict(base, t_s=0.099, vn_mps=0.999, ve_mps=0, heading_rad=math.pi / 2),
                 dict(base, t_s=0.132, vn_mps=1.0, ve_mps=0, heading_rad=0)]
    gnss = [dict(base, t_s=time, heading_rad=math.pi,
                 pos_std_n_m=2 * math.sqrt(0.1), pos_std_e_m=2 * math.sqrt(0.1),
                 pos_std_d_m=3 * math.sqrt(0.1), vel_std_n_mps=0.2 * math.sqrt(3),
                 vel_std_e_mps=0.2 * math.sqrt(3), vel_std_d_mps=0.2 * math.sqrt(3))
            for time in (0.0, 0.5)]
    return b"".join(frames), reference, gnss, first_master


def archive_text(header, rows):
    output = io.StringIO(newline="")
    writer = csv.writer(output)
    writer.writerow(header)
    writer.writerows(rows)
    return gzip.compress(output.getvalue().encode(), mtime=0)


class SourceReconstructionTests(unittest.TestCase):
    def test_wire_units_selection_heading_branches_and_covariance_scaling(self):
        raw, reference, gnss, _ = fixture()
        result, quality = lineage.audit_source(raw, reference, gnss)
        self.assertTrue(result["reference_comparison"]["matches"])
        self.assertTrue(result["gnss_comparison"]["matches"])
        self.assertEqual(result["time_origin"]["first_master"]["itow_ms"], 1000)
        self.assertEqual((result["raw_reference_rows"], result["raw_gnss_rows"]), (6, 3))
        self.assertEqual((len(quality["reference"]), len(quality["gnss"])), (4, 2))
        self.assertEqual(quality["reference"][0]["height_msl_m"], 100.001)
        self.assertEqual(quality["reference"][0]["utc"]["nano"], -100)
        self.assertEqual(result["reference_quality"]["fix_type_counts"], {"4": 4})
        self.assertEqual(result["gnss_comparison"]["relative_tolerance"], 0)

    def test_incomplete_or_extra_row_schema_cannot_claim_full_reconstruction(self):
        for kind, field in (("reference", "lat_deg"), ("gnss", "pos_std_n_m")):
            for row_index in (0, 1):
                with self.subTest(kind=kind, row=row_index):
                    raw, reference, gnss, _ = fixture()
                    rows = reference if kind == "reference" else gnss
                    del rows[row_index][field]
                    with self.assertRaises(ValueError):
                        lineage.audit_source(raw, reference, gnss)
        raw, reference, gnss, _ = fixture()
        reference[1]["undocumented_field"] = 0
        with self.assertRaises(ValueError):
            lineage.audit_source(raw, reference, gnss)

    def test_csv_rejects_missing_duplicate_ragged_and_invalid_values(self):
        good = [0.033, 43, -79, 123.45, 3, -4, 0.5, math.pi]
        invalid = [(REF_FIELDS[:-1], [good[:-1]]),
                   (REF_FIELDS + ("lat_deg",), [good + [43]]),
                   (REF_FIELDS, [good[:-1]]), (REF_FIELDS, [good + [9]]),
                   (REF_FIELDS, [["bad"] + good[1:]]),
                   (REF_FIELDS, [[float("nan")] + good[1:]]), (REF_FIELDS, [])]
        for header, rows in invalid:
            with self.subTest(header=header, rows=rows):
                with self.assertRaises(ValueError):
                    lineage.csv_rows(archive_text(header, rows))
        self.assertEqual(len(lineage.csv_rows(archive_text(REF_FIELDS, [good]))), 1)
        _, _, gnss, _ = fixture()
        gnss_archive = archive_text(GNSS_FIELDS, [[gnss[0][name] for name in GNSS_FIELDS]])
        self.assertEqual(lineage.csv_rows(gnss_archive, GNSS_FIELDS), [gnss[0]])
        with self.assertRaises(ValueError):
            lineage.csv_rows(gnss_archive, REF_FIELDS)

    def test_empty_nonfinite_and_nonmonotonic_inputs_are_rejected(self):
        for change in ("empty", "nan", "duplicate", "reordered"):
            with self.subTest(change=change):
                raw, reference, gnss, _ = fixture()
                if change == "empty": reference = []
                elif change == "nan": reference[0]["height_m"] = float("nan")
                elif change == "duplicate": reference[1]["t_s"] = reference[0]["t_s"]
                else: reference[0], reference[1] = reference[1], reference[0]
                with self.assertRaises(ValueError):
                    lineage.audit_source(raw, reference, gnss)

    def test_row_loss_clock_shift_and_small_coordinate_change_remain_mismatches(self):
        for change in ("row_loss", "clock_shift", "coordinate"):
            with self.subTest(change=change):
                raw, reference, gnss, _ = fixture()
                if change == "row_loss": reference = reference[:-1]
                elif change == "clock_shift":
                    for row in reference + gnss: row["t_s"] += 0.1
                else: reference[1]["lon_deg"] += 1e-7
                result, _ = lineage.audit_source(raw, reference, gnss)
                self.assertFalse(result["reference_comparison"]["matches"])
                if change == "clock_shift":
                    self.assertFalse(result["gnss_comparison"]["matches"])
                    self.assertEqual(result["time_origin"]["first_master"]["itow_ms"], 1000)

    def test_corrupt_or_incomplete_frames_cannot_qualify_after_resynchronization(self):
        raw, reference, gnss, first = fixture()
        bad_checksum = first[:-1] + bytes((first[-1] ^ 1,)) + raw[len(first):]
        for malformed in (bad_checksum, raw + b"\xb5\x62\x01",
                          raw + b"\xb5\x62\x01\x07\x5c\x00\x00"):
            with self.subTest(tail=malformed[-8:]):
                with self.assertRaises(ValueError):
                    lineage.audit_source(malformed, reference, gnss)

    def test_non_ubx_prefix_is_reported_without_inventing_loss_of_selected_rows(self):
        raw, reference, gnss, _ = fixture()
        result, _ = lineage.audit_source(b"x" * 36 + raw, reference, gnss)
        self.assertTrue(result["reference_comparison"]["matches"])
        self.assertEqual(result["framing_anomalies"],
                         [{"offset": 0, "bytes": 36, "kind": "unframed_bytes"}])

    def test_missing_channel_wrong_packet_layout_and_week_rollover_are_unsupported(self):
        _, reference, gnss, first = fixture()
        raws = [first + packet(1, 7, pvt_payload(1033)),
                first + packet(0x29, 7, pvt_payload(1000)) + packet(1, 7, pvt_payload(1033)[:-1]),
                first + packet(0x29, 7, pvt_payload(1000))
                + packet(1, 7, pvt_payload(604799990)) + packet(1, 7, pvt_payload(10))]
        for raw in raws:
            with self.subTest(length=len(raw)):
                with self.assertRaises(ValueError):
                    lineage.audit_source(raw, reference, gnss)


if __name__ == "__main__":
    unittest.main()
