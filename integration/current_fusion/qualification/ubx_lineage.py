"""Reconstruct the three available NAV-PVT/NAV2-PVT exports from public raw logs.

Numerical reconstruction does not recover the original export command or qualify
reference accuracy. This is deliberately scoped to these recorded 92-byte packets.
"""
from collections import Counter
import csv
import gzip
import hashlib
import io
import math
import struct

WEEK_MS = 604_800_000
MASTER_OFFSETS = {(1, 3): 0, (1, 5): 0, (1, 7): 0, (1, 0x35): 0,
                  (0x29, 7): 0, (0x10, 0x15): 8, (0x10, 0x14): 0, (0x10, 0x10): 0}
POSITION_FIELDS = ("t_s", "lat_deg", "lon_deg", "height_m", "vn_mps", "ve_mps", "vd_mps", "heading_rad")
GNSS_FIELDS = POSITION_FIELDS[:-1] + ("pos_std_n_m", "pos_std_e_m", "pos_std_d_m",
                                     "vel_std_n_mps", "vel_std_e_mps", "vel_std_d_mps", "heading_rad")


def declared_fields(fields):
    fields = tuple(fields)
    if fields not in (POSITION_FIELDS, GNSS_FIELDS):
        raise ValueError("Expected the complete declared 8-field reference or 14-field GNSS schema")
    return fields


def validate_rows(rows, fields, label):
    if not rows:
        raise ValueError(f"{label} must contain at least one row")
    previous = None
    for index, row in enumerate(rows):
        if set(row) != set(fields):
            raise ValueError(f"{label} row {index} does not have the complete declared schema")
        for name in fields:
            value = row[name]
            if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
                raise ValueError(f"{label} row {index} field {name} must be finite numeric data")
        if previous is not None and row["t_s"] <= previous:
            raise ValueError(f"{label} times must strictly increase at row {index}")
        previous = row["t_s"]


def csv_rows(archive, fields=None):
    reader = csv.reader(io.StringIO(gzip.decompress(archive).decode("utf-8"), newline=""), strict=True)
    try:
        header = next(reader)
    except StopIteration as exc:
        raise ValueError("CSV is empty") from exc
    if len(header) != len(set(header)):
        raise ValueError("CSV header contains duplicate fields")
    if fields is None:
        fields = next((schema for schema in (POSITION_FIELDS, GNSS_FIELDS) if set(header) == set(schema)), None)
        if fields is None:
            raise ValueError("CSV must have the complete declared reference or GNSS schema")
    fields = declared_fields(fields)
    if set(header) != set(fields):
        raise ValueError("CSV header does not match its complete declared schema")
    rows = []
    for line, values in enumerate(reader, start=2):
        if len(values) != len(header):
            raise ValueError(f"CSV row {line} has {len(values)} values; expected {len(header)}")
        try:
            rows.append({name: float(value) for name, value in zip(header, values)})
        except ValueError as exc:
            raise ValueError(f"CSV row {line} has a nonnumeric field") from exc
    validate_rows(rows, fields, "CSV")
    return rows


def scan_frames(data):
    """Validate UBX checksums and retain malformed or unframed byte spans."""
    pos, frames, anomalies = 0, [], []
    while pos < len(data):
        start = data.find(b"\xb5\x62", pos)
        if start < 0:
            anomalies.append({"offset": pos, "bytes": len(data)-pos, "kind": "unframed_tail"})
            break
        if start > pos:
            anomalies.append({"offset": pos, "bytes": start-pos, "kind": "unframed_bytes"})
        if start+6 > len(data):
            anomalies.append({"offset": start, "bytes": len(data)-start, "kind": "incomplete_header"})
            break
        cls, mid, size = struct.unpack_from("<BBH", data, start+2)
        end = start+6+size
        if end+2 > len(data):
            anomalies.append({"offset": start, "bytes": len(data)-start, "kind": "incomplete_frame"})
            break
        a = b = 0
        for value in data[start+2:end]:
            a = (a+value) & 255
            b = (b+a) & 255
        if data[end:end+2] != bytes((a, b)):
            anomalies.append({"offset": start, "bytes": size+8, "kind": "checksum_failure"})
            pos = start+1
            continue
        frames.append((start, cls, mid, data[start+6:end]))
        pos = end+2
    return frames, anomalies


def pvt_fields(offset, cls, payload):
    if len(payload) != 92:
        raise ValueError("Expected the recorded 92-byte NAV[-2]-PVT layout")
    u4 = lambda n: struct.unpack_from("<I", payload, n)[0]
    i4 = lambda n: struct.unpack_from("<i", payload, n)[0]
    return {"raw_offset": offset, "class": cls, "itow_ms": u4(0),
            "utc": {"year": struct.unpack_from("<H", payload, 4)[0],
                    "month": payload[6], "day": payload[7], "hour": payload[8],
                    "minute": payload[9], "second": payload[10], "nano": i4(16),
                    "valid": payload[11], "t_acc_ns": u4(12)},
            "fix_type": payload[20], "flags": payload[21], "flags2": payload[22],
            "flags3": struct.unpack_from("<H", payload, 78)[0], "num_sv": payload[23],
            "lon_deg": i4(24)*1e-7, "lat_deg": i4(28)*1e-7,
            "height_m": i4(32)*1e-3, "height_msl_m": i4(36)*1e-3,
            "h_acc_m": u4(40)*1e-3, "v_acc_m": u4(44)*1e-3,
            "vn_mps": i4(48)*1e-3, "ve_mps": i4(52)*1e-3, "vd_mps": i4(56)*1e-3,
            "head_mot_deg": i4(64)*1e-5, "head_veh_deg": i4(84)*1e-5,
            "s_acc_mps": u4(68)*1e-3, "head_acc_deg": u4(72)*1e-5}


def retained_pvt(row):
    return bool(row["flags"] & 1) and not bool(row["flags3"] & 1)


def exported_row(row, t0, gnss=False):
    out = {key: row[key] for key in POSITION_FIELDS if key not in ("t_s", "heading_rad")}
    out["t_s"] = (row["itow_ms"]-t0)*1e-3
    speed = math.hypot(row["vn_mps"], row["ve_mps"])
    if row["flags"] & 0x20:
        heading = math.radians(row["head_veh_deg"])
    elif speed >= 1.0:
        heading = math.atan2(row["ve_mps"], row["vn_mps"])
    else:
        heading = math.radians(row["head_mot_deg"])
    out["heading_rad"] = heading
    if gnss:
        out.update({"pos_std_n_m": row["h_acc_m"]*math.sqrt(.1),
                    "pos_std_e_m": row["h_acc_m"]*math.sqrt(.1),
                    "pos_std_d_m": row["v_acc_m"]*math.sqrt(.1),
                    **{f"vel_std_{axis}_mps": row["s_acc_mps"]*math.sqrt(3.0) for axis in "ned"}})
    return out


def compare_rows(exported, reconstructed, fields=POSITION_FIELDS):
    fields = declared_fields(fields)
    validate_rows(exported, fields, "Exported")
    validate_rows(reconstructed, fields, "Reconstructed")
    tolerance = {name: (1e-12 if name.endswith("deg") or name == "heading_rad" else 1e-9)
                 for name in fields}
    maxima, exact, mismatches = {name: 0.0 for name in fields}, Counter(), []
    for index, (actual, expected) in enumerate(zip(exported, reconstructed)):
        differences = {}
        for name in fields:
            a, e = actual[name], expected[name]
            delta = abs(a-e)
            maxima[name] = max(maxima[name], delta)
            exact[name] += a == e
            if not math.isfinite(a) or not math.isfinite(e) or delta > tolerance[name]:
                differences[name] = {"actual": a, "reconstructed": e, "absolute_difference": delta}
        if differences:
            mismatches.append({"row_index": index, "t_s": actual["t_s"], "fields": differences})
    return {"exported_rows": len(exported), "reconstructed_rows": len(reconstructed),
            "row_count_equal": len(exported) == len(reconstructed),
            "absolute_tolerances": tolerance, "relative_tolerance": 0,
            "field_numeric_exact_rows": dict(exact), "max_absolute_difference": maxima,
            "mismatch_rows": mismatches,
            "matches": len(exported) == len(reconstructed) and not mismatches}


def summarize_quality(rows):
    return {"rows": len(rows),
            "fix_type_counts": dict(sorted(Counter(str(r["fix_type"]) for r in rows).items())),
            "fix_ok_counts": dict(Counter(str(bool(r["flags"] & 1)) for r in rows)),
            "invalid_llh_counts": dict(Counter(str(bool(r["flags3"] & 1)) for r in rows)),
            "carrier_solution_counts": dict(Counter(str((r["flags"] >> 6) & 3) for r in rows)),
            "accuracy_ranges": {key: {"min": min(r[key] for r in rows), "max": max(r[key] for r in rows)}
                                for key in ("h_acc_m", "v_acc_m", "s_acc_mps", "head_acc_deg")},
            "first_utc": rows[0]["utc"] if rows else None,
            "last_utc": rows[-1]["utc"] if rows else None}


def audit_source(raw, reference_rows, gnss_rows):
    frames, anomalies = scan_frames(raw)
    fatal_anomalies = [entry for entry in anomalies
                       if entry["kind"] in {"checksum_failure", "incomplete_header", "incomplete_frame"}]
    if fatal_anomalies:
        raise ValueError(f"Raw source contains checksum or incomplete-frame anomalies: {fatal_anomalies}")
    masters = []
    nav = {1: [], 0x29: []}
    counts, versions = Counter(), []
    for offset, cls, mid, payload in frames:
        counts[f"{cls:02x}/{mid:02x}"] += 1
        index = MASTER_OFFSETS.get((cls, mid))
        if index is not None and len(payload) >= index+4:
            tow = struct.unpack_from("<I", payload, index)[0]
            if 0 <= tow < WEEK_MS:
                masters.append({"raw_offset": offset, "class": cls, "id": mid, "itow_ms": tow})
        if cls in nav and mid == 7:
            nav[cls].append(pvt_fields(offset, cls, payload))
        if (cls, mid) == (0x0a, 4):
            versions.append(payload.decode("ascii", "replace"))
    if not masters or any(not nav[c] for c in nav):
        raise ValueError("This narrow audit requires the recorded master and both NAV-PVT channels")
    # A wrap is outside this fixed cohort; do not silently infer an epoch offset.
    for records in nav.values():
        if any(b["itow_ms"] <= a["itow_ms"] for a, b in zip(records, records[1:])):
            raise ValueError("PVT times must strictly increase; week rollover is unsupported here")
    t0 = masters[0]["itow_ms"]
    reference = [r for r in nav[1] if retained_pvt(r)]
    gnss = [r for r in nav[0x29] if retained_pvt(r)]
    ref_check = compare_rows(reference_rows, [exported_row(r, t0) for r in reference])
    gnss_check = compare_rows(gnss_rows, [exported_row(r, t0, gnss=True) for r in gnss], GNSS_FIELDS)
    summary = {"raw_sha256": hashlib.sha256(raw).hexdigest(), "raw_bytes": len(raw),
               "frame_counts": dict(sorted(counts.items())), "framing_anomalies": anomalies,
               "time_origin": {"selection": "First historical master-clock frame in file order; no fitted shift",
                               "first_master": masters[0], "minimum_master_itow_ms": min(x["itow_ms"] for x in masters)},
               "reference_source": "UBX-NAV-PVT 0x01/0x07", "gnss_source": "UBX-NAV2-PVT 0x29/0x07",
               "selection": "gnssFixOK set and invalidLlh clear; all selected rows compared in source order",
               "reference_quality": summarize_quality(reference), "gnss_quality": summarize_quality(gnss),
               "raw_reference_rows": len(nav[1]), "raw_gnss_rows": len(nav[0x29]),
               "reference_comparison": ref_check, "gnss_comparison": gnss_check,
               "mon_ver_payloads": versions,
               "interpretation": "Numerical source reconstruction, not original-exporter execution provenance or independent truth accuracy"}
    return summary, {"reference": reference, "gnss": gnss}
