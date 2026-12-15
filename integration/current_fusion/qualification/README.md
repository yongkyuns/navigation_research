# Reference and road-membership qualification

Audit date: **2026-12-15**, America/Toronto.

This host research audit reconstructs **27,259 reference rows and 1,799 GNSS
input rows** from three raw recordings. Reference accuracy and sensor
independence remain unqualified. None of the **89,092 reference epochs** has
independently established on-road or off-map membership in the inspected
evidence.

The [source record](source_details.json) pins research base
`1ee743dbcb51b231a5f6d0065b0301913d26e451` and upstream
`yongkyuns/imu_gnss_fusion` revision
`54c46be42e56a877b046d8de00d6f52f7c27682b`. It preserves the four-recording cohort,
map, and per-epoch geometry from the [residual study](../residuals/REPORT.md).
Completed execution, numerical reconstruction, reference accuracy, and road
membership are separate claims. Production filter settings remain unchanged.

The [executed summary](evidence/summary.json) and
[artifact manifest](evidence/manifest.json) retain the numerical results and
file hashes. Recovered receiver fields are available for
[loop 001](evidence/urban-short-turn-loop-nominal-001-receiver-fields.jsonl.gz),
[loop 002](evidence/urban-short-turn-loop-nominal-002-receiver-fields.jsonl.gz), and
[stop-go](evidence/urban-stop-go-tight-turns-nominal-001-receiver-fields.jsonl.gz).

## Raw-to-export reconstruction

The public [sf-baseline-data-v1 archive][raw-release] contains 39 raw recordings.
Three match the selected inputs. The checker reads verified archive bytes,
checks each raw member's size and SHA-256, validates UBX checksums, and compares
every exported row against its source channel in order.

| Recording | Reference rows | GNSS rows | Matched raw member |
|---|---:|---:|---|
| Short loop 001 | 5,361 | 354 | `data/ubx_raw_20260312_170548.bin` |
| Short loop 002 | 5,758 | 380 | `data/ubx_raw_20260312_170901.bin` |
| Stop-go | 16,140 | 1,065 | `data/ubx_raw_20260326_221113.bin` |
| Parking | 61,833 | 3,710 | Unresolved |

The references reconstruct from **UBX-NAV-PVT (`01/07`)**; GNSS inputs
reconstruct from **UBX-NAV2-PVT (`29/07`)** in the same respective raw files.
All eight reference fields are checked: relative time, latitude, longitude,
ellipsoid height, north/east/down velocity, and heading. GNSS adds six
position/velocity standard-deviation fields, giving fourteen checked columns.
Counts and order must match; no interpolation, nearest-time pairing, spatial
translation, or fitted clock shift enters the comparison.

Latitude/longitude integers scale by `1e-7` degrees; ellipsoid height and NED
velocity integers scale by `1e-3` metres or m/s. Heading uses vehicle heading
when its validity flag is set, otherwise velocity course at horizontal speed
at least 1 m/s, otherwise motion heading. These rules follow the examined
[historical decoder][old-decoder] and [replay conversion][old-replay].

Every non-heading numeric value matches exactly, including timestamps and all
six GNSS standard deviations. The largest heading difference is
`8.881784197001252e-16 rad`. Relative tolerance is zero; absolute tolerances are
`1e-12` degrees/radians for angles and `1e-9` in the other fields' units.
Missing fields, empty support, malformed CSV, nonfinite values, unordered times,
checksum failures, and incomplete frames fail validation. Stop-go's 36-byte
unframed prefix remains explicit.

### Time and uncertainty transformations

Time is `(iTOW_ms - origin_ms) * 1e-3`. The origin is the first historical
master-clock frame in file order, which can differ from the minimum timestamp:

| Recording | First master | Origin, ms | Minimum master, ms | First reference / GNSS time, s |
|---|---|---:|---:|---|
| Short loop 001 | NAV-PVT | 421567082 | 421567000 | 0 / -0.082 |
| Short loop 002 | NAV-PVT | 421759521 | 421759500 | 0 / -0.021 |
| Stop-go | NAV-ATT | 439891475 | 439891475 | 0.033 / 0.025 |

No GPS-week rollover occurs here; the narrow checker rejects unsupported
rollover. Historical IMU clock-preparation code fits a whole-log affine
sensor-tag mapping ([clock fitting][old-tags], [timeline][old-timebase]). Filter
prefix tests on prepared CSVs establish causality conditional on those inputs,
without establishing causal preparation of the raw stream. This audit does not
reconstruct every raw IMU sample.

All **1,799 GNSS rows** demonstrate these exact transformations:

```
pos_std_n_m = pos_std_e_m = NAV2-PVT.hAcc * sqrt(0.1)
pos_std_d_m = NAV2-PVT.vAcc * sqrt(0.1)
vel_std_n_mps = vel_std_e_mps = vel_std_d_mps = NAV2-PVT.sAcc * sqrt(3.0)
```

The 0.1 and 3.0 values multiply variance relative to squaring those input
accuracy fields. Their actual use is verified beyond their presence as
historical defaults. This does not establish tenfold physical overconfidence:
the receiver estimates are not qualified as calibrated per-axis standard
deviations. Assigning hAcc to both horizontal axes and sAcc to all three velocity
axes does not establish a per-axis or full-covariance contract. Reversing the
multipliers would not automatically yield a justified covariance.

## What the lineage establishes

The [generic refactor][generic-refactor] introduced the current reference files.
Its [packaging script][packager] accepts an existing reference CSV, validates it,
and packages it. The original raw-to-reference writer, invocation, and options
were not recovered. Numerical reconstruction closes the field-mapping question
for three recordings without filling that historical gap by assumption.

Different UBX message IDs do not establish independent physical measurements.
The same-record channel mapping does not identify the actual receiver model,
its internal fusion configuration, or error cross-covariance. Upstream
[dataset documentation][hosted-docs] also cautions that references can come from
another estimator rather than an independent survey.

For estimate/reference errors in a common frame,
`Cov(estimate - reference) = P_est + P_ref - C - Cᵀ`, where `P_est` and `P_ref`
are their error covariances and `C` is their cross-covariance. Scoring their
difference against filter covariance alone needs additional assumptions about
`P_ref` and `C`. The shared channel lineage makes those assumptions material;
this audit establishes neither covariance.

The [official protocol][f9-protocol] defines fix type 3 as a 3D fix and type 4
as combined GNSS/dead reckoning. Recovered counts are:

| Recording | Reference type 3 | Reference type 4 | GNSS type 3 |
|---|---:|---:|---:|
| Short loop 001 | 2,158 | 3,203 | 354 |
| Short loop 002 | 759 | 4,999 | 380 |
| Stop-go | 8,350 | 7,790 | 1,065 |

Thus **15,992 of 27,259 reference rows report combined GNSS/dead reckoning**.
These receiver solutions cannot be promoted to independent truth from their
reference filename. All selected PVT rows have fixOK set, invalidLLH clear,
and carrier-solution indicator zero. Receiver-reported hAcc, vAcc, sAcc,
headAcc, satellite count, UTC validity, and original flags remain available.
They are quality reports, not externally measured error bounds.

All three frame inventories contain zero NAV-COV, NAV2-COV, EELL, HNR-PVT, and
MON-VER messages. They supply no full reference covariance or MON-VER
hardware/firmware identity. Official [F9 HPS 1.40][f9-protocol] and
[M9 ADR 5.15][m9-protocol] interface documents support message interpretation;
compatible layouts do not identify the device used here.

Parking remains unresolved after examining this release and repository history.
The bounded initial-row matching search across 39 raw logs found no match;
another source or transformation remains possible. Its 61,833 reference rows
remain available for conditional geometry diagnostics. All four exported
reference/GNSS pairs pass full schema, finite-value, and time-order validation;
parking's missing raw source remains a separate gap.

## Road membership and review priorities

No supplied independent timed route labels, surveyed trajectory, or video was
found in the inspected research tree and selected upstream history. The
[parking label generator](../benchmark/labels.py) derives labels from the same
reference and explicitly leaves independent verification false. Dataset
descriptions do not establish per-epoch membership. All **89,092 membership
states remain unknown**, rather than becoming negative labels.

The frozen map has 5,106 accepted source ways, all using an assumed 12 m full
width. None has explicit width, estimated-width, elevation, or level tags;
layer is unknown for 5,074 ways. The highway query does not request surveyed
road boundaries, building footprints, or parking-area polygons. Its global
snapshot is `2026-12-13T21:20:59Z`; individual ways lack version and modification
timestamps. See the [map record](../maps/README.md) and
[provenance](../maps/provenance.json).

Retained PR22 geometry supplies these overlapping diagnostics:

| Recording | Eligible distance disagreement | Nearest-heading mismatch | Nearest >20 m | Secondary >50 m | Review intervals |
|---|---:|---:|---:|---:|---:|
| Short loop 001 | 179 | 313 | 0 | 0 | 34 |
| Short loop 002 | 114 | 214 | 0 | 0 | 29 |
| Stop-go | 305 | 567 | 0 | 0 | 53 |
| Parking | 6,567 | 5,504 | 4,685 | 422 | 400 |
| Total | 7,165 | 6,598 | 4,685 | 422 | 516 |

Distance agreement compares the selected distance with the physical minimum
within `1e-7 m`, allowing tied nearest candidates. A chosen road ID alone does
not establish agreement. Nearest-heading mismatch means a retained course
disagreement over 30 degrees; missing headings remain unavailable.

All 4,685 samples beyond 20 m occur in parking's existing outage windows,
`[1122.5,1250)` and `[1447,1506)` seconds, forming six contiguous runs. The
secondary nearest-distance population still retains 422 samples over 50 m;
all select OSM way 187046744, Cornwall Road. This identifies a conditional
association hypothesis without establishing the vehicle's true road or whether
its reference is wrong.

The [516 review intervals](evidence/review-intervals.jsonl.gz) cover selected-distance disagreement,
nearest-heading mismatch, nearest distance over 20 m, and secondary distance
over 50 m. They preserve row/time bounds, sample counts, candidate-way counts,
and `true_membership: unknown`. A false predicate or time gap over 0.5 s ends
a run. Inclusive observed endpoints do not imply continuous coverage. The
6/20/50/100 m limits reproduce PR22 sensitivity choices, not calibrated
membership thresholds. Intervals can overlap and are not a recording partition.

## Reproduce and inspect

Use Python 3.11 or newer; the audit uses the standard library. Exact input and
raw-member hashes are in [source_details.json](source_details.json) and the
[residual input manifest](../residuals/inputs.json). The raw archive is
169,259,580 bytes, SHA-256
`865d0721855d85da63c76794623025ba3bf9fd5ae0674ec15a68dccccd896747`.
Release publication time is separate from capture time.

From the repository root, use fresh checkout/output paths:

```sh
git clone --depth 1 --filter=blob:none --sparse https://github.com/yongkyuns/imu_gnss_fusion.git .cache/qualification-upstream
git -C .cache/qualification-upstream fetch --depth 1 origin 54c46be42e56a877b046d8de00d6f52f7c27682b
git -C .cache/qualification-upstream checkout --detach 54c46be42e56a877b046d8de00d6f52f7c27682b
git -C .cache/qualification-upstream sparse-checkout set web/datasets
mkdir -p .cache/qualification-raw
curl --fail --location --output .cache/qualification-raw/logger-data.tar.gz \
  https://github.com/yongkyuns/imu_gnss_fusion/releases/download/sf-baseline-data-v1/logger-data.tar.gz
python3 integration/current_fusion/qualification/audit.py \
  --datasets .cache/qualification-upstream/web/datasets \
  --raw-archive .cache/qualification-raw/logger-data.tar.gz \
  --output runs/reference-road-qualification
```

The output directory must not already exist. The runner records source/input
hashes and checks for changes during execution. It writes `summary.json`, a
file manifest, receiver-field archives for three sources, and
`review-intervals.jsonl.gz`. Failed validation produces a failure record without
a successful summary. Zero independently qualified membership labels is a
valid completed audit outcome.

The summary also records execution paths and the Python version. These can
differ between hosts; compare the pinned inputs and scientific results when
reproducing the retained run.

## Next modeling experiment

Stratify the three reconstructed recordings by receiver status and compare
NAV-PVT/NAV2-PVT differences with conditional road residuals. Keep this
descriptive: shared receiver error and map displacement remain confounded.
Seek the missing parking raw source, original export options, and independent
timed evidence for both the review intervals and ordinary control intervals.

Hold sensor values and timing fixed in a host ablation of declared variance
hypotheses. Changing the position factor from 0.1 to 1 is a sensitivity
experiment, not calibration. Inspect innovations and their temporal
correlation, with the reference covariance and estimator/reference
cross-covariance still unknown.

In parallel, vary shared receiver/reference error, map displacement, and
off-map travel separately in known-truth simulation. Compare the
road-factor and no-road baselines on identical inputs using true trajectory
error, uncertainty coverage, and incorrect road enforcement. These experiments
can test specific causes of overconfidence; this source audit alone does not
diagnose all of them. Production uncertainty should change only when independent
evidence supports the choice.

[raw-release]: https://github.com/yongkyuns/imu_gnss_fusion/releases/tag/sf-baseline-data-v1
[old-decoder]: https://github.com/yongkyuns/imu_gnss_fusion/blob/ea550140bc8730da500df72acc22273ddc59dac4/sim/src/ubxlog.rs
[old-replay]: https://github.com/yongkyuns/imu_gnss_fusion/blob/ea550140bc8730da500df72acc22273ddc59dac4/sim/src/datasets/ubx_replay.rs
[old-tags]: https://github.com/yongkyuns/imu_gnss_fusion/blob/ea550140bc8730da500df72acc22273ddc59dac4/sim/src/visualizer/pipeline/tag_time.rs
[old-timebase]: https://github.com/yongkyuns/imu_gnss_fusion/blob/ea550140bc8730da500df72acc22273ddc59dac4/sim/src/visualizer/pipeline/timebase.rs
[generic-refactor]: https://github.com/yongkyuns/imu_gnss_fusion/commit/1cf605fc78cb66425ca7a1eddf03772fe26f2018
[packager]: https://github.com/yongkyuns/imu_gnss_fusion/blob/54c46be42e56a877b046d8de00d6f52f7c27682b/scripts/package_dataset.py
[hosted-docs]: https://github.com/yongkyuns/imu_gnss_fusion/blob/54c46be42e56a877b046d8de00d6f52f7c27682b/docs/data/hosted-datasets.md
[f9-protocol]: https://content.u-blox.com/sites/default/files/documents/u-blox-F9-HPS-1.40_InterfaceDescription_UBXDOC-963802114-13138.pdf
[m9-protocol]: https://content.u-blox.com/sites/default/files/documents/M9-ADR-5.15_InterfaceDescription_UBX-22037101.pdf
