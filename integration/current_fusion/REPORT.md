# Current-filter road-aiding results

**Evaluation date: 2026-12-14**

The road-segment POC now runs against the current `imu_gnss_fusion` implementation through its existing evaluation tool. Independent OSM geometry supplies useful road associations on most of these recordings. The measured coordinate benefit is small, and the covered-parking intervals still lack new usable map constraints. These results support further research in this repository; they do not yet justify promoting road feedback into the upstream filter.

All five default-profile recordings were attempted: **four qualified and the phone recording was rejected by the unchanged upstream timing contract**. The default run therefore retains `qualification_passed: false`. A separate phone run, with an explicitly selected 200 ms buffer in every arm, completed and qualified. The default rejection remains part of the evidence. See the [default-profile summary](evidence/default-profile-summary.json) and [200 ms phone summary](evidence/phone-buffer-200ms-summary.json).

## Experiment and implementation

The source pin is `imu_gnss_fusion` commit `54c46be42e56a877b046d8de00d6f52f7c27682b`, with Rust 1.90.0. The research change starts from `navigation_research` main at `17d7eded1f13cd0a943a009f6cc164321a3afaf7`. A checked [research patch](patches/road-map-poc.patch) is applied to an isolated checkout. Upstream branches and the earlier research experiments remain unchanged. The patch extends the shared native/browser evaluator; the Python runner prepares inputs, invokes that evaluator, and compares exports. [Source and reproduction details](README.md).

Each qualified recording uses the same physical navigation profile and input samples in three arms:

| Arm | Navigation behavior | Map output |
| --- | --- | --- |
| `none` | Original navigation without road observations | Independent baseline |
| `observe` | Identical navigation | Causal candidates, selected corridor or withholding reason |
| `assist` | Independent baseline plus a separate aided filter | Finite-width lateral road conditioning and its status |

Association uses past and current map-free navigation. It does not read future fixes, the aided estimate, or recorded reference positions to choose a road. Reference positions are used only for evaluation. The evaluator's existing mounting-initialization policy is shared by every arm. Relative candidate support is a geometric ranking, without a calibrated probability of correct road identity.

Preparation verifies the upstream pin, patch, dependency lock, source tree, and dataset hashes. An identical adapter in the unmodified and patched checkouts compares evaluator outputs as IEEE-754 bits, including navigation, covariance, alignment and map traces. The independent baseline is also compared across the three arms. These checks passed for **353,376 initialized epochs** across the four default-profile successes and the separate phone run. Aided output was available at every corresponding epoch. This establishes preservation of the tested baseline behavior, not statistical covariance calibration. [Default evidence](evidence/default-profile-summary.json), [phone evidence](evidence/phone-buffer-200ms-summary.json).

The interrupted implementation had two association problems that are now covered by regressions. A projection beyond a finite segment endpoint is withheld, and each road chain's nearest geometry is chosen before heading filtering so a farther, conveniently oriented segment cannot replace it. The aided filter additionally checks the sensor-conditioned position and the proposed road-corrected position against finite longitudinal support. Failure withholds the factor without pulling the estimate toward an endpoint. Rejected factors preserve the ordinary covariance batching schedule and do not consume a geometry cell. [Validation](evidence/validation.json).

Map uncertainty is retained as one shared two-dimensional translation prior. Navigation/map cross-covariance follows forecasts, sensor conditioning and rotation resets, while the map mean and marginal covariance remain fixed. The interval update is a Schmidt-style moment projection. Independent augmented-state numerical checks cover this algebra and the timing/retry lifecycle. They do not establish that the assumed map-error model fits the real roads.

## Map input and assumptions

The frozen extract contains **5,106 accepted ways and 18,963 directed edges**. Its expanded query box contains all 3,710 raw GNSS fixes from the covered-parking recording, compared with 1,301 in the historical box. The query was selected from the raw-GNSS extent and neighboring margin; no reference-derived road geometry or route pruning was used. This measures query-extent coverage, not completeness of the parking interior. [Map record](maps/README.md), [coverage counts](maps/coverage.json).

Every accepted way lacks an explicit width tag. The experiment therefore assumes **12 m total corridor width**, a **1.5 m horizontal map-translation standard deviation**, and **1 m² independent local residual variance** per new 10 m spatial cell. These values are experimental assumptions, without surveyed validation. A used cell cannot supply new independent information on a later visit. The expanded graph retains one-way information and shared-node connectivity. Its 132 turn-restriction relations are retained but not enforced; height, lane connections and parking-floor geometry are unsupported. The map snapshot is later than the recordings. [Map assumptions and source details](maps/README.md).

Map background tiles only support visual inspection. The frozen graph supplies estimator geometry. A visible background road does not establish that the estimator has an admissible corridor there. The OSM extract and derived graph retain **© OpenStreetMap contributors**, under ODbL 1.0.

## Recorded-reference results

Errors are horizontal displacement from the recorded reference at matched initialized epochs. Scores include the full available paired trajectory, including times when association withholds feedback. Reference interpolation does not extrapolate beyond coverage or bridge large gaps. The reference has not been established as surveyed absolute truth. Positive percentage reduction below means lower RMSE. [Full metrics](evidence/default-profile-summary.json).

| Recording | Paired epochs | Baseline RMSE, m | Aided RMSE, m | RMSE reduction |
| --- | ---: | ---: | ---: | ---: |
| `urban-short-turn-loop-nominal-001` | 16,114 | 3.577284 | 3.577338 | −0.0015% |
| `urban-short-turn-loop-nominal-002` | 18,257 | 0.597919 | 0.597426 | 0.0825% |
| `urban-stop-go-tight-turns-nominal-001` | 52,641 | 0.726923 | 0.726920 | 0.0003% |
| `covered-parking-urban-drive-gnss-outage-001` | 201,360 | 3.112082 | 3.070548 | 1.3346% |

The three shorter reference-bearing drives show essentially unchanged coordinate error. The parking drive improves by **0.0415 m RMSE** overall. Its 95th-percentile error decreases from 6.164755 m to 5.946277 m, and its maximum decreases from 27.488809 m to 27.363864 m. This is a modest improvement on one recording, without evidence of broad accuracy improvement across routes.

Association availability and applied factors are different quantities:

| Recording | Association samples with a selected corridor | Newly applied cells |
| --- | ---: | ---: |
| Short loop 001 | 1,600 / 1,612 (99.26%) | 157 |
| Short loop 002 | 1,813 / 1,826 (99.29%) | 147 |
| Stop/go and tight turns | 5,105 / 5,265 (96.96%) | 341 |
| Covered-parking drive | 17,564 / 20,172 (87.07%) | 1,229 |
| Phone, explicit 200 ms buffer | 6,278 / 6,465 (97.11%) | 788 |

Repeated selected corridors usually refer to previously used cells and therefore do not become repeated independent measurements. There are no independent road-identity labels, so these availability percentages cannot be reported as correct-road rates. The phone recording has no reference position and supplies no coordinate-accuracy score. [Association audit](evidence/association-audit-2048.json), [phone summary](evidence/phone-buffer-200ms-summary.json).

## What happened during the parking gaps

The fixed natural-gap windows show different magnitudes of improvement:

| Window, s | Paired epochs | Baseline RMSE, m | Aided RMSE, m | RMSE reduction | New factors applied inside window |
| --- | ---: | ---: | ---: | ---: | ---: |
| 1122.5–1250.0 | 12,687 | 6.581564 | 6.375788 | 3.1266% | **0** |
| 1447.0–1506.0 | 5,871 | 10.408550 | 10.377817 | 0.2953% | **0** |

There were only **17 supported associations out of 1,269 samples** in the first window and **11 out of 587** in the second. Every supported association was `DuplicateCell`. Consequently, the improvement in these windows is carried forward from earlier corrections; this run does **not demonstrate map aiding inside the covered-parking intervals**. Increasing cell capacity did not change that finding. [Window metrics](evidence/default-profile-summary.json), [factor-status audit](evidence/association-audit-2048.json).

The audit uses the map-free trace and frozen graph, without reference positions. It found median distances to the nearest finite road geometry of 41.10 m and 38.54 m in the two windows. Most samples fell outside the search extent; others failed the distance gate or projected beyond segment endpoints. Those results establish limited usable support for the estimated trajectory. They do not independently distinguish absent interior geometry from navigation error or identify the vehicle's true road.

![Parking-window reference errors and road-feedback availability](evidence/parking-outages.png)

The appropriate next map question is whether independently obtained geometry covers these traversed parking paths. Loosening gates or extending road endpoints would not resolve that missing evidence.

## Phone timing failure and explicit buffer experiment

With the default **100 ms** buffer, both the unmodified control and patched no-map evaluator reject the same GNSS fix at **543.612842560 s**. At admission, the estimated delay is 102.001362 ms. Its corrected physical timestamp is 543.510841198 s, while the filter has already consumed 543.511013031 s: the fix is approximately **0.172 ms too late**. Upstream's `ObservationTooLate` check rejects this unsupported chronology. The IMU and GNSS timestamps are strictly increasing. [Default failure record](evidence/default-profile-summary.json), [timing diagnostic](evidence/phone-timing-diagnostic.log).

The separate experiment changes only the existing buffer setting to **200 ms**, identically in the control, patched baseline, association-only and aided runs. It completes with 64,645 matched navigation epochs and exact baseline parity. The control diagnostic delivers all 67,101 IMU samples and 673 GNSS fixes, drains EOF successfully, and ends at the final IMU timestamp, 673.042710662 s. Its learned delay ranges from −0.418335 ms to 119.834006 ms, with at least 81.510395 ms admission margin. These are estimated delay values, not independent measurements of the phone's physical latency. [Buffered-run summary](evidence/phone-buffer-200ms-summary.json), [buffered diagnostic](evidence/phone-buffer-200ms-diagnostic.log).

The phone result establishes successful execution under that explicit profile. It neither repairs upstream's default behavior nor supplies a position-accuracy claim. CI keeps the default rejection as an expected negative control and checks the buffered run separately.

## Resource findings and validation

The initial 512-cell history exhausted at **607.008586 s**, before either parking gap, and withheld 10,658 later proposals as `HistoryFull`. The audit measured at most **1,229 distinct proposed cells per recording** in the four audited default recordings. The research capacity was increased to **2,048 IDs**, occupying **16 KiB**, and the full default suite was rerun. The final parking run applies 1,229 cells with no history exhaustion. Entries are never evicted and counted again. This bound covers the evaluated recordings; it is not a general trip-length guarantee. [512-cell evidence](evidence/parking-association-audit-512.json), [2,048-cell evidence](evidence/association-audit-2048.json).

Measured `size_of` values for this x86-64 host build are:

| Object | Unmodified control | Research build |
| --- | ---: | ---: |
| `SensorFusion` | 12,104 bytes | 27,800 bytes |
| `NavigationFilter` | 2,480 bytes | 19,192 bytes |

These are object sizes, including fixed research storage. They exclude evaluator heap, graph/index storage and call stacks, and do not establish MCU RAM, flash or execution-time costs. The graph's compact JSON alone is 8,780,493 bytes. A bounded candidate query does not make this complete host POC suitable for embedded deployment. [Build and command records](evidence/default-profile-summary.json), [map sizes](maps/coverage.json).

Validation passed **116 sensor-fusion tests, 130 evaluator library tests, two replay-equivalence tests and 23 Python tests**, plus one separately invoked native road-workspace render test: **272 executed passing checks** in those groups. The WASM build check also passed. Other opt-in profiling/render tests were not included in that total. The rendered synthetic workspace checks presentation; it does not establish live browser interaction or hardware behavior. The validation record distinguishes checks rerun after the export correction from retained checks of unchanged components. [Validation record](evidence/validation.json), [rendered workspace](evidence/evaluator-synthetic-road.png).

Pre-merge review found that CSV export carried a road-update status onto later navigation rows. The exporter now emits `corridor_status` only at the update's exact epoch; `road_edge` and `association_reason` retain the last observed association context. Qualification checks every CSV against the JSON event stream. All recordings were replayed after this correction. The paired-export archive supersedes the earlier CSV status column; the comparison record verifies the unchanged navigation and JSON results. [CSV correction and comparisons](evidence/csv-export-review.json).

## Next research steps

1. **Verify geometry for the two parking traversals.** Obtain independent interior/path information and inspect the retained source way IDs. Establish whether missing geometry, an incorrect level, or navigation error explains the observed separation before changing association gates.
2. **Test an outage where road support actually exists.** Use a predeclared interval on a mapped outdoor segment, preserve all three arms and score every paired epoch. Count newly applied cells inside the outage separately from information inherited at its start.
3. **Test map assumptions with controlled truth.** Vary map translation, corridor width and spatial correlation while keeping the input motion fixed. Assess state-error coverage and false associations, including parallel roads and forks. Current algebra tests alone cannot qualify covariance consistency.
4. **Resolve the timing contract separately upstream.** Use the phone failure to test learned delay against retained history. Keep any explicit profile choice recorded and matched across arms; do not silently skip late fixes.

Upstream adoption should wait for demonstrated in-outage information, independently assessable road identity, covariance validation and a justified target resource budget. The current research integration supplies the common evaluator and reproducible controls needed to investigate those specific gaps.
