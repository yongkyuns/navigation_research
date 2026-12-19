# Joint map and lane filtering on the full recordings

Can the navigation filter use persistent road and lane uncertainty to constrain drift during GNSS loss while preserving trajectory continuity? This experiment tests the [joint measurement model](../README.md) after the [21-state observability study](../full_state/README.md). It starts with the pinned navigation baseline and original causal Barefoot association, then adds one opt-in joint estimator.

All nine full replays completed. Map proximity improved in three of the four artificial outages, but the longer outages exposed substantial trajectory discontinuities. The current configuration remains an experimental model. Nearest frozen road distance measures geometric adherence without a surveyed position reference. Indoor distances have particularly limited diagnostic meaning.

## Implemented model

The joint EKF augments the existing 21 navigation errors with three nuisance errors \((\delta\beta_E,\delta\beta_N,\delta l)\). For a finite, supported directed road with normal \(n\) and centerline point \(c\), its scalar residual is

\[
h = n^\top[p_R(x)-c-\beta]-l,\qquad
H=[\,n^\top J_R\quad -n^\top\quad -1\,].
\]

The rear-axle Jacobian includes navigation position, attitude, mounting and rear-distance errors. The complete joint covariance contains the 21-by-21 navigation block, the 21-by-3 cross-covariance and the 3-by-3 nuisance block. The map gain updates all correlated navigation states and the nuisance means. The existing navigation transition, sensor innovation cross-covariances and error-injection reset Jacobian also propagate and condition the joint covariance. The map translation is static and retained through road changes and off-map periods.

The configuration is fixed across the nine runs.

| Model component | Assumption |
|---|---|
| Shared map displacement | 1.5 m prior standard deviation per EN axis |
| Lane entry | Zero-mean Gaussian with variance \(\max(w^2/3,4\,\mathrm{m}^2)\), where \(w\) is the existing road half-width |
| Lane keeping | Random walk, 0.04 m²/s |
| Connected way change | Moment-matched mixture of continued offset (50%, plus 4 m² variance) and fresh lane prior (50%) |
| Disconnected change or support gap over 0.5 s | Retire the old lane, initialize a fresh independent lane on re-entry |
| Local geometric discrepancy | 1 m standard deviation |
| Factor admission | Causal Barefoot association, finite shifted-map segment, aided heading compatibility, normalized innovation squared at most 9 |
| Timing | Accepted rear-axle NHC epochs (10 Hz), with initialization and transition epochs withheld |

Successive connected segments of the same directed OSM way retain the lane state. All supported subsequent epochs are eligible, including repeated visits to the same map cell. No map residual is applied during an unsupported transition. The scalar factor eliminates the free along-road station locally.

This is a conditional single-branch approximation of the derived hybrid model. The spatial basis is a common EN translation. Local map deformation, alternative road hypotheses, explicit connector uncertainty and a calibrated off-map probability are outside this implementation. The lane and map priors, turn mixture weights and conditional independence of the local geometric discrepancy are assumptions requiring independent calibration. The residual study does not identify those parameters.

## Full-recording results

Distances use the nearest finite segment of the same frozen graph, sampled at approximately 10 Hz and the final state. The direct map position step is the norm of the three-dimensional navigation position injection at a single map factor. The complete 100 Hz navigation histories are used to calculate injection and kinematic impulse diagnostics.

| Recording | Baseline centerline RMS (m) | Joint centerline RMS (m) | Applied factors | Max direct position step (m) |
|---|---:|---:|---:|---:|
| Short loop 001 | 3.101 | 3.076 | 1,199 | 0.023 |
| Short loop 002 | 2.736 | 2.741 | 1,179 | 0.071 |
| Stop-go tight turns | 3.993 | 3.984 | 2,296 | 0.030 |
| iOS mixed road* | 3.689 | 3.267 | 4,434 | 0.876 |
| Covered parking | 13.022 | 12.930 | 11,136 | 1.100 |

\* The iOS full continuation uses the same 79 explicitly excluded late GNSS records as the preceding observability baseline.

On the covered-parking drive, RMS distance to Trafalgar Road during 540–650 s changes from 7.207 m to 7.137 m despite 995 factors. During the 1030–1070 s return it changes from 0.857 m to 0.825 m. Lane and map uncertainty permit a persistent offset, so absolute centerline adherence remains weak on the first pass. The two natural indoor windows have nearest-road RMS distances of 42.287 → 41.862 m and 38.757 → 38.820 m. These distances describe proximity to an outdoor road graph.

## Artificial GNSS outages

Each mask removes GNSS by acquisition time from the same covered-parking recording. The map factor can operate before, during and after the mask. The table scores the masked interval, while the viewer and retained inputs cover the entire drive.

| Mask | Baseline RMS (m) | Joint RMS (m) | Applied / accepted NHC | Max direct step in mask (m) | Full drive max step (m) |
|---|---:|---:|---:|---:|---:|
| 15 s, 160–175 s | 2.552 | 2.976 | 139 / 149 | 0.103 | 1.127 |
| 30 s, 180–210 s | 3.749 | 2.363 | 248 / 298 | 0.115 | 1.112 |
| 60 s, 180–240 s | 4.511 | 2.186 | 470 / 597 | 0.551 | 4.575 |
| 120 s, 700–820 s | 4.452 | 3.731 | 529 / 1,194 | 14.991 | 14.991 |

The full-rate horizontal kinematic impulse is the difference between the position increment and the trapezoid-integrated horizontal velocity at successive physical navigation epochs. Its 99th percentile for baseline/joint during these masks is 0.007/0.027, 0.030/0.060, 0.222/0.420 and 0.095/0.119 m respectively. The 60 s mask exhibits up to 25.57 m paired horizontal separation from baseline and a 4.575 m direct map injection at 363.094 s, long after GNSS returned. During the 120 s mask, an 18.533 m pre-fit residual at 779.149 s produced a 14.991 m injection. Its innovation variance was 68.534 m², giving a normalized innovation squared of approximately 5.01, which passes the gate.

These outcomes expose the remaining discrete-association and continuity problem. Increasing navigation uncertainty during loss allows a large geometric residual to pass the Gaussian gate. The gate evaluates the conditional residual against its variance and cannot independently establish road identity. Coupling the map into the full navigation state also propagates the effects of an incorrect factor between observation epochs. Road adherence alone cannot validate the resulting navigation accuracy. The experiment does not establish a qualified alternative to the clean baseline.

## Reproduce and view

Prepare the [pinned Barefoot jar](../../../README.md#reproduce). From the research repository root, prepare the baseline checkout and apply the original Barefoot and egui layers followed by the joint filter patch.

```sh
fusion="$PWD/integration/current_fusion/benchmark/barefoot/fusion"
checkout=/tmp/joint-map-lane-evaluator
python3 integration/current_fusion/benchmark/build.py \
  --upstream /path/to/imu_gnss_fusion --output "$checkout"
git -C "$checkout" apply --index "$fusion/road-barefoot.patch"
git -C "$checkout" apply --index "$fusion/map_view/egui-comparison.patch"
git -C "$checkout" add tools/examples/road_consistency_probe.rs
git -C "$checkout" apply "$fusion/joint_model/fusion/joint-map-lane.patch"
git -C "$checkout" add -N sensor_fusion/src/research_road/joint.rs
(cd "$checkout" && cargo +1.90.0 build --release --locked -p fusion_tools --bin visualizer)
python3 "$fusion/joint_model/fusion/run.py" \
  --build "$checkout" --binary "$checkout/target/release/visualizer" \
  --jar /path/to/barefoot-0.1.5-matcher-jar-with-dependencies.jar \
  --output /tmp/joint-map-lane-run
"$checkout/target/release/visualizer" --outage-comparison /tmp/joint-map-lane-run/comparison.json
```

The existing egui map offers all five complete recordings and four full masked replays with a geographic basemap, frozen road graph, baseline/joint track toggles, publication-time cursor, and fit-drive/outage controls. The prepared local app is `.cache/barefoot-map-view/Fusion Barefoot Joint Map Lane.app`.

The [summary](evidence/summary.json) retains the per-case outcomes, source and input provenance, event counts, direct corrections across all navigation-state groups and impulse statistics. The [compressed comparison](evidence/comparison.json.gz) retains both full display trajectories for every run, and the [paired track analysis](evidence/track-comparison.json) includes natural-outage displacements. The runner verifies baseline state and publication hashes against the prior independent baseline, checks the exported JSON/CSV consistency and verifies each map factor's accepted NHC epoch and causal availability. All nine cases supplied 1,160,158 paired states and 64,511 applied factors with no invalid covariance or new late receiver rejections. The [test log](evidence/tests.log) records 92 passing tests and one ignored hardware visualization test. The native egui map was opened and the 120 s outage zoom verified with the actual basemap visible.
