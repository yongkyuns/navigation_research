# Causal trajectory-to-road displacement registration

The [continuous road-profile design](DESIGN.md) is the current tentative method and describes the selected registration and continuous output correction together. This page retains the preceding observe-only comparison of registration targets and their continuity.

Can a short history of the navigation trajectory stabilize the lateral displacement proposed by individual Barefoot road segments? The [committed 1 m NHC experiment](../centerline/latch/lateral_position/nhc_synchronized/README.md) demonstrated strong centerline convergence and occasional discontinuities. This experiment replays the committed Barefoot adapter (`c9023bb`) in observe mode on all five original recordings and four full GNSS-mask variants. It compares the instantaneous segment displacement with a robust registration to the connected road profile. The targets are geometry diagnostics. No map factor is fed back into navigation, and absolute accuracy remains unknown.

## Method

The instantaneous displacement is \(d_k=-n_k n_k^\top(p_k-c_k)\) using the admitted finite segment. For the profile, retain up to 40 m and 8 s of moving navigation history, resampled at approximately 3 m travel intervals with at least 9 m support. Follow the causal Barefoot edge sequence and join skipped edges through explicitly allowed, bounded graph connections. Withhold when the current segment is inadmissible, the vehicle is slow, history is insufficient, or the fit is unsupported. Reset history after a disconnected transition or a gap exceeding 2 s.

For each profile, consider up to 20 m of connected upcoming geometry with at most eight successor branches. Only positions acquired by the current epoch enter the fit. The route station of each position is searched over finite segments within 20 m of its original Barefoot station. Ordered assignment enforces directed station progression with a small kinematic tolerance, including a dynamic-programming fallback when independent nearest projections would violate it.

Estimate a common translation with a robust point-to-line loss, finite projection scoring and a weak zero-translation regularizer. For history samples \(p_i\), corresponding stations \(s_i\), and normals \(n_i\),

\[
\min_d \frac{1}{M}\sum_i \rho_2\big(n_i^\top[p_i+d-c(s_i)]\big)+0.005\|d\|^2.
\]

The Huber threshold is 2 m. Endpoint-only projections contribute to finite-route fit scoring and do not create infinite-line or longitudinal observations. Require finite normal support for at least 70% of sampled points. Alternate upcoming branches with similar fit scores and materially different lateral displacements cause abstention. Parameters are held fixed for all nine cases and represent research assumptions. The normalized robust objective and spatial resampling limit the influence of densely repeated observations. The objective does not establish a calibrated statistical information matrix for correlated navigation history.

Two fits use the same profiles and history. The **lateral profile** restricts \(d=a n_k\) directly, preserving the direction of the previously committed lateral position gain. The **full 2D profile** allows horizontal translation, and its projection onto the current road normal is scored separately. A nearly straight profile weakly constrains the along-road direction. The normal-matrix eigenvalue ratio diagnoses this weakness. The comparison contains all candidate estimates, including large changes; no temporal smoothing or correction-rate limit was imposed.

## Results

All nine full observe-only replays completed with exactly the preceding independent baseline state and publication hashes, 1,160,158 navigation epochs and 116,019 association epochs. The iOS continuation retains the same 79 explicitly excluded late receiver records. The current-segment comparison includes moving admitted epochs. Profile continuity is scored on common supported pairs, with coverage reported separately. Values are norms of proposed EN displacement differences, in metres. They are neither applied EKF position injections nor position errors against ground truth.

| Original recording | All-method paired / eligible | Segment / lateral profile displacement RMS (m) | Segment / lateral profile adjacent-change P95 (m) |
|---|---:|---:|---:|
| Short loop 001 | 1,208 / 1,276 | 3.381 / 3.270 | 0.183 / 0.138 |
| Short loop 002 | 1,178 / 1,299 | 2.722 / 2.605 | 0.278 / 0.155 |
| Stop-go | 2,156 / 2,420 | 2.996 / 2.725 | 0.167 / 0.126 |
| iOS mixed road | 4,460 / 4,763 | 3.658 / 3.393 | 0.241 / 0.139 |
| Covered parking | 11,005 / 12,038 | 4.093 / 3.945 | 0.190 / 0.129 |

The original-recording pooled comparison uses 20,007 of 21,796 moving admitted estimates. A sharp corner denotes a directed normal/tangent change of at least 15°. Adjacent pairs use consecutive supported epochs. Re-entry pairs span a missing-support interval up to 2 s and are scored separately, since their changes occur over a longer elapsed time. Only pairs with all estimates contribute to the P95 columns.

| Original-recording vector-change P95 (m) | Common / segment pairs | Segment | Lateral profile | Projected 2D | Full 2D |
|---|---:|---:|---:|---:|---:|
| Adjacent | 19,674 / 21,455 | 0.202 | 0.133 | 0.141 | 0.409 |
| Same segment | 19,240 / 20,976 | 0.184 | 0.118 | 0.127 | 0.399 |
| Sharp adjacent corners | 51 / 67 | 3.554 | 3.464 | 4.336 | 2.241 |
| Sharp re-entry corners | 47 / 75 | 6.886 | 4.945 | 5.609 | 5.148 |
| All sharp corners | 98 / 142 | 5.181 | 4.327 | 4.616 | 4.782 |

On Trafalgar Road from 540–650 s, segment/lateral-profile displacement RMS is 7.244/7.160 m over all 1,018 admitted moving epochs. This retains the large, persistent correction signal. There are no registered profile estimates in either natural indoor GNSS outage window. The lateral profile uses upcoming geometry on only 111 original-recording estimates. The no-lookahead ablation yields 6,381 paired estimates with a 0.028 m RMS difference, indicating that the history contributes most of the observed smoothing.

| Mask | Common / eligible in mask | Segment / lateral profile RMS displacement (m) | Segment / lateral profile adjacent-change P95 (m) |
|---|---:|---:|---:|
| 15 s | 142 / 142 | 2.548 / 2.604 | 0.021 / 0.038 |
| 30 s | 259 / 259 | 3.799 / 3.655 | 0.045 / 0.056 |
| 60 s | 510 / 541 | 4.658 / 4.379 | 0.084 / 0.076 |
| 120 s | 441 / 591 | 3.810 / 4.388 | 0.102 / 0.082 |

Sharp-corner samples within the artificial masks are sparse, so the pooled original-recording transitions characterize that behavior more broadly. Across the five originals, the worst adjacent lateral-profile estimate change reaches 12.014 m and the full 2D estimate changes by 30.742 m. Both can occur on a fixed current segment as the historical correspondence or weakly observable direction changes. At a parking-drive corner near 1783.92 s the full 2D shift changes by 18.119 m while the lateral-only fit changes by 0.625 m and the segment estimate by 2.413 m. The second-to-first normal eigenvalue ratio increases from effectively zero to 0.019 at that point. At an iOS re-entry near 45.09 s the lateral profile jumps 9.011 m versus 6.886 m for the segment approach. These failures, and the absence of an independently qualified error covariance, remain important limitations for any filter integration.

## Viewer and reproduction

The local `Fusion Barefoot Trajectory Profile.app` uses the existing native egui geographic basemap and frozen graph, showing map-free navigation and the segment, lateral-profile and optional full-2D registration targets. The full-drive and GNSS-outage selectors, corner/large-step picker and displacement magnitude, East, North and adjacent-change plots allow inspection of actual epochs. The Metrics and Plots controls expand the map area. Full-drive plots preserve extrema when display points are reduced, and the retained comparison contains every association epoch. Missing profile support appears as gaps, with no interpolation across unsupported route periods.

Prepare the pinned [Barefoot jar](../../README.md#reproduce), and use Python 3.12 with NumPy 2.3.5. The capture uses the pinned evaluator and original committed adapter and viewer layers. From the repository root:

```sh
fusion="$PWD/integration/current_fusion/benchmark/barefoot/fusion"
checkout=/tmp/profile-evaluator
python3 integration/current_fusion/benchmark/build.py \
  --upstream /path/to/imu_gnss_fusion --output "$checkout"
git -C "$checkout" apply --index "$fusion/road-barefoot.patch"
git -C "$checkout" apply --index "$fusion/map_view/egui-comparison.patch"
(cd "$checkout" && cargo +1.90.0 build --release --locked -p fusion_tools --bin visualizer)
uv run --no-project --python 3.12 python "$fusion/trajectory_profile/capture.py" \
  --build "$checkout" --binary "$checkout/target/release/visualizer" \
  --jar /path/to/barefoot-0.1.5-matcher-jar-with-dependencies.jar --output /tmp/profile-capture
uv run --no-project --python 3.12 --with numpy==2.3.5 python "$fusion/trajectory_profile/run.py" \
  --capture /tmp/profile-capture --output /tmp/profile-results
git -C "$checkout" apply "$fusion/trajectory_profile/egui-profile.patch"
(cd "$checkout" && cargo +1.90.0 build --release --locked -p fusion_tools --bin visualizer)
"$checkout/target/release/visualizer" --profile-registration /tmp/profile-results/comparison.json
```

The [capture manifest](evidence/capture-manifest.json), [per-recording summary](evidence/summary.json), [pooled corner analysis](evidence/aggregate.json), [retained map and time series](evidence/comparison.json.gz) and [manifest](evidence/manifest.json) preserve provenance and diagnostic outcomes. All five registration tests and 25 existing road evaluator tests passed, and the hardware visualization test was ignored. The map and displacement plots were verified in the running native viewer. Automated interaction with the corner picker timed out.

The [subsequent 2D profile fusion experiment](fusion/README.md) uses these same targets at accepted NHC epochs to evaluate actual fused navigation trajectories and their abruptness.
