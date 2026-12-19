# Fusing the causal 2D profile target

Can the [trajectory-to-road registration target](../README.md) improve the actual navigation trajectory while reducing the large corrections of the committed [1 m NHC-synchronized segment factor](../../centerline/latch/lateral_position/nhc_synchronized/README.md)? This experiment retains that committed Barefoot/position-only evaluator and adds a research-only 2D profile factor. It evaluates the five full recordings and four full-drive GNSS masks with identical acquisition exclusions and the independent, map-free baseline. Both aided arms are eligible from the beginning of each recording.

The 2D targets come from the exact previously evaluated causal registration results. The profile exporter independently replays every source association, verifies the recorded 2D translations sample-for-sample, and exposes the normal information of the selected fit. The profile estimator remains a host-side Python experiment. The fused outputs are produced by the native navigation filter and the existing NHC update schedule.

## Measurement model

At a physical NHC epoch, use the most recent available profile translation \(d_s\), expressed in the fixed map EN frame, and transport it to the current independently published shadow position \(p_k^b\):

\[
z_k=A p_k^b+d_s,\qquad h(x_k)=A p_k.
\]

Here \(A\) projects the IMU position to the fixed map EN frame, including the same origin convention for both positions. The translation changes slowly over the short source-age interval. The source must be available at the correction request and at most 0.2 s old, the current shadow position and association must already be published, and the current selected edge must agree with the source edge. Each source target can be applied at most once. A simulated 20 ms profile computation delay is added to the Barefoot shadow publication time. Unsupported targets and missing causal support withhold the factor.

The fit provides the unregularized weighted normal matrix

\[
G=\frac{1}{M}\sum_i w_i n_i n_i^\top
 = U\operatorname{diag}(\lambda_1,\lambda_2)U^\top,\quad \lambda_1\geq\lambda_2.
\]

The numerical prior used to stabilize registration supplies zero observation information. Use the two directional strengths \(\lambda_1\) and \(\max(0,\lambda_2-0.05\lambda_1)\), divided by \(\max(1\,\mathrm{m}^2,\mathrm{RMS}_{fit}^2)\). The weak-direction taper is continuous at its cutoff. Straight-road profile geometry therefore supplies one lateral factor, while geometrically supported turns can supply two horizontal components. The floor retains the committed 1 m strength for a well-supported consistent line. Fit discrepancy weakens the position factor. These are research weighting assumptions.

The factor forms two whitened residual rows, each with unit measurement variance, and conditions the current sensor-conditioned navigation covariance with a 2-by-2 innovation matrix. The gain of each component is projected onto its own horizontal direction in the position subspace, matching the committed restricted gain in the rank-one limit. The generalized Joseph update uses the actual restricted gain and the original 21-state navigation covariance. No direct velocity, attitude or calibration injection is introduced. Only actual accepted NHC epochs can apply the factor.

This factor represents compatibility with a sliding profile. Its target shares navigation-input uncertainty with the aided estimator, and successive windows overlap substantially. The directional weights provide an experimental feedback strength and are not independently calibrated Gaussian measurement information. The independent-shadow replay, target transport and explicit availability checks qualify causality; they do not establish statistical independence. There is no additional correction cap or output smoothing in this comparison.

The profile uses its finite connected-route support rather than restricting the 2D factor to the current single finite line. The original segment arm retains its finite segment applicability checks. Both estimators withhold road aiding when their association/target support fails.

## Evaluation

All estimates are compared by nearest finite frozen centerline distance, direct map position injection, paired separation from the baseline, and full-rate horizontal kinematic impulse. The latter measures position increment minus trapezoid-integrated velocity and includes ordinary navigation updates. The reference CSV does not enter any of these metrics. Nearest-road distance during indoor travel is descriptive proximity to the outdoor graph, and these recordings provide no surveyed lateral position reference.

The egui comparison displays actual navigation trajectories from the baseline, committed segment factor and 2D profile factor, with a geographic map, full-drive/outage fits and diagnostic plots for nearest centerline distance, paired separation and horizontal impulse.

### Results

All 18 aided replays completed with the same 1,160,158 independent navigation epochs per arm and bit-identical baseline states and publication times. Of 63,932 exported profile targets, 61,900 were applied at accepted NHC epochs. Only 2,980 applied factors (4.8%) qualified both horizontal directions. The segment arm applied 87,094 factors. Both arms retained the fixed geometry and filter settings across recordings.

Each row compares the full recording, or the selected outage window of its full-drive replay. Centerline RMS is descriptive map proximity. The impulse P99 measures abruptness including conventional navigation updates, while the largest map step measures the direct position injection attributable to the map factor.

| Recording / window | Centerline RMS B / S / P (m) | Impulse P99 B / S / P (cm) | Largest map step S / P (m) |
|---|---:|---:|---:|
| Short loop 001 | 3.10 / 1.99 / 2.64 | 1.55 / 9.93 / 9.18 | 3.01 / 0.19 |
| Short loop 002 | 2.74 / 1.74 / 2.42 | 1.66 / 9.31 / 8.24 | 1.48 / 0.15 |
| Stop-go | 3.99 / 2.29 / 2.58 | 1.44 / 7.67 / 4.47 | 6.07 / 0.19 |
| iOS mixed road | 3.69 / 0.89 / 2.17 | 6.10 / 16.50 / 13.20 | 4.57 / 3.02 |
| Covered parking | 13.02 / 12.45 / 12.55 | 3.47 / 11.71 / 9.61 | 9.37 / 5.66 |
| 15 s mask | 2.55 / 0.68 / 0.62 | 0.73 / 7.30 / 7.02 | 0.23 / 0.20 |
| 30 s mask | 3.75 / 0.84 / 1.09 | 3.03 / 9.04 / 8.78 | 0.23 / 0.28 |
| 60 s mask | 4.51 / 0.80 / 1.52 | 22.19 / 27.97 / 26.08 | 4.41 / 6.09 |
| 120 s mask | 4.45 / 2.75 / 3.54 | 9.48 / 13.20 / 8.63 | 13.98 / 11.48 |

B denotes baseline, S the committed segment factor and P the fused 2D profile factor. In the full parking drive the 540–650 s Trafalgar Road interval reaches 7.21 / 0.40 / 0.61 m RMS from that road's centerline, and the 1030–1070 s interval reaches 0.86 / 0.09 / 0.13 m. Both aided arms apply zero factors within the two natural indoor outage windows (1122.5–1250 s and 1447–1506 s). The large indoor contribution to the full-drive RMS remains descriptive only.

The profile reduces the 99th-percentile impulse in all nine comparisons relative to the segment factor and substantially reduces the largest map steps on the three short original recordings. It generally converges less strongly to the centerline. Large corrections remain possible in the parking drive at 1113.098 s (5.66 m), in the 60 s mask at 232.348 s (6.09 m), and in the 120 s mask at 780.656 s (11.48 m). All three are rank-one updates. The last event has an 11.67 m dominant residual and 61.12 m² innovation variance, so the filter takes a large position correction even with the profile geometry weighting. This establishes that the 2D profile alone does not resolve discontinuities under large navigation uncertainty.

The native `Fusion Barefoot 2D Profile.app` was opened and verified with the geographic basemap and three fused trajectories. The [summary](evidence/summary.json), [comparison data](evidence/comparison.json.gz), [capture manifest](evidence/capture-manifest.json), [target manifest](evidence/target-manifest.json) and [provenance manifest](evidence/manifest.json) preserve the metrics, displayed trajectories and reproduction hashes. All 97 selected Rust tests passed, including the restricted rank-one and rank-two position updates. One hardware visualization test was ignored. No aided receiver rejection or invalid-covariance update occurred. The full experiment is a host replay and has not been profiled on the ESP32-S3.

## Reproduce

Prepare the [pinned Barefoot jar](../../../README.md#reproduce), Python 3.12 with NumPy 2.3.5, and the pinned upstream navigation checkout. From the research repository root:

```sh
fusion="$PWD/integration/current_fusion/benchmark/barefoot/fusion"
checkout=/tmp/profile-fusion-evaluator
python3 integration/current_fusion/benchmark/build.py \
  --upstream /path/to/imu_gnss_fusion --output "$checkout"
git -C "$checkout" apply --index "$fusion/road-barefoot.patch"
git -C "$checkout" apply --index "$fusion/map_view/egui-comparison.patch"
git -C "$checkout" add tools/examples/road_consistency_probe.rs
git -C "$checkout" apply --index "$fusion/centerline/zero-width.patch"
git -C "$checkout" apply --index "$fusion/centerline/latch/continuous-centerline.patch"
git -C "$checkout" apply --index "$fusion/centerline/latch/lateral_position/lateral-position.patch"
git -C "$checkout" apply --index "$fusion/centerline/latch/lateral_position/gnss_synchronized/gnss-synchronized.patch"
git -C "$checkout" apply --index "$fusion/centerline/latch/lateral_position/nhc_synchronized/nhc-synchronized.patch"
(cd "$checkout" && cargo +1.90.0 build --release --locked -p fusion_tools --bin visualizer)
uv run --no-project --python 3.12 python "$fusion/trajectory_profile/capture.py" \
  --build "$checkout" --binary "$checkout/target/release/visualizer" \
  --jar /path/to/barefoot-0.1.5-matcher-jar-with-dependencies.jar --output /tmp/profile-fusion-capture
uv run --no-project --python 3.12 --with numpy==2.3.5 python "$fusion/trajectory_profile/fusion/export_targets.py" \
  --capture /tmp/profile-fusion-capture --output /tmp/profile-fusion-targets
git -C "$checkout" apply "$fusion/trajectory_profile/fusion/profile-fusion.patch"
git -C "$checkout" add -N sensor_fusion/src/research_road/profile.rs
(cd "$checkout" && cargo +1.90.0 build --release --locked -p fusion_tools --bin visualizer)
uv run --no-project --python 3.12 python "$fusion/trajectory_profile/fusion/run.py" \
  --build "$checkout" --binary "$checkout/target/release/visualizer" \
  --capture /tmp/profile-fusion-capture --targets /tmp/profile-fusion-targets \
  --jar /path/to/barefoot-0.1.5-matcher-jar-with-dependencies.jar --output /tmp/profile-fusion-results
"$checkout/target/release/visualizer" --outage-comparison /tmp/profile-fusion-results/comparison.json
```

The capture and replay runners verify independent state/publication hashes against the previous full-state observability study. The target exporter checks every 2D target against the prior registration comparison. The fused replay verifies accepted NHC epochs, causal source and shadow publication, unique profile sources, and covariance validity. Late aided receiver rejections, if encountered, are explicitly retained. The iOS continuation uses the previously established 79 late-record exclusions in both arms.

The [continuous profile correction experiment](continuous/README.md) tracks the registered translation as a rate-limited output displacement through temporary registration gaps and compares all four full trajectories in egui.
