# Continuous profile correction across registration gaps

Can the road profile pull navigation toward the centerline without the large position injections observed in the [2D EKF experiment](../README.md)? The overlapping profile windows provide a translation estimate relative to the independent INS/GNSS trajectory. This experiment tracks that translation as a continuous horizontal output state through all five original drives and four artificial GNSS masks.

The native navigation replay is bit-identical to the previous experiments. Map information enters a cascaded position and velocity correction after navigation publication, without changing the 21-state estimator or its covariance. This evaluates the continuity and map adherence of the combined output. The map-free trajectory remains the input to association and registration, as in the preceding causal profile experiment. The experiment uses the full 2D translation, including its weakly constrained along-road component. Absolute accuracy is unknown.

## Model

See the [selected design](../../DESIGN.md) for the association and registration objectives, finite correspondence algorithm, geometry observability, exact discrete correction update and timing contract.

The continuous correction tracks both EN translation components and their velocities. It uses a 2 s position tracking time constant, a 0.35 s velocity relaxation time, a 1 m/s correction-rate limit, and the previously registered targets with 20 ms modeled computation delay. The latest valid translation expires after 0.25 s without a new publication. When support is absent, its velocity decays smoothly to zero and the accumulated displacement is retained. The correction calculation uses four scalar state values and constant work. The registration and matcher still need embedded timing and memory qualification.

## Results

All nine complete runs processed 1,160,158 native navigation epochs and consumed all 63,932 published 2D profile targets. Baseline state and publication hashes match the previous replays. The table measures RMS distance to the nearest frozen finite centerline on the same approximately 10 Hz display grid. The mask rows describe only their outage interval within each full recording.

| Recording/window | Baseline (m) | Segment EKF (m) | 2D profile EKF (m) | Continuous profile (m) |
|---|---:|---:|---:|---:|
| Short loop 001 | 3.10 | 1.99 | 2.64 | 1.05 |
| Short loop 002 | 2.74 | 1.74 | 2.42 | 1.12 |
| Stop-go | 3.99 | 2.29 | 2.58 | 3.80 |
| iOS mixed road | 3.69 | 0.89 | 2.17 | 1.82 |
| Covered parking | 13.02 | 12.45 | 12.55 | 12.60 |
| Trafalgar Road 540–650 s | 7.21 | 0.41 | 0.61 | 1.00 |
| 15 s mask | 2.55 | 0.68 | 0.62 | 0.45 |
| 30 s mask | 3.75 | 0.84 | 1.09 | 0.74 |
| 60 s mask | 4.51 | 0.80 | 1.52 | 1.99 |
| 120 s mask | 4.45 | 2.75 | 3.54 | 4.16 |

The largest displacement increment is 0.101 m per approximately 0.1 s interval across all recordings. The full-rate horizontal kinematic impulse (position increment minus trapezoidal velocity integral) differs from baseline by at most 1.35 µm because the correction position and velocity are integrated consistently. Baseline discontinuities are still present in the combined output. In the 120 s mask, baseline's maximum impulse is 14.93 m and the continuous profile preserves it. The previous profile EKF's 11.48 m map injection at 780.66 s becomes a gradual correction, with a correspondingly slower reduction in centerline distance.

The stop-go recording illustrates the main limitation. On the common display samples where registration support is present, the continuous profile centerline RMS is 1.25 m compared with 2.74 m for baseline. In the gaps, which cover 59% of this recording, the respective RMS values are 4.84 m and 4.67 m. A fixed prior displacement can become inappropriate on a later section of road. During both natural indoor outage windows the model consumes zero targets. It carries the previous displacement through the building (approximately 7.43 m and 5.47 m), with the correction velocity decaying to zero. Those indoor centerline distances describe proximity to an outdoor graph only.

## Viewer and reproduction

The native `Fusion Barefoot Continuous Profile.app` displays the four complete navigation outputs on a geographic basemap. Blue is baseline, pink is the committed segment EKF, orange is the previous 2D profile EKF, and green is continuous profile. The diagnostics compare centerline distance, separation from baseline and full-rate kinematic impulse. The map inputs column counts accepted registration targets for the continuous state and applied factors for the EKF arms. The maximum map increment column uses the approximately 10 Hz displacement increment for the continuous state and direct position injections for the EKF arms. The viewer was opened and verified with all four traces.

### Reproduce the selected version

The selected output correction requires the original map-free evaluator and the viewer changes only. The earlier experimental EKF patches are optional historical comparators. Prepare the pinned upstream source, Rust 1.90.0 and Python 3.12. From the research repository root:

```sh
fusion="$PWD/integration/current_fusion/benchmark/barefoot/fusion"
continuous="$fusion/trajectory_profile/fusion/continuous"
checkout=/tmp/continuous-profile-evaluator
python3 integration/current_fusion/benchmark/build.py \
  --upstream ~/Dev/imu_gnss_fusion --output "$checkout"
git -C "$checkout" apply --index "$fusion/road-barefoot.patch"
git -C "$checkout" apply --index "$fusion/map_view/egui-comparison.patch"
git -C "$checkout" add tools/examples/road_consistency_probe.rs
git -C "$checkout" apply --index "$continuous/egui-continuous.patch"
(cd "$checkout" && cargo +1.90.0 build --release --locked -p fusion_tools --bin visualizer)
uv run --no-project --python 3.12 python "$continuous/test_correction.py"
uv run --no-project --python 3.12 python "$continuous/run.py" \
  --upstream ~/Dev/imu_gnss_fusion \
  --binary "$checkout/target/release/visualizer" \
  --output /tmp/continuous-profile-results
"$checkout/target/release/visualizer" --outage-comparison /tmp/continuous-profile-results/comparison.json
```

The replay uses no-map navigation with the original acquisition masks and late receiver exclusions, then processes the saved causal profile targets in publication order. It checks the upstream revision, recording inputs, reference comparison hashes, and every baseline state and publication hash. The evaluator binary hash is recorded per run, and reconstructed binaries qualify through exact baseline replay agreement. The existing viewer can also open the retained comparison decompressed from `evidence/comparison.json.gz`.

To regenerate the targets from scratch, use the [pinned Barefoot capture and registration commands](../../README.md#viewer-and-reproduction) with an evaluator prepared through the original Barefoot and map-view layers. The selected replay consumes the checked registration comparison rather than running the host registration a second time. The older segment and profile EKF trajectories come from the [retained preceding comparison](../README.md). All nine selected replays must match their baseline hashes before a comparison can be accepted.

The clean evaluator reproduced the initial four-trajectory comparison byte-for-byte in all nine cases. Ninety Python tests and 141 native evaluator tests passed. Five native hardware or visualization tests were ignored. The Python qualification suite used a canonical temporary directory and cached platform metadata to accommodate its existing subprocess mocks on macOS. The [summary](evidence/summary.json), [comparison data](evidence/comparison.json.gz) (including the sampled continuous displacement, velocity and target-support flag), [Python tests](evidence/tests.log), [native tests](evidence/viewer-tests.log), and [manifest](evidence/manifest.json) retain the results and reproducibility hashes. The fixed upstream revision is `54c46be42e56a877b046d8de00d6f52f7c27682b`.
