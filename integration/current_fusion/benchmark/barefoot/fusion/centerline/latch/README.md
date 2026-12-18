# 540–650 s offset and continuous centerline stress test

The [nearest-road centerline comparison](../../nearest_road/README.md) evaluates these results without relying on the recorded reference CSV.

Why do native and Barefoot remain visibly offset from the mapped road over 540–650 s of the covered-parking drive? The independent baseline is close to the recorded reference throughout the interval, while the reference itself is laterally displaced from the nearest frozen OSM road polyline. In the 120 s mask comparison, aiding was also deliberately disabled before 700 s, so the trajectories at 540–650 s are exactly the common baseline. The analysis below uses the full natural recording, with GNSS available in the inspected interval.

## Observed map offset

The 10 Hz display samples give the following horizontal RMS distances (m). Each point is compared with the nearest **finite frozen road segment**. This is a geometric diagnostic and does not establish which road or lane the vehicle occupied.

| Full recording trajectory, 540–650 s | Distance to nearest mapped line | Reference RMSE |
|---|---:|---:|
| Recorded reference | 7.11 | — |
| Map-free baseline | 7.14 | 0.31 |
| Zero-width native | 6.59 | 0.62 |
| Zero-width Barefoot | 6.59 | 0.62 |

All four tracks use 1,094 sampled epochs. The native and Barefoot zero-width states moved about 0.56 m on average relative to the baseline in this interval. The nearest road label for approximately 96% of the reference samples is Trafalgar Road; the previous independent-reference geometry diagnostic admits a provisional road label for only 4.35 s of the 110 s interval. These observations indicate centerline/path mismatch, while leaving its cause (lane position, map alignment or reference error) unresolved. The reference is not a surveyed lane truth. Forcing the state to the nearest centerline would move it away from this recorded reference.

## Continuous high-trust diagnostic

To separate the observed offset from the original road-factor strength, the opt-in [experimental patch](continuous-centerline.patch) treats admitted map geometry as exact, applies a zero-width noisy equality at each available association epoch (0.1 m local standard deviation), bypasses the one-use-per-cell and Gaussian innovation gates, and retains the original road selection, finite segment support and covariance checks. This deliberately unrealistic sensitivity isolates the effect of imposing continuous map constraints, and does not model measured map or lane uncertainty.

Both native and Barefoot process the full unchanged covered-parking sensor recording. The stronger factor is enabled at 540 s. The actual baseline states and publication hash match the original full drive; sampled pre-540 states coincide with baseline. There are no added GNSS masks. The entire 540–650 s interval is available for comparison in both arms.

| Trajectory, 540–650 s | Distance to nearest mapped line, sampled RMS (m) | Reference RMSE, full-rate (m) | Applied road factors |
|---|---:|---:|---:|
| Baseline | 7.14 | 0.311 | 0 |
| Continuous native | 13.64 | 205.32 | 181 |
| Continuous Barefoot | 0.41 | 17.60 | 784 |

Barefoot does latch strongly to the mapped network, but its reference agreement is substantially worse. Its RMS lateral offset to its selected finite segment is 0.26 m across 786 supported association epochs. Native loses finite support on 902 requests and becomes unstable; its aided run stops later at 1375.615 s on `ObservationTooLate`. Barefoot's full recording completes with reference RMSE 173.25 m. These are failed accuracy experiments, even though Barefoot's map adherence improves.

Eight road-conditioning unit tests passed, including the repeated exact-geometry test, and the earlier zero-width behavior remains covered. The [summary and full-rate inspection rows](evidence/summary.json) preserve failure and factor outcomes. This diagnostic refutes increasing map trust indiscriminately when the baseline/reference and road centerline disagree.

## Focused geographic viewer

The native egui viewer uses the same raster basemap and overlays the full recorded trajectories. The [focus patch](focus-view.patch) adds an inspection interval with its own metrics and fit control, without representing this ordinary GNSS-active interval as an outage. The generated `.cache/barefoot-map-view/Fusion Road Offset Diagnostic.app` opens the zero-width comparison focused on 540–650 s. Its recording selector also contains the original corridor and the continuous-lock diagnostic. The focus-column RMSE in the viewer uses map-display samples; full-rate results for the new diagnostic are in the summary.

Reproduce by applying the Barefoot and zero-width patches with `--index` to the benchmark checkout, then the continuous-centerline patch without staging. Build the native evaluator and run:

```sh
python3 integration/current_fusion/benchmark/barefoot/fusion/centerline/latch/run.py \
  --build /path/to/centerline-evaluator --binary /path/to/visualizer \
  --jar /path/to/barefoot-0.1.5-matcher-jar-with-dependencies.jar \
  --start 540 --output /tmp/road-offset-diagnostic
```

For the focused GUI, apply the earlier egui comparison patch followed by `focus-view.patch`; then load the retained comparison JSON with its `focus` interval set to `[540, 650]`.

The continuous mode is an explicit research stress test. It provides no basis for deploying a hard centerline lock as a physical-location estimator on these roads.
